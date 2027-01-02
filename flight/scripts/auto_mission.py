#!/usr/bin/env python3
"""
One-button autonomous mission state machine for Mid-360 + EGO-Planner + PX4 (px4_pos_bridge).

State machine:
  PREFLIGHT_CHECK -> OFFBOARD & ARM -> RAMP_TAKEOFF -> EGO_CRUISE (1..N waypoints) -> AUTO.LAND -> DISARM

Safety features:
  - Default is --dry-run (runs all preflight checks without arming). Real flight requires --execute.
  - Strict preflight checks: MAVROS connected, 6S voltage >= 21.6 V, fresh /body_odometry & FCU pose,
    EKF2 alignment <= 0.25 m, and active px4_pos_bridge /mavros/setpoint_raw/local stream.
  - Instant pilot takeover: if RC switches out of OFFBOARD or disarms at any moment, immediately aborts.
  - Smooth vertical ramp takeoff (0.4 m/s) via /mission/takeoff_target (no setpoint fighting).
  - Arrival dwell confirmation (0.8 s) + per-waypoint timeout + mid-flight odom-loss auto-land.

Usage:
  1) Start the flight stack first:
       ./flight/run_flight.sh fly
  2) Preflight dry-run (safe, does NOT arm):
       python3 flight/scripts/auto_mission.py --goal 3.0 0.0 --height 1.0
  3) Real autonomous flight (single goal -> land -> disarm):
       python3 flight/scripts/auto_mission.py --goal 3.0 0.0 --height 1.0 --execute
  4) Multi-waypoint + return-to-home:
       python3 flight/scripts/auto_mission.py --waypoints "3.0,0.0;3.0,2.0;0.0,0.0" --height 1.0 --execute
"""

import argparse
import math
import os
import signal
import socket
import subprocess
import sys
import time
from urllib.parse import urlparse
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
AUDIO_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "audio"))
DEFAULT_PULSE_SINK = "alsa_output.platform-es8388-sound.stereo-fallback"
DEFAULT_ALSA_DEV = "plughw:rockchipes8388,0"
DEFAULT_SPK_VOL = 20


def play_voice(name, spk_vol=DEFAULT_SPK_VOL, blocking=True):
    path = os.path.join(AUDIO_DIR, f"{name}.wav")
    if not os.path.isfile(path):
        return
    env = os.environ.copy()
    env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    if os.path.exists("/tmp/pulse-socket"):
        env.setdefault("PULSE_SERVER", "unix:/tmp/pulse-socket")
    cmd = (
        f"amixer -q -c rockchipes8388 sset 'Speaker' on 2>/dev/null; "
        f"amixer -q -c rockchipes8388 sset 'Output 2' {int(spk_vol)},0 2>/dev/null; "
        f'paplay --latency-msec=80 --device="{DEFAULT_PULSE_SINK}" "{path}" 2>/dev/null '
        f'|| aplay -q -D "{DEFAULT_ALSA_DEV}" "{path}" 2>/dev/null'
    )
    if blocking:
        subprocess.run(["bash", "-c", cmd], env=env, check=False)
    else:
        subprocess.Popen(["bash", "-c", cmd], env=env)


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def make_pose(x, y, z, yaw, frame_id="planning_map"):
    msg = PoseStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = frame_id
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = z
    qx, qy, qz, qw = yaw_to_quat(yaw)
    msg.pose.orientation.x = qx
    msg.pose.orientation.y = qy
    msg.pose.orientation.z = qz
    msg.pose.orientation.w = qw
    return msg


def wrap_angle_rad(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class AutoMission:
    def __init__(self, waypoints, height=1.0, min_voltage=21.6, takeoff_speed=0.40,
                 arrive_radius=0.35, settle_sec=0.8, max_ekf_err=0.25, max_ekf_yaw_deg=10.0):
        self.waypoints = waypoints
        self.height = height
        self.min_voltage = min_voltage
        self.takeoff_speed = takeoff_speed
        self.arrive_radius = arrive_radius
        self.settle_sec = settle_sec
        self.max_ekf_err = max_ekf_err
        self.max_ekf_yaw_deg = max_ekf_yaw_deg

        self.state = State()
        self.bat_v = None
        self.bat_pct = None
        self.odom_pose = None
        self.odom_t = 0.0
        self.fcu_pose = None
        self.fcu_t = 0.0
        self.raw_count = 0
        self.abort_requested = False

        self.pub_takeoff = rospy.Publisher("/mission/takeoff_target", PoseStamped, queue_size=10)
        self.pub_goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=5)
        self.pub_emerg = rospy.Publisher("/flight/emergency_hover", Bool, queue_size=2)

        rospy.Subscriber("/mavros/state", State, self._cb_state, queue_size=10)
        rospy.Subscriber("/mavros/battery", BatteryState, self._cb_bat, queue_size=10)
        rospy.Subscriber("/body_odometry", Odometry, self._cb_odom, queue_size=10)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self._cb_fcu, queue_size=10)
        rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget, self._cb_raw, queue_size=10)

    def _cb_state(self, m):
        self.state = m

    def _cb_bat(self, m):
        if math.isfinite(m.voltage) and m.voltage > 5.0:
            self.bat_v = m.voltage
            self.bat_pct = m.percentage * 100.0 if (math.isfinite(m.percentage) and 0.0 <= m.percentage <= 1.0) else None

    def _cb_odom(self, m):
        p = m.pose.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z):
            self.odom_pose = (p.x, p.y, p.z, quat_to_yaw(m.pose.pose.orientation))
            self.odom_t = time.monotonic()

    def _cb_fcu(self, m):
        p = m.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z):
            self.fcu_pose = (p.x, p.y, p.z, quat_to_yaw(m.pose.orientation))
            self.fcu_t = time.monotonic()

    def _cb_raw(self, _m):
        self.raw_count += 1

    def log(self, msg):
        rospy.loginfo(f"[auto_mission] {msg}")

    def preflight_check(self, wait_sec=3.0):
        self.log(f"1/5 自检中（等待 {wait_sec:.1f}s 采集链路状态）...")
        raw0 = self.raw_count
        rospy.sleep(wait_sec)
        now = time.monotonic()
        errors = []

        if not self.state.connected:
            errors.append("MAVROS 未连接飞控 (/mavros/state connected=False)")
        if self.bat_v is None:
            errors.append("未收到电池电压 (/mavros/battery)")
        elif self.bat_v < self.min_voltage:
            errors.append(f"电池电压过低: {self.bat_v:.2f}V < {self.min_voltage:.2f}V")
        if self.odom_pose is None or (now - self.odom_t) > 0.5:
            errors.append("激光定位 /body_odometry 无输出或超时")
        if self.fcu_pose is None or (now - self.fcu_t) > 0.5:
            errors.append("飞控局部位置 /mavros/local_position/pose 无输出或超时")
        if self.odom_pose is not None and self.fcu_pose is not None:
            err = math.sqrt(sum((self.odom_pose[i] - self.fcu_pose[i]) ** 2 for i in range(3)))
            yaw_err_deg = abs(math.degrees(wrap_angle_rad(self.odom_pose[3] - self.fcu_pose[3])))
            if err > self.max_ekf_err:
                errors.append(f"EKF2 与激光定位位置偏差过大: {err:.2f}m > {self.max_ekf_err:.2f}m")
            if yaw_err_deg > self.max_ekf_yaw_deg:
                errors.append(f"EKF2 与激光定位偏航偏差过大: {yaw_err_deg:.1f}° > {self.max_ekf_yaw_deg:.1f}°")
        else:
            err = None
            yaw_err_deg = None

        raw_hz = (self.raw_count - raw0) / max(0.1, wait_sec)
        if raw_hz < 10.0:
            errors.append(f"px4_pos_bridge 控制流异常: /mavros/setpoint_raw/local={raw_hz:.1f}Hz (<10Hz)")

        ego_goal_z = rospy.get_param("/ego_planner_node/fsm/manual_goal_height", None)
        if ego_goal_z is not None and abs(float(ego_goal_z) - self.height) > 0.15:
            errors.append(
                f"起飞高度(--height {self.height:.2f}m)与EGO巡航高度(goal_height={float(ego_goal_z):.2f}m)不一致"
            )

        bat_str = f"{self.bat_v:.2f}V ({self.bat_pct:.0f}%)" if (self.bat_v and self.bat_pct is not None) else str(self.bat_v)
        ekf_str = f"{err*100:.1f}cm" if err is not None else "N/A"
        yaw_str = f"{yaw_err_deg:.1f}°" if yaw_err_deg is not None else "N/A"
        self.log(
            f"自检汇总: FCU={self.state.connected} mode={self.state.mode} armed={self.state.armed} | "
            f"电池={bat_str} | EKF位置差={ekf_str} | 偏航差={yaw_str} | 控制流={raw_hz:.1f}Hz"
        )
        if errors:
            for e in errors:
                rospy.logerr(f"[auto_mission] 自检失败: {e}")
            play_voice("preflight_fail", blocking=True)
            return False
        self.log("自检全部通过!")
        play_voice("preflight_ok", blocking=True)
        return True

    def _call_set_mode(self, mode_name):
        rospy.wait_for_service("/mavros/set_mode", timeout=3.0)
        srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        resp = srv(custom_mode=mode_name)
        return bool(resp.mode_sent)

    def _call_arm(self, arm_flag):
        rospy.wait_for_service("/mavros/cmd/arming", timeout=3.0)
        srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        resp = srv(value=arm_flag)
        return bool(resp.success)

    def _pilot_took_over(self):
        if self.state.mode != "OFFBOARD":
            rospy.logwarn(f"[auto_mission] 检测到飞手切出 OFFBOARD (当前={self.state.mode})，立即退出并移交控制权!")
            return True
        if not self.state.armed:
            rospy.logwarn("[auto_mission] 检测到飞控已上锁，立即中止任务!")
            return True
        return False

    def _odom_lost(self):
        return (time.monotonic() - self.odom_t) > 1.0

    def land_and_disarm(self):
        self.log("5/5 切入 AUTO.LAND 缓慢降落...")
        try:
            if not self._call_set_mode("AUTO.LAND"):
                raise RuntimeError("set_mode returned False")
        except Exception as exc:
            rospy.logerr(f"[auto_mission] 切 AUTO.LAND 失败 ({exc})，立即触发软件原地悬停锁!")
            self.pub_emerg.publish(Bool(data=True))
            return False

        t0 = time.monotonic()
        rate = rospy.Rate(5)
        while not rospy.is_shutdown() and (time.monotonic() - t0) < 35.0:
            if not self.state.armed:
                self.log("触地并已自动上锁 (DISARMED)，任务圆满结束!")
                return True
            if self.state.mode not in ("AUTO.LAND", "OFFBOARD"):
                rospy.logwarn(f"[auto_mission] 降落期间飞手接管 (mode={self.state.mode})，退出脚本。")
                return True
            rate.sleep()
        rospy.logwarn("[auto_mission] 等待自动上锁超时 (35s)，请飞手手动确认上锁!")
        return False

    def _handle_user_abort(self):
        rospy.logwarn("[auto_mission] 收到 Ctrl+C 中止信号!")
        if self.state.armed and self.state.mode == "OFFBOARD":
            return self.land_and_disarm()
        return False

    def run(self, execute=False):
        if not self.preflight_check():
            return False
        if self.abort_requested:
            return False

        if not execute:
            self.log("Dry-run 模式结束（未解锁电机）。确认安全后加 --execute 执行真机自动飞行。")
            return True

        x0, y0, z0, yaw0 = self.fcu_pose
        target_z = z0 + self.height

        # 2. Stream initial pose -> OFFBOARD -> ARM
        self.log(f"2/5 准备切入 OFFBOARD 并解锁（起点 z={z0:.2f}m -> 目标起飞高度 {target_z:.2f}m）...")
        rate = rospy.Rate(20)
        for _ in range(15):
            if self.abort_requested:
                return False
            self.pub_takeoff.publish(make_pose(x0, y0, z0, yaw0))
            rate.sleep()

        if not self._call_set_mode("OFFBOARD"):
            rospy.logerr("[auto_mission] 请求 OFFBOARD 失败!")
            return False
        t_wait = time.monotonic()
        while not rospy.is_shutdown() and not self.abort_requested and self.state.mode != "OFFBOARD" and (time.monotonic() - t_wait) < 3.0:
            self.pub_takeoff.publish(make_pose(x0, y0, z0, yaw0))
            rate.sleep()
        if self.abort_requested:
            return False
        if self.state.mode != "OFFBOARD":
            rospy.logerr(f"[auto_mission] 未进入 OFFBOARD (当前={self.state.mode})，中止起飞!")
            return False

        if not self._call_arm(True):
            rospy.logerr("[auto_mission] 解锁被飞控拒绝（请检查遥控器/安全开关/预飞检查）!")
            return False
        t_wait = time.monotonic()
        while not rospy.is_shutdown() and not self.abort_requested and not self.state.armed and (time.monotonic() - t_wait) < 3.0:
            self.pub_takeoff.publish(make_pose(x0, y0, z0, yaw0))
            rate.sleep()
        if self.abort_requested:
            return self._handle_user_abort()
        if not self.state.armed:
            rospy.logerr("[auto_mission] 解锁超时，中止!")
            return False

        # 3. Smooth vertical ramp takeoff
        self.log(f"3/5 已解锁，正在以 {self.takeoff_speed:.2f}m/s 平滑上升至 {target_z:.2f}m...")
        t_start = time.monotonic()
        reached_t = None
        while not rospy.is_shutdown():
            if self.abort_requested:
                return self._handle_user_abort()
            if self._pilot_took_over():
                return False
            if self._odom_lost():
                rospy.logerr("[auto_mission] 起飞中定位丢失，立即降落!")
                return self.land_and_disarm()

            elapsed = time.monotonic() - t_start
            cmd_z = min(target_z, z0 + self.takeoff_speed * elapsed)
            self.pub_takeoff.publish(make_pose(x0, y0, cmd_z, yaw0))

            cur_z = self.fcu_pose[2]
            if abs(cur_z - target_z) <= 0.15 and cmd_z >= target_z - 0.01:
                if reached_t is None:
                    reached_t = time.monotonic()
                elif (time.monotonic() - reached_t) >= 1.5:
                    self.log(f"起飞稳态悬停完成 (当前高度 {cur_z:.2f}m)!")
                    break
            else:
                reached_t = None

            if elapsed > 20.0:
                rospy.logerr("[auto_mission] 起飞超时 (20s)，自动降落!")
                return self.land_and_disarm()
            rate.sleep()

        if self.abort_requested:
            return self._handle_user_abort()

        # 4. EGO-Planner autonomous waypoint cruise
        # Stop publishing /mission/takeoff_target so px4_pos_bridge yields to /position_cmd
        rospy.sleep(0.6)
        for idx, (gx, gy) in enumerate(self.waypoints, start=1):
            if self.abort_requested:
                return self._handle_user_abort()
            cur_x, cur_y = self.odom_pose[0], self.odom_pose[1]
            dist0 = math.hypot(gx - cur_x, gy - cur_y)
            timeout_s = max(20.0, dist0 / 0.25 + 15.0)
            self.log(f"4/5 飞往航点 {idx}/{len(self.waypoints)}: ({gx:+.2f}, {gy:+.2f}, {target_z:.2f}) | 直线距={dist0:.2f}m | 超时={timeout_s:.0f}s")
            self.pub_goal.publish(make_pose(gx, gy, 0.0, yaw0))

            t_wp = time.monotonic()
            dwell_t = None
            r10 = rospy.Rate(10)
            while not rospy.is_shutdown():
                if self.abort_requested:
                    return self._handle_user_abort()
                if self._pilot_took_over():
                    return False
                if self._odom_lost():
                    rospy.logerr("[auto_mission] 巡航中定位丢失，立即降落!")
                    return self.land_and_disarm()

                cx, cy = self.odom_pose[0], self.odom_pose[1]
                d = math.hypot(gx - cx, gy - cy)
                if d <= self.arrive_radius:
                    if dwell_t is None:
                        dwell_t = time.monotonic()
                    elif (time.monotonic() - dwell_t) >= self.settle_sec:
                        self.log(f"已到达航点 {idx}/{len(self.waypoints)} (误差 {d:.2f}m，稳态 {self.settle_sec:.1f}s)!")
                        break
                else:
                    dwell_t = None

                if (time.monotonic() - t_wp) > timeout_s:
                    rospy.logwarn(f"[auto_mission] 航点 {idx} 超时 ({timeout_s:.0f}s，剩余 {d:.2f}m)，中止巡航并自动降落!")
                    return self.land_and_disarm()
                r10.sleep()

        # 5. Auto land & disarm
        return self.land_and_disarm()


def parse_waypoints(args):
    if args.waypoints:
        pts = []
        for item in args.waypoints.split(";"):
            item = item.strip()
            if not item:
                continue
            xs, ys = item.split(",")
            pts.append((float(xs), float(ys)))
        return pts
    return [(args.goal[0], args.goal[1])]


def _is_ros_master_online(timeout_s=1.5):
    uri = os.environ.get("ROS_MASTER_URI", "http://127.0.0.1:11311")
    parsed = urlparse(uri)
    host = parsed.hostname or "127.0.0.1"
    port = parsed.port or 11311
    try:
        with socket.create_connection((host, port), timeout=timeout_s):
            return True
    except OSError:
        return False


def main():
    ap = argparse.ArgumentParser(description="One-button autonomous mission runner (preflight -> arm -> takeoff -> EGO -> land -> disarm)")
    ap.add_argument("--goal", type=float, nargs=2, default=[2.0, 0.0], metavar=("X", "Y"),
                    help="Single target (x, y) in planning_map (default: 2.0 0.0)")
    ap.add_argument("--waypoints", type=str, default="",
                    help='Multi-waypoint list "x1,y1;x2,y2;..." (overrides --goal)')
    ap.add_argument("--height", type=float, default=1.0, help="Takeoff/cruise height in meters (default: 1.0)")
    ap.add_argument("--min-voltage", type=float, default=21.6, help="Minimum 6S battery voltage to arm (default: 21.6V)")
    ap.add_argument("--arrive-radius", type=float, default=0.35, help="Waypoint arrival radius in meters (default: 0.35)")
    ap.add_argument("--execute", action="store_true", help="Actually arm and fly (omit for safe preflight dry-run)")
    args, _ = ap.parse_known_args()

    if not _is_ros_master_online():
        print(
            "[ERROR] [auto_mission] 未检测到定位与飞控栈运行 (roscore 未启动)!\n"
            "  -> 请先将遥控器 CH6 拨到 2 档（中档）开启定位（或手动运行 ./flight/run_flight.sh fly），\n"
            "     听到“定位已就绪”后再执行本命令。",
            file=sys.stderr,
        )
        sys.exit(1)

    rospy.init_node("auto_mission", anonymous=True, disable_signals=True)
    wps = parse_waypoints(args)
    mission = AutoMission(
        waypoints=wps,
        height=args.height,
        min_voltage=args.min_voltage,
        arrive_radius=args.arrive_radius,
    )

    def _on_sig(_signum, _frame):
        if mission.abort_requested:
            # Second Ctrl+C forces hard exit
            sys.exit(130)
        mission.abort_requested = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    ok = mission.run(execute=args.execute)
    rospy.signal_shutdown("mission finished")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
