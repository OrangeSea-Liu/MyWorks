#!/usr/bin/env python3
"""
PX4 PositionTarget bridge with flight safety guards (inspired by VisbotOWL mavros_controller).

Bridges EGO-Planner's /position_cmd (quadrotor_msgs/PositionCommand) directly to PX4's
/mavros/setpoint_raw/local (mavros_msgs/PositionTarget) so PX4's built-in position,
altitude, and attitude loops stabilize the quadrotor without tuning px4ctrl hover_percentage.

Safety guards:
1. Smooth OFFBOARD entry: continuously mirrors current pose while not in OFFBOARD.
2. Height clamp: clamps commanded Z to [min_height, max_height] and zeroes violating vz/az.
3. Velocity & acceleration clamps: bounds feedforward commands to safe limits.
4. Command timeout auto-hover: if /position_cmd stops for > cmd_timeout, locks current/last
   safe hover pose with zero velocity/acceleration feedforward.
"""

import math
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from mavros_msgs.msg import ExtendedState, PositionTarget, State
from quadrotor_msgs.msg import PositionCommand


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def is_finite_vec3(v):
    return math.isfinite(v.x) and math.isfinite(v.y) and math.isfinite(v.z)


class Px4PosBridge:
    def __init__(self):
        self.rate_hz = rospy.get_param("~rate_hz", 30.0)
        self.cmd_timeout = rospy.get_param("~cmd_timeout", 0.5)
        self.planner_timeout = rospy.get_param("~planner_timeout", 0.5)
        self.min_height = rospy.get_param("~min_height", 0.40)
        self.max_height = rospy.get_param("~max_height", 2.50)
        self.max_vel_xy = rospy.get_param("~max_vel_xy", 2.0)
        self.max_vel_z = rospy.get_param("~max_vel_z", 1.0)
        self.max_acc = rospy.get_param("~max_acc", 3.0)
        self.max_pos_jump = rospy.get_param("~max_pos_jump", 0.80)
        self.max_yaw_rate = rospy.get_param("~max_yaw_rate", 0.78)  # ~45 deg/s smooth yaw limit
        self.use_acc_ff = rospy.get_param("~use_acc_ff", False)
        self.ground_idle_lock_en = rospy.get_param("~ground_idle_lock_en", True)
        self.ground_takeoff_min_z = rospy.get_param("~ground_takeoff_min_z", 0.18)
        self.ground_idle_vz = rospy.get_param("~ground_idle_vz", -0.50)

        self.fcu_state = State()
        self.landed_state = ExtendedState.LANDED_STATE_UNDEFINED
        self.disarmed_z = 0.0
        self.airborne_latched = False
        self.has_fcu_pose = False
        self.fcu_pose = None  # (x, y, z, yaw)
        self.fcu_pose_stamp = rospy.Time(0)

        self.has_odom = False
        self.odom_pose = None  # (x, y, z, yaw)
        self.odom_stamp = rospy.Time(0)

        self.hover_pose = None  # (x, y, z, yaw)
        self.last_cmd = None
        self.last_cmd_stamp = rospy.Time(0)
        self.last_mission_pose = None  # (x, y, z, yaw) from /mission/takeoff_target
        self.last_mission_stamp = rospy.Time(0)
        self.has_planner_hb = False
        self.last_planner_hb_stamp = rospy.Time(0)
        self.emergency_hover = False
        self.was_offboard = False
        self.blocked_traj_id = None
        self.mode_tag = "INIT"

        self.pub_raw = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=10
        )

        rospy.Subscriber("/mavros/state", State, self._state_cb, queue_size=10)
        rospy.Subscriber(
            "/mavros/extended_state", ExtendedState, self._ext_state_cb, queue_size=10
        )
        rospy.Subscriber(
            "/mavros/local_position/pose", PoseStamped, self._fcu_pose_cb, queue_size=10
        )
        rospy.Subscriber("/body_odometry", Odometry, self._odom_cb, queue_size=10)
        rospy.Subscriber("/position_cmd", PositionCommand, self._cmd_cb, queue_size=10)
        rospy.Subscriber(
            "/mission/takeoff_target", PoseStamped, self._mission_pose_cb, queue_size=10
        )
        rospy.Subscriber(
            "/planning/data_display", rospy.AnyMsg, self._planner_hb_cb, queue_size=10
        )
        rospy.Subscriber(
            "/flight/emergency_hover", Bool, self._emergency_hover_cb, queue_size=10
        )

        rospy.loginfo(
            "[px4_pos_bridge] ready: rate=%.0fHz, z=[%.2f, %.2f]m, cmd_timeout=%.2fs, use_acc_ff=%s",
            self.rate_hz,
            self.min_height,
            self.max_height,
            self.cmd_timeout,
            str(self.use_acc_ff),
        )

    def _state_cb(self, msg):
        self.fcu_state = msg

    def _ext_state_cb(self, msg):
        self.landed_state = msg.landed_state

    def _fcu_pose_cb(self, msg):
        p = msg.pose.position
        if not is_finite_vec3(p):
            return
        self.fcu_pose = (p.x, p.y, p.z, quat_to_yaw(msg.pose.orientation))
        self.fcu_pose_stamp = rospy.Time.now()
        self.has_fcu_pose = True

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        if not is_finite_vec3(p):
            return
        self.odom_pose = (p.x, p.y, p.z, quat_to_yaw(msg.pose.pose.orientation))
        self.odom_stamp = rospy.Time.now()
        self.has_odom = True

    def _cmd_cb(self, msg):
        if msg.trajectory_flag != PositionCommand.TRAJECTORY_STATUS_READY:
            return
        if not (
            is_finite_vec3(msg.position)
            and is_finite_vec3(msg.velocity)
            and is_finite_vec3(msg.acceleration)
            and math.isfinite(msg.yaw)
            and math.isfinite(msg.yaw_dot)
        ):
            rospy.logwarn_throttle(2.0, "[px4_pos_bridge] ignored non-finite /position_cmd")
            return
        self.last_cmd = msg
        self.last_cmd_stamp = rospy.Time.now()

    def _mission_pose_cb(self, msg):
        p = msg.pose.position
        if not is_finite_vec3(p):
            return
        z = clamp(p.z, -0.20, self.max_height)
        self.last_mission_pose = (p.x, p.y, z, quat_to_yaw(msg.pose.orientation))
        self.last_mission_stamp = rospy.Time.now()

    def _planner_hb_cb(self, _msg):
        self.has_planner_hb = True
        self.last_planner_hb_stamp = rospy.Time.now()

    def _emergency_hover_cb(self, msg):
        self.emergency_hover = bool(msg.data)
        if self.emergency_hover:
            rospy.logerr("[px4_pos_bridge] EMERGENCY_HOVER triggered! Locking current hover pose.")
        else:
            rospy.loginfo("[px4_pos_bridge] EMERGENCY_HOVER cleared.")

    def _current_pose(self, now):
        if self.has_fcu_pose and (now - self.fcu_pose_stamp).to_sec() < 1.0:
            return self.fcu_pose
        if self.has_odom and (now - self.odom_stamp).to_sec() < 1.0:
            return self.odom_pose
        return None

    def _set_mode_tag(self, tag, detail=""):
        if tag != self.mode_tag:
            self.mode_tag = tag
            rospy.loginfo("[px4_pos_bridge] -> %s%s", tag, f" ({detail})" if detail else "")

    def _build_hover_msg(self, now, pose):
        msg = PositionTarget()
        msg.header.stamp = now
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = (
            PositionTarget.IGNORE_VX
            | PositionTarget.IGNORE_VY
            | PositionTarget.IGNORE_VZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW_RATE
        )
        msg.position.x, msg.position.y, msg.position.z, msg.yaw = pose
        return msg

    def _build_ground_idle_msg(self, now, yaw):
        """Downward velocity setpoint with IGNORE_P* keeps PX4 in landed ground-idle (no motor ramp-up)."""
        msg = PositionTarget()
        msg.header.stamp = now
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = (
            PositionTarget.IGNORE_PX
            | PositionTarget.IGNORE_PY
            | PositionTarget.IGNORE_PZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW_RATE
        )
        msg.velocity.x = 0.0
        msg.velocity.y = 0.0
        msg.velocity.z = min(-0.20, float(self.ground_idle_vz))
        msg.yaw = yaw
        return msg

    def _update_airborne_latch(self, cur, mission_fresh, in_offboard):
        if not self.ground_idle_lock_en:
            self.airborne_latched = True
            return
        if not self.fcu_state.armed:
            self.airborne_latched = False
            if cur is not None:
                self.disarmed_z = cur[2]
            return
        if self.airborne_latched:
            return
        if mission_fresh:
            self.airborne_latched = True
            rospy.loginfo("[px4_pos_bridge] Ground idle lock released by /mission/takeoff_target.")
            return
        if cur is not None:
            rel_z = cur[2] - self.disarmed_z
            if rel_z >= self.ground_takeoff_min_z:
                self.airborne_latched = True
                rospy.loginfo(
                    "[px4_pos_bridge] Ground idle lock released (airborne rel_z=%.2fm >= %.2fm).",
                    rel_z,
                    self.ground_takeoff_min_z,
                )
                return
            if not in_offboard and self.landed_state == ExtendedState.LANDED_STATE_IN_AIR and rel_z >= 0.10:
                self.airborne_latched = True
                rospy.loginfo("[px4_pos_bridge] Ground idle lock released (FCU IN_AIR before OFFBOARD).")

    def _build_track_msg(self, now, cmd):
        x = cmd.position.x
        y = cmd.position.y
        z_raw = cmd.position.z
        z = clamp(z_raw, self.min_height, self.max_height)

        vx = clamp(cmd.velocity.x, -self.max_vel_xy, self.max_vel_xy)
        vy = clamp(cmd.velocity.y, -self.max_vel_xy, self.max_vel_xy)
        vz = clamp(cmd.velocity.z, -self.max_vel_z, self.max_vel_z)

        ax = clamp(cmd.acceleration.x, -self.max_acc, self.max_acc)
        ay = clamp(cmd.acceleration.y, -self.max_acc, self.max_acc)
        az = clamp(cmd.acceleration.z, -self.max_acc, self.max_acc)

        if z_raw < self.min_height:
            vz = max(0.0, vz)
            az = max(0.0, az)
            rospy.logwarn_throttle(
                2.0, "[px4_pos_bridge] Z=%.2f clamped to min_height=%.2f", z_raw, self.min_height
            )
        elif z_raw > self.max_height:
            vz = min(0.0, vz)
            az = min(0.0, az)
            rospy.logwarn_throttle(
                2.0, "[px4_pos_bridge] Z=%.2f clamped to max_height=%.2f", z_raw, self.max_height
            )

        msg = PositionTarget()
        msg.header.stamp = now
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = 0 if self.use_acc_ff else (
            PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
        )
        msg.position.x = x
        msg.position.y = y
        msg.position.z = z
        msg.velocity.x = vx
        msg.velocity.y = vy
        msg.velocity.z = vz
        msg.acceleration_or_force.x = ax
        msg.acceleration_or_force.y = ay
        msg.acceleration_or_force.z = az
        msg.yaw = cmd.yaw
        msg.yaw_rate = clamp(cmd.yaw_dot, -self.max_yaw_rate, self.max_yaw_rate)
        if self.hover_pose is not None:
            dt = 1.0 / max(1.0, self.rate_hz)
            max_step = self.max_yaw_rate * dt
            dyaw = wrap_angle(cmd.yaw - self.hover_pose[3])
            smooth_yaw = wrap_angle(self.hover_pose[3] + clamp(dyaw, -max_step, max_step))
            msg.yaw = smooth_yaw
            msg.yaw_rate = clamp(dyaw / dt, -self.max_yaw_rate, self.max_yaw_rate)
        return msg, (x, y, z, msg.yaw)

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            cur = self._current_pose(now)
            in_offboard = self.fcu_state.mode == "OFFBOARD"
            mission_fresh = (
                self.last_mission_pose is not None
                and (now - self.last_mission_stamp).to_sec() <= self.cmd_timeout
            )
            self._update_airborne_latch(cur, mission_fresh, in_offboard)

            if not in_offboard:
                self.was_offboard = False
                self.emergency_hover = False
                if self.last_cmd is not None:
                    self.blocked_traj_id = self.last_cmd.trajectory_id
                if cur is not None:
                    self.hover_pose = cur
                    if mission_fresh:
                        self._set_mode_tag("STANDBY_MISSION", f"fcu_mode={self.fcu_state.mode or 'UNKNOWN'}")
                        self.pub_raw.publish(self._build_hover_msg(now, self.last_mission_pose))
                    elif not self.airborne_latched:
                        self._set_mode_tag("STANDBY_GROUND_IDLE", f"fcu_mode={self.fcu_state.mode or 'UNKNOWN'}")
                        self.pub_raw.publish(self._build_ground_idle_msg(now, cur[3]))
                    else:
                        self._set_mode_tag("STANDBY", f"fcu_mode={self.fcu_state.mode or 'UNKNOWN'}")
                        self.pub_raw.publish(self._build_hover_msg(now, self.hover_pose))
                else:
                    rospy.logwarn_throttle(5.0, "[px4_pos_bridge] waiting for FCU pose or /body_odometry...")
                rate.sleep()
                continue

            # Rising edge into OFFBOARD: latch any pre-existing traj_id so stale trajectories are never chased
            if not self.was_offboard:
                self.was_offboard = True
                if self.last_cmd is not None:
                    self.blocked_traj_id = self.last_cmd.trajectory_id
                    rospy.logwarn(
                        "[px4_pos_bridge] Entered OFFBOARD: ignoring pre-existing traj_id=%d until a NEW goal is sent.",
                        self.blocked_traj_id,
                    )

            # In OFFBOARD
            if cur is None and self.hover_pose is None:
                rospy.logerr_throttle(2.0, "[px4_pos_bridge] OFFBOARD active but no valid pose!")
                rate.sleep()
                continue

            if self.hover_pose is None:
                self.hover_pose = cur

            # Ground safety guard: if armed/switched to OFFBOARD on the ground without auto_mission takeoff,
            # send downward velocity setpoint so motors stay at idle and FCU remains in landed state.
            if not self.airborne_latched and not mission_fresh:
                yaw_now = cur[3] if cur is not None else self.hover_pose[3]
                if cur is not None:
                    self.hover_pose = cur
                self._set_mode_tag("GROUND_IDLE_LOCK", "on ground without takeoff command; keeping motors at idle")
                self.pub_raw.publish(self._build_ground_idle_msg(now, yaw_now))
                rate.sleep()
                continue

            # Highest-priority software guard: mandatory emergency hover
            if self.emergency_hover:
                self._set_mode_tag("EMERGENCY_HOVER", "/flight/emergency_hover=True")
                self.pub_raw.publish(self._build_hover_msg(now, self.hover_pose))
                rate.sleep()
                continue

            planner_alive = (
                not self.has_planner_hb
                or (now - self.last_planner_hb_stamp).to_sec() <= self.planner_timeout
            )
            cmd_is_blocked = (
                self.last_cmd is not None
                and self.blocked_traj_id is not None
                and self.last_cmd.trajectory_id == self.blocked_traj_id
            )
            cmd_fresh = (
                self.last_cmd is not None
                and planner_alive
                and not cmd_is_blocked
                and (now - self.last_cmd_stamp).to_sec() <= self.cmd_timeout
            )

            if mission_fresh:
                self.hover_pose = self.last_mission_pose
                self._set_mode_tag("MISSION_TAKEOFF_HOLD")
                self.pub_raw.publish(self._build_hover_msg(now, self.last_mission_pose))
            elif cmd_fresh:
                # Position jump guard: reject any command > max_pos_jump from current drone pose
                ref = cur if cur is not None else self.hover_pose
                jump = math.sqrt(
                    (self.last_cmd.position.x - ref[0]) ** 2
                    + (self.last_cmd.position.y - ref[1]) ** 2
                    + (clamp(self.last_cmd.position.z, self.min_height, self.max_height) - ref[2]) ** 2
                )
                if jump > self.max_pos_jump:
                    self.blocked_traj_id = self.last_cmd.trajectory_id
                    rospy.logerr(
                        "[px4_pos_bridge] BLOCKED position jump %.2fm > %.2fm (traj_id=%d)! Holding hover.",
                        jump,
                        self.max_pos_jump,
                        self.blocked_traj_id,
                    )
                    self._set_mode_tag("HOVER_HOLD", f"blocked jump {jump:.2f}m")
                    self.pub_raw.publish(self._build_hover_msg(now, self.hover_pose))
                else:
                    msg, clamped_pose = self._build_track_msg(now, self.last_cmd)
                    self.hover_pose = clamped_pose
                    self._set_mode_tag("TRACKING_EGO")
                    self.pub_raw.publish(msg)
            else:
                if not planner_alive:
                    rospy.logerr_throttle(
                        2.0,
                        "[px4_pos_bridge] ego_planner_node heartbeat lost (>%.2fs)! Locking HOVER_HOLD.",
                        self.planner_timeout,
                    )
                    reason = f"planner heartbeat lost > {self.planner_timeout:.2f}s"
                elif cmd_is_blocked:
                    reason = f"ignored stale/blocked traj_id={self.blocked_traj_id}"
                elif self.last_cmd is None:
                    reason = "no /position_cmd yet"
                else:
                    reason = f"/position_cmd timeout > {self.cmd_timeout:.2f}s"
                self._set_mode_tag("HOVER_HOLD", reason)
                self.pub_raw.publish(self._build_hover_msg(now, self.hover_pose))

            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("px4_pos_bridge")
    Px4PosBridge().spin()
