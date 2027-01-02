#!/usr/bin/env python3
"""Lightweight drone health & battery voice monitor daemon for Orange Pi 5 Plus (ES8388).

Features:
  - Offline Chinese voice alerts (flight/audio/*.wav):
      * Remaining battery percentage once per system boot, after three valid samples.
      * 6S battery remaining thresholds: 75%, 50%, 25% (repeat every 30s below 25%).
      * Hardware link checks: FCU connected/disconnected, Mid-360 LiDAR connected/disconnected.
      * Localization checks: /body_odometry ready/lost (no false alarm when ROS stops).
      * Flight status transitions: armed/disarmed, OFFBOARD/POSCTL/ALTCTL/MANUAL mode switches.
      * System checks: SoC overheat (>= 80 C) and low disk space (< 5 GB).
  - Dual-mode zero-conflict telemetry:
      * Reads MAVLink v2 HEARTBEAT/SYS_STATUS directly from /dev/ttyS6 @ 921600 (read-only) when MAVROS is not running.
      * Automatically closes /dev/ttyS6 the instant mavros_node starts and switches to ROS /mavros/*.
  - Smoothing + 3s hold confirmation prevents false alarms from brief throttle voltage sag.
  - Auto-applies ES8388 Speaker + left-only Output 2 gain before every playback.

Usage:
  Daemon (systemd / standalone):
    python3 flight/scripts/drone_voice_monitor.py
  Preview all voice alerts:
    python3 flight/scripts/drone_voice_monitor.py --test
"""
import argparse
import collections
import math
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import sys
import termios
import threading
import time


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
AUDIO_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "audio"))

DEFAULT_SERIAL_DEV = "/dev/ttyS6"
DEFAULT_SERIAL_BAUD = 921600
DEFAULT_LIDAR_IP = "192.168.1.185"
DEFAULT_LIDAR_IFACE = "enP4p65s0"
DEFAULT_PULSE_SINK = "alsa_output.platform-es8388-sound.stereo-fallback"
DEFAULT_ALSA_DEV = "plughw:rockchipes8388,0"
DEFAULT_SPK_VOL = 20
THRESHOLDS = (75, 50, 25)

BAUD_MAP = {
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
    460800: termios.B460800,
    921600: termios.B921600,
}


def log(msg):
    ts = time.strftime("%H:%M:%S")
    print(f"[{ts}] [voice_monitor] {msg}", flush=True)


def wav_path_for(thr):
    return os.path.join(AUDIO_DIR, f"battery_{thr}.wav")


def health_wav_path(name):
    return os.path.join(AUDIO_DIR, f"{name}.wav")


_PLAY_LOCK = threading.Lock()


def play_wav(path, spk_vol=DEFAULT_SPK_VOL, pulse_sink=DEFAULT_PULSE_SINK,
             alsa_dev=DEFAULT_ALSA_DEV, blocking=False):
    if not os.path.isfile(path):
        log(f"Missing audio file: {path}")
        return
    env = os.environ.copy()
    env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    if os.path.exists("/tmp/pulse-socket"):
        env.setdefault("PULSE_SERVER", "unix:/tmp/pulse-socket")
    cmd = (
        f"amixer -q -c rockchipes8388 sset 'Speaker' on 2>/dev/null; "
        f"amixer -q -c rockchipes8388 sset 'Output 2' {int(spk_vol)},0 2>/dev/null; "
        f'paplay --latency-msec=80 --device="{pulse_sink}" "{path}" 2>/dev/null '
        f'|| aplay -q -D "{alsa_dev}" "{path}" 2>/dev/null'
    )

    def _run():
        with _PLAY_LOCK:
            result = subprocess.run(["bash", "-c", cmd], env=env, check=False)
            time.sleep(0.25)
            return result.returncode == 0

    if blocking:
        return _run()
    else:
        threading.Thread(target=_run, daemon=True).start()


def announce_boot_battery(percent, spk_vol):
    # Serial diagnostics temporarily restart this service within the same boot.
    marker = Path.home() / ".cache" / "drone_voice_monitor" / "battery_boot_id"
    try:
        boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        if marker.exists() and marker.read_text().strip() == boot_id:
            return
    except OSError as exc:
        log(f"Cannot check battery announcement marker: {exc}")
        boot_id = None

    path = os.path.join(AUDIO_DIR, "startup", f"{percent}.wav")
    for delay in (0, 2, 5):
        time.sleep(delay)
        if play_wav(path, spk_vol=spk_vol, blocking=True):
            log(f"Boot battery announcement played: {percent}%")
            if boot_id:
                try:
                    marker.parent.mkdir(parents=True, exist_ok=True)
                    marker.write_text(boot_id)
                except OSError as exc:
                    log(f"Cannot save battery announcement marker: {exc}")
            return
    log(f"Boot battery announcement failed: {percent}%")


def is_mavros_running():
    try:
        for entry in os.scandir("/proc"):
            if not entry.name.isdigit():
                continue
            try:
                with open(os.path.join(entry.path, "comm"), "r") as f:
                    if f.read().strip() == "mavros_node":
                        return True
            except OSError:
                continue
    except OSError:
        pass
    return False


def is_external_flight_stack_running():
    """Check if fastlio_mapping_global or mavros_node is already running."""
    targets = {"mavros_node", "fastlio_mapping"}
    try:
        for entry in os.scandir("/proc"):
            if not entry.name.isdigit():
                continue
            try:
                with open(os.path.join(entry.path, "comm"), "r") as f:
                    if f.read().strip() in targets:
                        return True
            except OSError:
                continue
    except OSError:
        pass
    return False


class RcStackController:
    """Controls onboard localization & planning stack (run_flight.sh fly) via RC CH6 3-way switch.

    CH6 mapping (aligned with PX4 RC_MAP_OFFB_SW=6, RC_OFFB_TH=0.75):
      - Gear 1 (PWM < 1280, ~1075)  : Stop localization stack (ONLY when DISARMED).
      - Gear 2 (1350 <= PWM <= 1680): Start localization stack (manual/POSCTL ready).
      - Gear 3 (PWM > 1750, ~1913)  : Keep localization stack running + PX4 enters OFFBOARD.
    """

    CH6_OFF_MAX = 1280
    CH6_ON_MIN = 1350
    DEBOUNCE_START_SEC = 0.6
    DEBOUNCE_STOP_SEC = 0.8
    RESTART_COOLDOWN_SEC = 6.0

    def __init__(self, spk_vol=DEFAULT_SPK_VOL):
        self.spk_vol = spk_vol
        self.root_dir = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
        self.flight_script = os.path.join(self.root_dir, "flight", "run_flight.sh")
        self.lock = threading.Lock()
        self.proc = None
        self.want_on_since = None
        self.want_off_since = None
        self.last_stop_t = 0.0
        self.warned_armed_hold = False
        self.logged_external = False

    @staticmethod
    def is_rc_valid(channels):
        if not channels or len(channels) < 8:
            return False
        ch3, ch5, ch6, ch7, ch8 = channels[2], channels[4], channels[5], channels[6], channels[7]
        # Reject receiver failsafe when RC transmitter is powered OFF (CH3=875, CH5..8=1514)
        if not (980 <= ch3 <= 2150 and 950 <= ch6 <= 2150):
            return False
        if (1495 <= ch5 <= 1535 and 1495 <= ch6 <= 1535
                and 1495 <= ch7 <= 1535 and 1495 <= ch8 <= 1535):
            return False
        return True

    def is_managed_alive(self):
        with self.lock:
            if self.proc is not None:
                if self.proc.poll() is None:
                    return True
                log(f"Managed flight stack exited with code {self.proc.returncode}")
                self.proc = None
            return False

    def update(self, channels, armed, close_serial_cb, on_ros_down_cb):
        if not self.is_rc_valid(channels):
            self.want_on_since = None
            self.want_off_since = None
            return

        ch6 = channels[5]
        now = time.monotonic()
        alive = self.is_managed_alive()

        # Gear 2 (localization ON) or Gear 3 (localization ON + PX4 OFFBOARD)
        if ch6 >= self.CH6_ON_MIN:
            self.want_off_since = None
            self.warned_armed_hold = False
            if alive:
                self.want_on_since = None
                return
            if (now - self.last_stop_t) < self.RESTART_COOLDOWN_SEC:
                return
            if self.want_on_since is None:
                self.want_on_since = now
                return
            if (now - self.want_on_since) >= self.DEBOUNCE_START_SEC:
                self.want_on_since = None
                if is_external_flight_stack_running():
                    if not self.logged_external:
                        log("RC CH6 ON: flight stack already running externally; adopting monitor")
                        self.logged_external = True
                    return
                self.logged_external = False
                self._start_stack(ch6, close_serial_cb)

        # Gear 1 (localization OFF)
        elif ch6 <= self.CH6_OFF_MAX:
            self.want_on_since = None
            self.logged_external = False
            if not alive:
                self.want_off_since = None
                return
            # CRITICAL FLIGHT SAFETY LOCK: never kill localization while armed in mid-air!
            if armed is not False:
                self.want_off_since = None
                if not self.warned_armed_hold:
                    log(f"RC CH6={ch6} (OFF) ignored because FCU is ARMED; keeping localization alive until DISARMED")
                    self.warned_armed_hold = True
                return
            if self.want_off_since is None:
                self.want_off_since = now
                return
            if (now - self.want_off_since) >= self.DEBOUNCE_STOP_SEC:
                self.want_off_since = None
                self._stop_stack(ch6, on_ros_down_cb)
        else:
            self.want_on_since = None
            self.want_off_since = None

    def _start_stack(self, ch6, close_serial_cb):
        log(f"RC CH6={ch6} -> starting onboard localization stack ({self.flight_script} fly)")
        close_serial_cb()
        start_wav = health_wav_path("odom_starting")
        if os.path.isfile(start_wav):
            play_wav(start_wav, spk_vol=self.spk_vol)
        env = os.environ.copy()
        for k in ("ROS_MASTER_URI", "ROS_IP", "ROS_HOSTNAME"):
            env.pop(k, None)
        try:
            proc = subprocess.Popen(
                [self.flight_script, "fly"],
                cwd=self.root_dir,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            with self.lock:
                self.proc = proc
            log(f"Spawned flight stack pid={proc.pid}")
        except OSError as exc:
            log(f"Failed to start flight stack: {exc}")

    def _stop_stack(self, ch6, on_ros_down_cb):
        with self.lock:
            proc = self.proc
            self.proc = None
            self.last_stop_t = time.monotonic()
        if proc is None or proc.poll() is not None:
            return
        log(f"RC CH6={ch6} (DISARMED) -> stopping onboard localization stack pid={proc.pid}")
        on_ros_down_cb()
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGINT)
        except OSError:
            pass
        t0 = time.monotonic()
        while proc.poll() is None and (time.monotonic() - t0) < 5.0:
            time.sleep(0.15)
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except OSError:
                pass
            t1 = time.monotonic()
            while proc.poll() is None and (time.monotonic() - t1) < 2.0:
                time.sleep(0.1)
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except OSError:
                pass
        log("Onboard localization stack stopped cleanly")
        stop_wav = health_wav_path("odom_stopped")
        if os.path.isfile(stop_wav):
            play_wav(stop_wav, spk_vol=self.spk_vol)


class BatteryStateMachine:
    def __init__(self, thresholds=THRESHOLDS, n_cells=6, v_empty=3.60, v_full=4.20,
                 confirm_sec=3.0, hysteresis_pct=8.0, low_repeat_sec=30.0, spk_vol=DEFAULT_SPK_VOL):
        self.thresholds = sorted([int(t) for t in thresholds], reverse=True)
        self.lowest_thr = min(self.thresholds)
        self.n_cells = n_cells
        self.v_empty = v_empty
        self.v_full = v_full
        self.confirm_sec = confirm_sec
        self.hysteresis_pct = hysteresis_pct
        self.low_repeat_sec = low_repeat_sec
        self.spk_vol = spk_vol

        self.lock = threading.Lock()
        self.window = collections.deque(maxlen=15)
        self.initialized = False
        self.below_since = {t: None for t in self.thresholds}
        self.triggered = {t: False for t in self.thresholds}
        self.last_low_alert_t = 0.0

    def feed(self, voltage, pct=None):
        if voltage is None or not math.isfinite(voltage) or voltage < 5.0 or voltage > 60.0:
            return
        if pct is None or not math.isfinite(pct) or pct < 0.0 or pct > 100.0:
            v_cell = voltage / max(1, self.n_cells)
            pct = 100.0 * (v_cell - self.v_empty) / max(1e-3, self.v_full - self.v_empty)
            pct = max(0.0, min(100.0, pct))

        now = time.monotonic()
        with self.lock:
            self.window.append(pct)
            if len(self.window) < 3:
                return
            avg_pct = sum(self.window) / len(self.window)

            if not self.initialized:
                self.initialized = True
                # Skip redundant milestones, but always keep the critical warning.
                for thr in self.thresholds:
                    if thr > self.lowest_thr and avg_pct <= thr:
                        self.triggered[thr] = True
                log(f"Initial battery: {avg_pct:.1f}% ({voltage:.2f} V)")
                threading.Thread(target=announce_boot_battery,
                                 args=(int(avg_pct + 0.5), self.spk_vol), daemon=True).start()

            played_this_tick = False
            for thr in reversed(self.thresholds):
                if avg_pct <= thr:
                    if self.below_since[thr] is None:
                        self.below_since[thr] = now
                    held = (now - self.below_since[thr]) >= self.confirm_sec
                    if held and not self.triggered[thr]:
                        self.triggered[thr] = True
                        if not played_this_tick:
                            log(f"Alert <= {thr}% (now {avg_pct:.1f}%, {voltage:.2f} V)")
                            play_wav(wav_path_for(thr), spk_vol=self.spk_vol)
                            played_this_tick = True
                            if thr == self.lowest_thr:
                                self.last_low_alert_t = now
                    elif (
                        thr == self.lowest_thr
                        and self.triggered[thr]
                        and self.low_repeat_sec > 0.0
                        and (now - self.last_low_alert_t) >= self.low_repeat_sec
                    ):
                        log(f"Low battery reminder <= {thr}% (now {avg_pct:.1f}%, {voltage:.2f} V)")
                        play_wav(wav_path_for(thr), spk_vol=self.spk_vol)
                        self.last_low_alert_t = now
                else:
                    self.below_since[thr] = None
                    if self.triggered[thr] and avg_pct >= thr + self.hysteresis_pct:
                        self.triggered[thr] = False


def px4_custom_mode_to_name(custom_mode):
    main_mode = (custom_mode >> 16) & 0xFF
    sub_mode = (custom_mode >> 24) & 0xFF
    if main_mode == 6:
        return "OFFBOARD"
    if main_mode == 3:
        return "POSCTL"
    if main_mode == 2:
        return "ALTCTL"
    if main_mode in (1, 5, 7):
        return "MANUAL"
    if main_mode == 4:
        return {5: "AUTO.RTL", 6: "AUTO.LAND", 3: "AUTO.LOITER"}.get(sub_mode, "AUTO")
    return ""


def mode_name_to_wav(mode_str):
    m = (mode_str or "").upper()
    if m == "OFFBOARD":
        return "mode_offboard"
    if m == "POSCTL":
        return "mode_posctl"
    if m == "ALTCTL":
        return "mode_altctl"
    if m in ("MANUAL", "STABILIZED", "ACRO", "RATTITUDE"):
        return "mode_manual"
    return None


def read_max_cpu_temp_c():
    max_t = None
    try:
        for entry in os.scandir("/sys/class/thermal"):
            if not entry.name.startswith("thermal_zone"):
                continue
            try:
                with open(os.path.join(entry.path, "temp"), "r") as f:
                    val = int(f.read().strip()) / 1000.0
                if 0.0 < val < 130.0:
                    max_t = val if max_t is None else max(max_t, val)
            except (OSError, ValueError):
                continue
    except OSError:
        pass
    return max_t


def read_disk_free_gb(path="/"):
    try:
        st = os.statvfs(path)
        return (st.f_bavail * st.f_frsize) / (1024.0 ** 3)
    except OSError:
        return None


class HealthVoiceMonitor:
    """Announces FCU/LiDAR connect-disconnect, odometry, arm/mode transitions, and CPU/disk alerts."""

    def __init__(self, spk_vol=DEFAULT_SPK_VOL, odom_ready_frames=10,
                 odom_lost_sec=2.5, odom_lost_repeat_sec=15.0,
                 fcu_disconnect_sec=5.0, lidar_disconnect_sec=6.0,
                 cpu_temp_hi_c=80.0, cpu_temp_lo_c=72.0, cpu_repeat_sec=60.0,
                 disk_min_gb=5.0, disk_repeat_sec=300.0):
        self.spk_vol = spk_vol
        self.odom_ready_frames = odom_ready_frames
        self.odom_lost_sec = odom_lost_sec
        self.odom_lost_repeat_sec = odom_lost_repeat_sec
        self.fcu_disconnect_sec = fcu_disconnect_sec
        self.lidar_disconnect_sec = lidar_disconnect_sec
        self.cpu_temp_hi_c = cpu_temp_hi_c
        self.cpu_temp_lo_c = cpu_temp_lo_c
        self.cpu_repeat_sec = cpu_repeat_sec
        self.disk_min_gb = disk_min_gb
        self.disk_repeat_sec = disk_repeat_sec

        self.lock = threading.Lock()
        self.fcu_connected = False
        self.last_fcu_t = 0.0
        self.last_armed = None
        self.last_mode_wav = None

        self.lidar_connected = False
        self.last_lidar_t = 0.0

        self.odom_count = 0
        self.odom_ready = False
        self.odom_lost = False
        self.last_odom_t = 0.0
        self.last_odom_lost_alert_t = 0.0

        self.last_sys_check_t = 0.0
        self.cpu_overheated = False
        self.last_cpu_alert_t = 0.0
        self.last_disk_alert_t = 0.0

    def on_fcu_alive(self):
        now = time.monotonic()
        with self.lock:
            self.last_fcu_t = now
            if not self.fcu_connected:
                self.fcu_connected = True
                log("Health: FCU connected -> playing fcu_connected.wav")
                play_wav(health_wav_path("fcu_connected"), spk_vol=self.spk_vol)

    def on_fcu_status(self, armed, mode_str):
        """Track arm/disarm and flight mode transitions (silent on initial observation)."""
        self.on_fcu_alive()
        mode_wav = mode_name_to_wav(mode_str)
        with self.lock:
            if self.last_armed is None:
                self.last_armed = bool(armed)
            elif bool(armed) != self.last_armed:
                self.last_armed = bool(armed)
                wav_name = "armed" if self.last_armed else "disarmed"
                log(f"Health: FCU {'ARMED' if self.last_armed else 'DISARMED'} -> playing {wav_name}.wav")
                play_wav(health_wav_path(wav_name), spk_vol=self.spk_vol)

            if mode_wav is not None:
                if self.last_mode_wav is None:
                    self.last_mode_wav = mode_wav
                elif mode_wav != self.last_mode_wav:
                    self.last_mode_wav = mode_wav
                    log(f"Health: Flight mode -> {mode_str} -> playing {mode_wav}.wav")
                    play_wav(health_wav_path(mode_wav), spk_vol=self.spk_vol)

    def on_lidar_alive(self):
        now = time.monotonic()
        with self.lock:
            self.last_lidar_t = now
            if not self.lidar_connected:
                self.lidar_connected = True
                log("Health: LiDAR connected -> playing lidar_connected.wav")
                play_wav(health_wav_path("lidar_connected"), spk_vol=self.spk_vol)

    def on_odom(self, x, y, z):
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            return
        now = time.monotonic()
        with self.lock:
            self.last_odom_t = now
            if self.odom_lost:
                self.odom_lost = False
                self.odom_count = self.odom_ready_frames
                log("Health: Odometry recovered -> playing odom_ready.wav")
                play_wav(health_wav_path("odom_ready"), spk_vol=self.spk_vol)
                return
            if not self.odom_ready:
                self.odom_count += 1
                if self.odom_count >= self.odom_ready_frames:
                    self.odom_ready = True
                    log("Health: Odometry ready -> playing odom_ready.wav")
                    play_wav(health_wav_path("odom_ready"), spk_vol=self.spk_vol)

    def on_ros_down(self):
        """Silently reset odom state when user stops ROS (avoids false odom_lost alarm)."""
        with self.lock:
            if self.odom_ready or self.odom_count > 0:
                self.odom_count = 0
                self.odom_ready = False
                self.odom_lost = False

    def tick(self, ros_alive):
        now = time.monotonic()
        with self.lock:
            if self.fcu_connected and (now - self.last_fcu_t) > self.fcu_disconnect_sec:
                self.fcu_connected = False
                log("Health: FCU disconnected -> playing fcu_disconnected.wav")
                play_wav(health_wav_path("fcu_disconnected"), spk_vol=self.spk_vol)

            if self.lidar_connected and (now - self.last_lidar_t) > self.lidar_disconnect_sec:
                self.lidar_connected = False
                log("Health: LiDAR disconnected -> playing lidar_disconnected.wav")
                play_wav(health_wav_path("lidar_disconnected"), spk_vol=self.spk_vol)

            if ros_alive and self.odom_ready and (now - self.last_odom_t) > self.odom_lost_sec:
                if not self.odom_lost or (now - self.last_odom_lost_alert_t) >= self.odom_lost_repeat_sec:
                    self.odom_lost = True
                    self.last_odom_lost_alert_t = now
                    log("Health: Odometry lost -> playing odom_lost.wav")
                    play_wav(health_wav_path("odom_lost"), spk_vol=self.spk_vol)

            if (now - self.last_sys_check_t) >= 10.0:
                self.last_sys_check_t = now
                temp_c = read_max_cpu_temp_c()
                if temp_c is not None:
                    if temp_c >= self.cpu_temp_hi_c:
                        if not self.cpu_overheated or (now - self.last_cpu_alert_t) >= self.cpu_repeat_sec:
                            self.cpu_overheated = True
                            self.last_cpu_alert_t = now
                            log(f"Health: CPU overheat ({temp_c:.1f} C) -> playing cpu_overheat.wav")
                            play_wav(health_wav_path("cpu_overheat"), spk_vol=self.spk_vol)
                    elif self.cpu_overheated and temp_c <= self.cpu_temp_lo_c:
                        self.cpu_overheated = False

                free_gb = read_disk_free_gb("/")
                if free_gb is not None and free_gb < self.disk_min_gb:
                    if self.last_disk_alert_t == 0.0 or (now - self.last_disk_alert_t) >= self.disk_repeat_sec:
                        self.last_disk_alert_t = now
                        log(f"Health: Low disk space ({free_gb:.1f} GB free) -> playing disk_low.wav")
                        play_wav(health_wav_path("disk_low"), spk_vol=self.spk_vol)


_CRC_TBL = []
for _b in range(256):
    _c = _b
    _c ^= (_c << 4) & 0xFF
    _CRC_TBL.append(((_c << 8) ^ (_c << 3) ^ (_c >> 4)) & 0xFFFF)


def _x25_crc(data, crc_extra):
    crc = 0xFFFF
    for b in data:
        crc = ((crc >> 8) ^ _CRC_TBL[(b ^ crc) & 0xFF]) & 0xFFFF
    return ((crc >> 8) ^ _CRC_TBL[(crc_extra ^ crc) & 0xFF]) & 0xFFFF


class MavlinkV2BatteryParser:
    """Minimal zero-dependency parser for MAVLink v2 HEARTBEAT (0), SYS_STATUS (1), and RC_CHANNELS (65)."""

    def __init__(self):
        self.buf = bytearray()
        self.saw_heartbeat = False
        self.last_hb_status = None  # (armed, mode_str)
        self.last_rc_channels = None  # tuple of uint16 PWM values

    def feed(self, chunk):
        results = []
        self.saw_heartbeat = False
        self.last_hb_status = None
        self.last_rc_channels = None
        self.buf.extend(chunk)
        # Keep buffer bounded
        if len(self.buf) > 4096:
            del self.buf[:-1024]

        i = 0
        n = len(self.buf)
        while i < n:
            if self.buf[i] != 0xFD:
                i += 1
                continue
            if i + 12 > n:
                break
            plen = self.buf[i + 1]
            incompat = self.buf[i + 2]
            if incompat & ~0x01:
                i += 1
                continue
            sig_len = 13 if (incompat & 0x01) else 0
            total_len = 10 + plen + 2 + sig_len
            if i + total_len > n:
                break
            msgid = self.buf[i + 7] | (self.buf[i + 8] << 8) | (self.buf[i + 9] << 16)
            rx_crc = self.buf[i + 10 + plen] | (self.buf[i + 11 + plen] << 8)
            if msgid == 0 and plen >= 7:  # HEARTBEAT (crc_extra=50)
                if _x25_crc(self.buf[i + 1 : i + 10 + plen], 50) == rx_crc:
                    payload = self.buf[i + 10 : i + 10 + plen]
                    custom_mode = struct.unpack_from("<I", payload, 0)[0]
                    mtype = payload[4]
                    base_mode = payload[6]
                    if mtype != 6:
                        self.saw_heartbeat = True
                        armed = bool(base_mode & 0x80)
                        self.last_hb_status = (armed, px4_custom_mode_to_name(custom_mode))
            elif msgid == 1 and plen >= 16:  # SYS_STATUS (crc_extra=124)
                if _x25_crc(self.buf[i + 1 : i + 10 + plen], 124) == rx_crc:
                    self.saw_heartbeat = True
                    payload = self.buf[i + 10 : i + 10 + plen]
                    v_mv = struct.unpack_from("<H", payload, 14)[0]
                    rem = struct.unpack_from("<b", payload, 30)[0] if plen >= 31 else -1
                    if v_mv != 0xFFFF and v_mv > 5000:
                        pct = float(rem) if 0 <= rem <= 100 else None
                        results.append((v_mv / 1000.0, pct))
            elif msgid == 65 and plen >= 20:  # RC_CHANNELS (crc_extra=118)
                if _x25_crc(self.buf[i + 1 : i + 10 + plen], 118) == rx_crc:
                    self.saw_heartbeat = True
                    payload = bytes(self.buf[i + 10 : i + 10 + plen]).ljust(42, b"\x00")
                    chans = struct.unpack_from("<18H", payload, 4)
                    self.last_rc_channels = chans
            i += total_len

        if i > 0:
            del self.buf[:i]
        return results


def open_serial_ro(dev, baud):
    fd = os.open(dev, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = attrs[1] = attrs[3] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    bconst = BAUD_MAP.get(baud, termios.B921600)
    attrs[4] = attrs[5] = bconst
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def run_daemon(serial_dev, serial_baud, spk_vol):
    stop_event = threading.Event()

    def _sig(_signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    sm = BatteryStateMachine(spk_vol=spk_vol)
    health = HealthVoiceMonitor(spk_vol=spk_vol)
    rc_ctrl = RcStackController(spk_vol=spk_vol)
    parser = MavlinkV2BatteryParser()
    serial_fd = None
    ros_sub_bat = None
    ros_sub_state = None
    ros_sub_rc = None
    ros_sub_odom = None
    ros_sub_lidar = None
    ros_inited = False
    ros_alive = False
    mode = None

    def _close_serial():
        nonlocal serial_fd
        if serial_fd is not None:
            try:
                os.close(serial_fd)
            except OSError:
                pass
            serial_fd = None

    # Lightweight background ping thread for Mid-360s connectivity (works even without ROS)
    def _lidar_ping_loop():
        while not stop_event.is_set():
            r = subprocess.run(
                ["ping", "-c", "1", "-W", "1", "-I", DEFAULT_LIDAR_IFACE, DEFAULT_LIDAR_IP],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
            if r.returncode == 0:
                health.on_lidar_alive()
            stop_event.wait(2.5)

    threading.Thread(target=_lidar_ping_loop, daemon=True).start()

    # Make ROS Python packages importable if launched from systemd without sourcing setup.bash
    for p in ("/opt/ros/noetic/lib/python3/dist-packages",):
        if os.path.isdir(p) and p not in sys.path:
            sys.path.append(p)

    log(f"Started (serial={serial_dev}@{serial_baud}, lidar={DEFAULT_LIDAR_IP}, vol={spk_vol}, thresholds={THRESHOLDS}%, health=on, rc_ch6_stack=on)")

    def _ensure_ros_subs(want_mavros):
        nonlocal ros_sub_bat, ros_sub_state, ros_sub_rc, ros_sub_odom, ros_sub_lidar, ros_inited, ros_alive
        try:
            import rospy
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import BatteryState

            rospy.get_master().getSystemState()
            ros_alive = True
            if not ros_inited:
                rospy.init_node("drone_voice_monitor", anonymous=True, disable_signals=True)
                ros_inited = True

            if ros_sub_odom is None:
                def _odom_cb(msg):
                    p = msg.pose.pose.position
                    health.on_odom(p.x, p.y, p.z)
                ros_sub_odom = rospy.Subscriber("/body_odometry", Odometry, _odom_cb, queue_size=5)
                log("Subscribed to ROS /body_odometry")

            if ros_sub_lidar is None:
                def _lidar_cb(_msg):
                    health.on_lidar_alive()
                ros_sub_lidar = rospy.Subscriber("/livox/lidar", rospy.AnyMsg, _lidar_cb, queue_size=5)

            if want_mavros:
                if ros_sub_bat is None:
                    def _bat_cb(msg):
                        pct = msg.percentage * 100.0 if (math.isfinite(msg.percentage) and 0.0 <= msg.percentage <= 1.0) else None
                        sm.feed(msg.voltage, pct)
                        health.on_fcu_alive()
                    ros_sub_bat = rospy.Subscriber("/mavros/battery", BatteryState, _bat_cb, queue_size=5)
                    log("Subscribed to ROS /mavros/battery")

                if ros_sub_state is None:
                    try:
                        from mavros_msgs.msg import State
                        def _state_cb(msg):
                            if msg.connected:
                                health.on_fcu_status(msg.armed, msg.mode)
                        ros_sub_state = rospy.Subscriber("/mavros/state", State, _state_cb, queue_size=5)
                    except Exception:
                        pass

                if ros_sub_rc is None:
                    try:
                        from mavros_msgs.msg import RCIn
                        def _rc_cb(msg):
                            rc_ctrl.update(msg.channels, health.last_armed, _close_serial, health.on_ros_down)
                        ros_sub_rc = rospy.Subscriber("/mavros/rc/in", RCIn, _rc_cb, queue_size=5)
                        log("Subscribed to ROS /mavros/rc/in")
                    except Exception:
                        pass
            else:
                for sub_attr in ("bat", "state", "rc"):
                    if sub_attr == "bat" and ros_sub_bat is not None:
                        try:
                            ros_sub_bat.unregister()
                        except Exception:
                            pass
                        ros_sub_bat = None
                    if sub_attr == "state" and ros_sub_state is not None:
                        try:
                            ros_sub_state.unregister()
                        except Exception:
                            pass
                        ros_sub_state = None
                    if sub_attr == "rc" and ros_sub_rc is not None:
                        try:
                            ros_sub_rc.unregister()
                        except Exception:
                            pass
                        ros_sub_rc = None
        except Exception:
            if ros_alive:
                ros_alive = False
                health.on_ros_down()
            for sub in (ros_sub_bat, ros_sub_state, ros_sub_rc, ros_sub_odom, ros_sub_lidar):
                if sub is not None:
                    try:
                        sub.unregister()
                    except Exception:
                        pass
            ros_sub_bat = ros_sub_state = ros_sub_rc = ros_sub_odom = ros_sub_lidar = None

    while not stop_event.is_set():
        mavros_up = is_mavros_running()
        stack_booting = rc_ctrl.is_managed_alive()
        _ensure_ros_subs(want_mavros=mavros_up)
        health.tick(ros_alive)

        if mavros_up or stack_booting:
            # Immediately release serial port so MAVROS has exclusive access
            if serial_fd is not None:
                _close_serial()
                log("Released serial port for mavros_node; switching to ROS /mavros/*")

            if mode != "ros":
                mode = "ros"
            stop_event.wait(0.3)
            continue

        if mode != "serial":
            mode = "serial"
            log(f"Switching to passive serial monitor on {serial_dev}@{serial_baud}")

        if serial_fd is None:
            if os.path.exists(serial_dev):
                try:
                    serial_fd = open_serial_ro(serial_dev, serial_baud)
                    parser = MavlinkV2BatteryParser()
                except OSError as exc:
                    log(f"Waiting for {serial_dev}: {exc}")
                    stop_event.wait(2.0)
                    continue
            else:
                stop_event.wait(2.0)
                continue

        try:
            r, _, _ = select.select([serial_fd], [], [], 0.4)
            if r:
                chunk = os.read(serial_fd, 512)
                if chunk:
                    bat_list = parser.feed(chunk)
                    if parser.last_hb_status is not None:
                        health.on_fcu_status(*parser.last_hb_status)
                    elif parser.saw_heartbeat:
                        health.on_fcu_alive()
                    for voltage, pct in bat_list:
                        sm.feed(voltage, pct)
                    if parser.last_rc_channels is not None:
                        rc_ctrl.update(parser.last_rc_channels, health.last_armed, _close_serial, health.on_ros_down)
        except OSError:
            _close_serial()
            stop_event.wait(1.0)

    _close_serial()
    log("Stopped cleanly")


def run_self_test(spk_vol):
    for name in (
        "fcu_connected",
        "fcu_disconnected",
        "lidar_connected",
        "lidar_disconnected",
        "odom_ready",
        "odom_lost",
    ):
        p = health_wav_path(name)
        print(f"[test] Playing health alert: {p}", flush=True)
        play_wav(p, spk_vol=spk_vol, blocking=True)
        time.sleep(0.3)
    for thr in THRESHOLDS:
        p = wav_path_for(thr)
        print(f"[test] Playing {thr}% voice alert: {p}", flush=True)
        play_wav(p, spk_vol=spk_vol, blocking=True)
        time.sleep(0.4)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Lightweight drone health & battery voice monitor daemon")
    ap.add_argument("--test", action="store_true", help="Play 75%, 50%, 25% voice alerts once and exit")
    ap.add_argument("--serial", default=DEFAULT_SERIAL_DEV, help="FCU serial port (default: /dev/ttyS6)")
    ap.add_argument("--baud", type=int, default=DEFAULT_SERIAL_BAUD, help="FCU baud rate (default: 921600)")
    ap.add_argument("--vol", type=int, default=DEFAULT_SPK_VOL, help="ES8388 Output 2 volume 0..33 (default: 17)")
    args, _ = ap.parse_known_args()
    if args.test:
        run_self_test(args.vol)
    else:
        run_daemon(args.serial, args.baud, args.vol)
