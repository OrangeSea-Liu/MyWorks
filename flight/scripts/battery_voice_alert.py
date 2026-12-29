#!/usr/bin/env python3
"""Lightweight 6S battery voice alert daemon for Orange Pi 5 Plus (ES8388).

Features:
  - Offline Chinese voice + beep alerts at 75%, 50%, and 25% (flight/audio/battery_*.wav).
  - Dual-mode zero-conflict telemetry:
      * Reads MAVLink v2 SYS_STATUS directly from /dev/ttyS6 @ 921600 (read-only) when MAVROS is not running.
      * Automatically closes /dev/ttyS6 the instant mavros_node starts and switches to ROS /mavros/battery.
  - Smoothing + 3s hold confirmation prevents false alarms from brief throttle voltage sag.
  - Auto-applies ES8388 Speaker + left-only Output 2 gain before every playback.

Usage:
  Daemon (systemd / standalone):
    python3 flight/scripts/battery_voice_alert.py
  Preview all 3 voice alerts:
    python3 flight/scripts/battery_voice_alert.py --test
"""
import argparse
import collections
import math
import os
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
DEFAULT_PULSE_SINK = "alsa_output.platform-es8388-sound.stereo-fallback"
DEFAULT_ALSA_DEV = "plughw:rockchipes8388,0"
DEFAULT_SPK_VOL = 17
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
    print(f"[{ts}] [battery_alert] {msg}", flush=True)


def wav_path_for(thr):
    return os.path.join(AUDIO_DIR, f"battery_{thr}.wav")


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
        f'paplay --device="{pulse_sink}" "{path}" 2>/dev/null '
        f'|| aplay -q -D "{alsa_dev}" "{path}" 2>/dev/null'
    )
    if blocking:
        subprocess.run(["bash", "-c", cmd], env=env, check=False)
    else:
        subprocess.Popen(["bash", "-c", cmd], env=env)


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
                # If already well below a non-critical threshold at boot (e.g. booted at 64%),
                # silently mark that higher threshold as passed so we don't falsely say "75%".
                for thr in self.thresholds:
                    if thr > self.lowest_thr and avg_pct < thr - 5.0:
                        self.triggered[thr] = True
                log(f"Initial battery: {avg_pct:.1f}% ({voltage:.2f} V)")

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


class MavlinkV2BatteryParser:
    """Minimal zero-dependency parser for MAVLink v2 SYS_STATUS (msg_id=1)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        results = []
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
            if i + 10 > n:
                break
            plen = self.buf[i + 1]
            incompat = self.buf[i + 2]
            sig_len = 13 if (incompat & 0x01) else 0
            total_len = 10 + plen + 2 + sig_len
            if i + total_len > n:
                break
            msgid = self.buf[i + 7] | (self.buf[i + 8] << 8) | (self.buf[i + 9] << 16)
            if msgid == 1 and plen >= 16:  # SYS_STATUS
                payload = self.buf[i + 10 : i + 10 + plen]
                # voltage_battery: uint16 mV at offset 14; battery_remaining: int8 % at offset 30
                v_mv = struct.unpack_from("<H", payload, 14)[0]
                rem = struct.unpack_from("<b", payload, 30)[0] if plen >= 31 else -1
                if v_mv != 0xFFFF and v_mv > 5000:
                    pct = float(rem) if 0 <= rem <= 100 else None
                    results.append((v_mv / 1000.0, pct))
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
    parser = MavlinkV2BatteryParser()
    serial_fd = None
    ros_sub = None
    ros_inited = False
    mode = None

    # Make ROS Python packages importable if launched from systemd without sourcing setup.bash
    for p in ("/opt/ros/noetic/lib/python3/dist-packages",):
        if os.path.isdir(p) and p not in sys.path:
            sys.path.append(p)

    log(f"Started (serial={serial_dev}@{serial_baud}, vol={spk_vol}, thresholds={THRESHOLDS}%)")

    while not stop_event.is_set():
        mavros_up = is_mavros_running()

        if mavros_up:
            # Immediately release serial port so MAVROS has exclusive access
            if serial_fd is not None:
                try:
                    os.close(serial_fd)
                except OSError:
                    pass
                serial_fd = None
                log("Released serial port for mavros_node; switching to ROS /mavros/battery")

            if mode != "ros":
                mode = "ros"
            if ros_sub is None:
                try:
                    import rospy
                    from sensor_msgs.msg import BatteryState

                    rospy.get_master().getSystemState()
                    if not ros_inited:
                        rospy.init_node("battery_voice_alert", anonymous=True, disable_signals=True)
                        ros_inited = True

                    def _cb(msg):
                        pct = msg.percentage * 100.0 if (math.isfinite(msg.percentage) and 0.0 <= msg.percentage <= 1.0) else None
                        sm.feed(msg.voltage, pct)

                    ros_sub = rospy.Subscriber("/mavros/battery", BatteryState, _cb, queue_size=5)
                    log("Subscribed to ROS /mavros/battery")
                except Exception:
                    pass
            stop_event.wait(0.5)
            continue

        # MAVROS is not running -> tear down ROS subscriber if any, monitor serial directly
        if ros_sub is not None:
            try:
                ros_sub.unregister()
            except Exception:
                pass
            ros_sub = None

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
                    for voltage, pct in parser.feed(chunk):
                        sm.feed(voltage, pct)
        except OSError:
            try:
                os.close(serial_fd)
            except OSError:
                pass
            serial_fd = None
            stop_event.wait(1.0)

    if serial_fd is not None:
        try:
            os.close(serial_fd)
        except OSError:
            pass
    log("Stopped cleanly")


def run_self_test(spk_vol):
    for thr in THRESHOLDS:
        p = wav_path_for(thr)
        print(f"[test] Playing {thr}% voice alert: {p}", flush=True)
        play_wav(p, spk_vol=spk_vol, blocking=True)
        time.sleep(0.4)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Lightweight 6S battery voice alert daemon")
    ap.add_argument("--test", action="store_true", help="Play 75%, 50%, 25% voice alerts once and exit")
    ap.add_argument("--serial", default=DEFAULT_SERIAL_DEV, help="FCU serial port (default: /dev/ttyS6)")
    ap.add_argument("--baud", type=int, default=DEFAULT_SERIAL_BAUD, help="FCU baud rate (default: 921600)")
    ap.add_argument("--vol", type=int, default=DEFAULT_SPK_VOL, help="ES8388 Output 2 volume 0..33 (default: 17)")
    args, _ = ap.parse_known_args()
    if args.test:
        run_self_test(args.vol)
    else:
        run_daemon(args.serial, args.baud, args.vol)
