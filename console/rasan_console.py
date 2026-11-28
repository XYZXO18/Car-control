#!/usr/bin/env python3
"""
rasan_console.py -- the RASAN remote console as ONE application.

Run it:        python rasan_console.py
It opens the console in its own window (Edge or Chrome app window, else your
default browser).  Everything runs inside this one program:

  * the screen            the TJL console interface (folder `web`)
  * car data              the OBD values the base station receives from the car,
                          read over Wi-Fi (join TJL-RASAN first) -- base_station.py
  * the controller        Xbox pad -> steering / pedal commands   (OPTIONAL)
  * the transmitter       Arduino on USB, sends the commands by LoRa (OPTIONAL)
  * the camera            a USB camera shown in the camera panel  (OPTIONAL)

The controller, the Arduino and the camera are all optional: the console starts
without them and picks each one up when it appears.

The packets sent to the transmitter are exactly the ones xbox_sender_gui.py sent
(3 bytes, same check bits), so receiver.ino and transmitter.ino stay unchanged.

The rig has no position sensors and the receiver sends nothing back, so the
wheel angle is ESTIMATED by integrating the commands that are sent.  Calibrate
STEER_DEG_PER_S_PER_LEVEL once.  Pedals are shown from the car's own data
(throttle from OBD; brake derived from the speed drop), not from the commands.

    python rasan_console.py --dry-run             # never open a serial port
    python rasan_console.py --fake-car            # made-up car data
    python rasan_console.py --no-car-data         # do not read the base station
    python rasan_console.py --exclude-port COM12  # never open this serial port
    python rasan_console.py --camera 1            # start on camera 1 (V = next)
    python rasan_console.py --no-browser          # just print the address

Needs:  pip install pygame pyserial        (opencv-python only for the camera)
"""
import argparse
import atexit
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
import webbrowser
from collections import deque
from dataclasses import dataclass
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

# The pad is read without a window, so SDL must keep delivering its events.
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

try:
    import pygame
except ImportError:                      # the console still runs, without a controller
    pygame = None
try:
    import serial
    from serial.tools import list_ports
except ImportError:                      # ... and without a transmitter
    serial = None
    list_ports = None
try:
    import cv2
except ImportError:                      # ... and without a camera
    cv2 = None

from base_station import BaseStation

# =========================================================================
# Link settings (same as xbox_sender.py)
# =========================================================================
SERIAL_PORT = "COM5"      # preferred port; tried first if it exists
BAUD_RATE = 115200
ARDUINO_RESET_S = 2.0     # the Arduino reboots when the port is opened

# Must match AT+LEVEL on BOTH radio modules.
# level: (spreading factor, bandwidth kHz, coding-rate index 1=4/5 .. 4=4/8)
LORA_LEVEL = 0
LEVELS = {
    0: (11, 125, 4),
    1: (11, 250, 1),
    2: (11, 500, 1),
    3: (8, 250, 1),
    4: (8, 500, 2),
    5: (7, 500, 2),
}
PREAMBLE_SYMBOLS = 8
GUARD_S = 0.020


def lora_airtime(payload_bytes, level):
    """Estimated on-air time (s): explicit header, CRC off, 8-symbol preamble."""
    sf, bw, cr = LEVELS[level]
    t_sym = (2 ** sf) / (bw * 1000.0)
    de = 1 if t_sym > 0.016 else 0
    num = 8 * payload_bytes - 4 * sf + 28 - 20
    n_pay = 8 + max(math.ceil(num / (4 * (sf - 2 * de))) * (cr + 4), 0)
    return (PREAMBLE_SYMBOLS + 4.25 + n_pay) * t_sym


AIRTIME_S = lora_airtime(3, LORA_LEVEL)
PACKET_INTERVAL = AIRTIME_S + GUARD_S
HEARTBEAT_S = max(0.4, PACKET_INTERVAL * 2)  # resend at least this often when idle
REPEATS = 2         # every changed state is sent this many times
BUTTON_COPIES = 3   # a Back/Start press rides in at least this many packets

# =========================================================================
# Controller mapping (same as xbox_sender.py)
# =========================================================================
AXIS_LEFT_STICK_X = 0
AXIS_LEFT_TRIGGER = 4
AXIS_RIGHT_TRIGGER = 5
BUTTON_A = 0   # actuator speed down
BUTTON_B = 1   # steering speed down
BUTTON_X = 2   # steering speed up
BUTTON_Y = 3   # actuator speed up
BUTTON_LB = 4
BUTTON_RB = 5
BUTTON_BACK = 6
BUTTON_START = 7
BUTTON_L3 = 8  # stick click: re-centre the wheel estimate

DEADZONE = 0.15
SPEED_STEP = 25
TRIGGER_ENGAGE_THRESHOLD = -0.5
LEVEL_MAX = 7  # 3 bits per speed: 0 = stop, 1-7 = speed

# Receiver settings that matter for what the screen shows (receiver.ino)
STEP_DELAY_SLOW_US, STEP_DELAY_FAST_US = 1500, 300    # steering level 1 .. 7
ACT_MIN_PWM, ACT_MAX_PWM = 80, 255                    # actuator level 1 .. 7
FUEL_SPEED_PERCENT, BRAKE_SPEED_PERCENT = 50, 100

# =========================================================================
# Estimator -- CALIBRATE THIS (the rig has no position feedback)
# =========================================================================
STEER_DEG_PER_S_PER_LEVEL = 25.0  # wheel degrees per second at level 1; time a
                                  # full turn at a known level and adjust
STEER_MAX_DEG = 540.0             # wheel travel each side of centre

# A serial port that prints one of these is the BASE STATION, not the transmitter.
BASE_STATION_SIGNS = (b"HEALTH", b"TJL-RASAN", b"869.525")
USB_SERIAL_VIDS = {0x2341, 0x2A03, 0x1B4F, 0x1A86, 0x10C4, 0x0403}  # Arduino, CH340, CP210x, FTDI
USB_SERIAL_WORDS = ("arduino", "ch340", "ch341", "usb-serial", "usb serial", "cp210", "ftdi")


# =========================================================================
# Packet helpers (identical to xbox_sender.py)
# =========================================================================
def check4(b0, b1, b2):
    x = b0 ^ (b1 & 0xFC) ^ (b2 & 0xFC)
    return ((x ^ (x >> 4)) ^ 0x0A) & 0x0F


def make_packet(steer_dir, steer_level, a1_dir, a1_level, a2_dir, a2_level, back, start):
    # dir: 1 = right/forward, 0 = left/reverse. level 0 = stop.
    b0 = (0b00 << 6) | (steer_dir << 5) | (steer_level << 2) | (back << 1) | start
    b1 = (0b01 << 6) | (a1_dir << 5) | (a1_level << 2)
    b2 = (0b10 << 6) | (a2_dir << 5) | (a2_level << 2)
    chk = check4(b0, b1, b2)
    b1 |= (chk >> 2) & 0b11
    b2 |= chk & 0b11
    return bytes([b0, b1, b2])


def steer_cap(steer_speed):
    return 1 + round(steer_speed / 255 * (LEVEL_MAX - 1))


def steer_to_level(axis, steer_speed):
    if abs(axis) < DEADZONE:
        return 0, 0
    deflect = min(1.0, (abs(axis) - DEADZONE) / (1.0 - DEADZONE))
    level = max(1, round(deflect * steer_cap(steer_speed)))   # X/B setting = top speed
    return (1 if axis > 0 else 0), level


def actuator_level(speed):
    if speed <= 0:
        return 0
    return max(1, round(speed / 255 * LEVEL_MAX))


def level_to_pwm(level, percent=100):
    level = max(1, min(7, level))
    pwm = ACT_MIN_PWM + (ACT_MAX_PWM - ACT_MIN_PWM) * (level - 1) / 6
    return int(min(255, pwm * percent / 100))


def steps_per_s(level):
    if level <= 0:
        return 0
    delay = STEP_DELAY_SLOW_US + (STEP_DELAY_FAST_US - STEP_DELAY_SLOW_US) * (level - 1) / 6
    return round(1_000_000 / delay)


@dataclass
class Cmd:
    st_dir: int = 0
    st_level: int = 0
    a1_dir: int = 0
    a1_level: int = 0
    a2_dir: int = 0
    a2_level: int = 0


def find_ports(forced=None, exclude=(), skip=()):
    """Return [(device, description)] of ports worth trying, best first.

    Unknown ports (e.g. Windows' Bluetooth COM ports) are skipped on purpose --
    opening those can hang -- unless the user named one with --port.
    """
    if list_ports is None:
        return []
    found = []
    ignore = {p.upper() for p in list(exclude) + list(skip)}
    for p in list_ports.comports():
        if p.device.upper() in ignore:
            continue
        desc = p.description or p.device
        hay = (desc + " " + (p.manufacturer or "")).lower()
        if forced:
            if p.device.upper() == forced.upper():
                found.append((0, p.device, desc))
            continue
        if p.device.upper() == SERIAL_PORT.upper():
            found.append((0, p.device, desc))
        elif p.vid in USB_SERIAL_VIDS or any(w in hay for w in USB_SERIAL_WORDS):
            found.append((1, p.device, desc))
    found.sort(key=lambda t: (t[0], t[1]))
    return [(dev, desc) for _, dev, desc in found]


# =========================================================================
# The rig: controller + transmitter + estimates (no screen of its own)
# =========================================================================
class Rig:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.t = 0.0
        # controller
        self.joy = None
        self.joy_name = ""
        self.joy_note = ""
        self.next_joy_scan = 0.0
        # transmitter
        self.ser = None
        self.tx_state = "none"        # none | searching | resetting | ready
        self.tx_name = ""
        self.tx_msg = ""
        self.tx_ready_at = 0.0
        self.next_port_scan = 0.0
        self.not_tx = set()           # ports that turned out to be the base station
        self.sniff = b""
        # settings changed with X/B/Y/A
        self.steer_speed = 0
        self.actuator_speed = 100
        self.prev_btn = {"x": False, "b": False, "y": False, "a": False, "l3": False}
        # commanded state + estimate
        self.cmd = Cmd()
        self.held6 = self.held7 = 0
        self.angle = 0.0
        # link state
        self.desired = None
        self.repeats_left = 0
        self.last_send = 0.0
        self.left6 = self.left7 = 0
        self.sent = 0
        self.send_times = deque()
        self.last_packet = None
        self.thread = None
        self.pad_ok = pygame is not None
        if self.pad_ok:
            try:
                pygame.display.init()
                pygame.joystick.init()
            except Exception as ex:            # no usable controller support on this PC
                self.pad_ok = False
                self.joy_note = f"controller support unavailable ({ex})"
        elif pygame is None:
            self.joy_note = "pygame is not installed (pip install pygame)"
        if serial is None:
            self.tx_msg = "pyserial is not installed (pip install pyserial)"

    # ---------------------------------------------------------------- control
    def start(self):
        self.thread = threading.Thread(target=self._run, name="rig", daemon=True)
        self.thread.start()
        return self

    def _run(self):
        last = time.time()
        while not self.stop_event.is_set():
            now = time.time()
            dt = min(0.25, now - last)
            last = now
            try:
                with self.lock:
                    self._update(dt, now)
            except Exception as ex:             # never let the screen die over a pad hiccup
                self.tx_msg = f"internal error: {str(ex)[:60]}"
            self.stop_event.wait(1 / 60)

    def recenter(self):
        with self.lock:
            self.angle = 0.0

    def shutdown(self):
        """Tell the car to stop before the program ends."""
        self.stop_event.set()
        with self.lock:
            if self.tx_state == "ready" and self.ser is not None:
                stop = make_packet(0, 0, 0, 0, 0, 0, 0, 0)
                try:
                    for _ in range(3):
                        self.ser.write(stop)
                        time.sleep(PACKET_INTERVAL)
                except Exception:
                    pass
            try:
                if self.ser:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None

    # ---------------------------------------------------------------- state
    @property
    def tx_ok(self):
        return self.tx_state == "ready" and time.time() >= self.tx_ready_at

    def _update(self, dt, now):
        self.t += dt
        if self.pad_ok:
            try:
                pygame.event.pump()
            except pygame.error:
                pass
        self._poll_controller(now)
        self._poll_transmitter(now)
        if self.joy is not None:
            self._read_controller()
        else:
            self.cmd = Cmd()
            self.held6 = self.held7 = 0
        self._send(now)
        if self.tx_ok:
            self._integrate(dt)

    # ---- controller -------------------------------------------------------
    def _drop_joy(self):
        self.joy = None
        self.joy_name = ""
        self.cmd = Cmd()
        self.next_joy_scan = 0.0

    def _poll_controller(self, now):
        if not self.pad_ok:
            return
        if self.joy is not None:
            try:
                if not pygame.joystick.get_init():
                    raise pygame.error("joystick subsystem stopped")
                self.joy.get_axis(AXIS_LEFT_STICK_X)
            except pygame.error:
                self._drop_joy()
            return
        if now < self.next_joy_scan:
            return
        self.next_joy_scan = now + 0.5
        # re-initialising refreshes the device list, so a pad that was switched
        # on after start-up is picked up
        pygame.joystick.quit()
        pygame.joystick.init()
        best = None
        self.joy_note = ""
        for i in range(pygame.joystick.get_count()):
            try:
                j = pygame.joystick.Joystick(i)
                name = j.get_name()
                if j.get_numaxes() < 6 or j.get_numbuttons() < 8:
                    self.joy_note = f'Ignoring "{name}" (not an Xbox-style pad)'
                    continue
            except pygame.error:
                continue
            xboxy = any(w in name.lower() for w in ("xbox", "controller", "gamepad"))
            if best is None or (xboxy and not best[0]):
                best = (xboxy, j, name)
        if best:
            self.joy, self.joy_name = best[1], best[2]
            self.prev_btn = {k: True for k in self.prev_btn}  # no phantom presses

    def _read_controller(self):
        j = self.joy
        try:
            btn = {
                "x": j.get_button(BUTTON_X), "b": j.get_button(BUTTON_B),
                "y": j.get_button(BUTTON_Y), "a": j.get_button(BUTTON_A),
                "l3": j.get_button(BUTTON_L3),
            }
            stick = j.get_axis(AXIS_LEFT_STICK_X)
            rt_on = j.get_axis(AXIS_RIGHT_TRIGGER) > TRIGGER_ENGAGE_THRESHOLD
            lt_on = j.get_axis(AXIS_LEFT_TRIGGER) > TRIGGER_ENGAGE_THRESHOLD
            rb, lb = j.get_button(BUTTON_RB), j.get_button(BUTTON_LB)
            self.held6 = j.get_button(BUTTON_BACK)
            self.held7 = j.get_button(BUTTON_START)
        except pygame.error:
            self._drop_joy()
            return

        p = self.prev_btn
        if btn["x"] and not p["x"]:
            self.steer_speed = min(255, self.steer_speed + SPEED_STEP)
        if btn["b"] and not p["b"]:
            self.steer_speed = max(0, self.steer_speed - SPEED_STEP)
        if btn["y"] and not p["y"]:
            self.actuator_speed = min(255, self.actuator_speed + SPEED_STEP)
        if btn["a"] and not p["a"]:
            self.actuator_speed = max(0, self.actuator_speed - SPEED_STEP)
        if btn["l3"] and not p["l3"]:
            self.angle = 0.0
        self.prev_btn = btn

        c = Cmd()
        c.st_dir, c.st_level = steer_to_level(stick, self.steer_speed)
        lvl = actuator_level(self.actuator_speed)
        if rt_on:
            c.a1_dir, c.a1_level = 1, lvl
        elif rb:
            c.a1_dir, c.a1_level = 0, lvl
        if lt_on:
            c.a2_dir, c.a2_level = 1, lvl
        elif lb:
            c.a2_dir, c.a2_level = 0, lvl
        self.cmd = c

    # ---- transmitter ------------------------------------------------------
    def _poll_transmitter(self, now):
        if self.args.dry_run:
            if self.tx_state != "ready":
                self.tx_state, self.tx_name, self.tx_ready_at = "ready", "dry run (no serial port)", 0.0
            return
        if serial is None:
            return
        if self.tx_state in ("ready", "resetting"):
            self._watch_port(now)
            return
        if self.tx_state == "none":
            self.tx_state = "searching"
        if now < self.next_port_scan:
            return
        self.next_port_scan = now + 1.5
        candidates = find_ports(self.args.port, self.args.exclude_port, self.not_tx)
        if not candidates:
            self.tx_msg = (f"{self.args.port} not found" if self.args.port else
                           "No Arduino-type USB serial port found -- plug the transmitter in")
            return
        for dev, desc in candidates:
            try:
                ser = serial.Serial(dev, BAUD_RATE, timeout=0, write_timeout=0.3)
            except (serial.SerialException, OSError) as ex:
                text = str(ex)
                if "denied" in text.lower() or "busy" in text.lower() or "PermissionError" in text:
                    self.tx_msg = f"{dev} is busy -- close the Arduino Serial Monitor / other program"
                else:
                    self.tx_msg = f"Could not open {dev}: {text[:60]}"
                continue
            self.ser = ser
            self.tx_name = f"{dev}  {desc}"
            self.tx_state = "resetting"
            self.tx_ready_at = now + ARDUINO_RESET_S
            self.tx_msg = ""
            self.sniff = b""
            self.desired = None
            self.last_send = 0.0
            return

    def _watch_port(self, now):
        """Listen to the open port: the base station talks, the transmitter stays quiet."""
        if self.ser is None:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.sniff = (self.sniff + self.ser.read(min(n, 512)))[-1024:]
        except (serial.SerialException, OSError) as ex:
            self._tx_lost(str(ex))
            return
        if any(sign in self.sniff for sign in BASE_STATION_SIGNS):
            dev = self.tx_name.split()[0]
            self.not_tx.add(dev)
            self._tx_lost(f"{dev} is the base station, not the transmitter")
            self.tx_msg = f"{dev} is the base station -- skipped (it is read over Wi-Fi)"
            return
        if self.tx_state == "resetting" and now >= self.tx_ready_at:
            self.tx_state = "ready"

    def _tx_lost(self, why):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.tx_state = "searching"
        self.tx_msg = f"Transmitter lost ({why[:50]}) -- plug it back in"
        self.next_port_scan = time.time() + 1.0
        self.desired = None

    # ---- packet scheduling (same rules as xbox_sender.py) -------------------
    def _send(self, now):
        if not self.tx_ok:
            return
        c = self.cmd
        if self.held6:
            self.left6 = BUTTON_COPIES
        if self.held7:
            self.left7 = BUTTON_COPIES
        back = 1 if self.left6 > 0 else 0
        start = 1 if self.left7 > 0 else 0
        packet = make_packet(c.st_dir, c.st_level, c.a1_dir, c.a1_level,
                             c.a2_dir, c.a2_level, back, start)
        if packet != self.desired:
            self.desired = packet
            self.repeats_left = REPEATS

        force = (self.left6 > 0 and not self.held6) or (self.left7 > 0 and not self.held7)
        if now - self.last_send >= PACKET_INTERVAL and (
            self.repeats_left > 0 or force or now - self.last_send >= HEARTBEAT_S
        ):
            try:
                if self.ser is not None:
                    self.ser.write(self.desired)
            except (serial.SerialException, OSError) as ex:
                self._tx_lost(str(ex))
                return
            self.last_send = now
            self.last_packet = self.desired
            self.sent += 1
            self.send_times.append(now)
            if self.repeats_left > 0:
                self.repeats_left -= 1
            if self.left6 > 0 and not self.held6:
                self.left6 -= 1
            if self.left7 > 0 and not self.held7:
                self.left7 -= 1
        while self.send_times and now - self.send_times[0] > 10:
            self.send_times.popleft()

    # ---- estimate -----------------------------------------------------------
    def _integrate(self, dt):
        c = self.cmd
        if c.st_level:
            sign = 1 if c.st_dir else -1
            self.angle += sign * c.st_level * STEER_DEG_PER_S_PER_LEVEL * dt
            self.angle = max(-STEER_MAX_DEG, min(STEER_MAX_DEG, self.angle))

    # ---------------------------------------------------------------- snapshot
    def snapshot(self):
        with self.lock:
            now = time.time()
            c = self.cmd
            tx_ok = self.tx_ok
            return {
                "controller": {"ok": self.joy is not None, "name": self.joy_name, "note": self.joy_note},
                "transmitter": {"state": "ready" if tx_ok else self.tx_state, "name": self.tx_name,
                                "note": self.tx_msg, "dry_run": bool(self.args.dry_run)},
                "cmd": {"st_dir": c.st_dir, "st_level": c.st_level, "a1_dir": c.a1_dir,
                        "a1_level": c.a1_level, "a2_dir": c.a2_dir, "a2_level": c.a2_level,
                        "steps_per_s": steps_per_s(c.st_level),
                        "a1_pwm": level_to_pwm(c.a1_level, FUEL_SPEED_PERCENT) if c.a1_level else 0,
                        "a2_pwm": level_to_pwm(c.a2_level, BRAKE_SPEED_PERCENT) if c.a2_level else 0},
                "settings": {"steer_cap": steer_cap(self.steer_speed),
                             "pedal_level": actuator_level(self.actuator_speed)},
                "est": {"angle": self.angle, "max": STEER_MAX_DEG,
                        "deg_per_s": c.st_level * STEER_DEG_PER_S_PER_LEVEL * (1 if c.st_dir else -1) if c.st_level else 0.0},
                "link": {"level": LORA_LEVEL, "airtime_ms": AIRTIME_S * 1000,
                         "interval_ms": PACKET_INTERVAL * 1000, "heartbeat_s": HEARTBEAT_S,
                         "last_send_s": (now - self.last_send) if self.last_send else None,
                         "sent": self.sent, "rate": len(self.send_times) / 10.0,
                         "tx_active": bool(self.last_send and now - self.last_send < 0.3)},
            }


# =========================================================================
# Camera (optional): USB camera -> MJPEG stream for the camera panel
# =========================================================================
class Camera:
    MAX_INDEX = 4

    def __init__(self, index=0, enabled=True):
        self.enabled = enabled and cv2 is not None
        self.index = index
        self.gen = 0                      # changes when the camera is switched
        self.frame = None                 # latest JPEG bytes
        self.error = "" if cv2 is not None else "opencv is not installed (pip install opencv-python)"
        self.stop_event = threading.Event()
        self.cond = threading.Condition()

    def start(self):
        if self.enabled:
            threading.Thread(target=self._run, name="camera", daemon=True).start()
        return self

    def stop(self):
        self.stop_event.set()

    def next(self):
        with self.cond:
            self.index = (self.index + 1) % self.MAX_INDEX
            self.gen += 1
            self.frame = None
            self.error = ""

    def _open(self, index):
        flags = [getattr(cv2, "CAP_DSHOW", 0), 0] if os.name == "nt" else [0]
        for flag in flags:
            cap = cv2.VideoCapture(index, flag) if flag else cv2.VideoCapture(index)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                return cap
            cap.release()
        return None

    def _run(self):
        cap, cur = None, None
        while not self.stop_event.is_set():
            if cap is None or cur != (self.index, self.gen):
                if cap is not None:
                    cap.release()
                    cap = None
                cur = (self.index, self.gen)
                cap = self._open(cur[0])
                if cap is None:
                    self.error = f"camera {cur[0]} not found"
                    self.stop_event.wait(1.5)
                    cur = None
                    continue
                self.error = ""
            ok, img = cap.read()
            if not ok:
                self.error = f"camera {cur[0]} stopped sending"
                cap.release()
                cap, cur = None, None
                self.stop_event.wait(1.0)
                continue
            ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            if ok:
                with self.cond:
                    self.frame = buf.tobytes()
                    self.cond.notify_all()
        if cap is not None:
            cap.release()

    def status(self):
        return {"enabled": self.enabled, "ok": self.frame is not None, "index": self.index,
                "gen": self.gen, "note": self.error}

    def wait_frame(self, timeout=2.0):
        with self.cond:
            self.cond.wait(timeout)
            return self.frame


# =========================================================================
# The web server: the screen and its data
# =========================================================================
def resource_dir():
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, "web")


class App:
    def __init__(self, args):
        self.args = args
        self.rig = Rig(args)
        self.car = None if args.no_car_data else BaseStation(args.base_url, fake=args.fake_car)
        self.camera = Camera(args.camera, enabled=not args.no_camera)
        self.quit = threading.Event()

    def start(self):
        self.rig.start()
        if self.car is not None:
            self.car.start()
        self.camera.start()

    def stop(self):
        self.camera.stop()
        if self.car is not None:
            self.car.stop()
        self.rig.shutdown()

    def state(self):
        s = self.rig.snapshot()
        s["mode"] = "live"
        s["car"] = self.car.snapshot() if self.car is not None else {
            "link": "off", "error": "", "endpoint": None, "values": {}, "age_s": None,
            "since_change": None, "since_poll": None, "updated": 0.0}
        s["camera"] = self.camera.status()
        return s


def make_handler(app, web_dir):
    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *a, **kw):
            super().__init__(*a, directory=web_dir, **kw)

        def log_message(self, *a):
            pass

        def end_headers(self):
            self.send_header("Cache-Control", "no-store")
            super().end_headers()

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/state":
                return self._json(app.state())
            if path == "/camera.mjpg":
                return self._stream_camera()
            return super().do_GET()

        def do_POST(self):
            if self.headers.get("X-Rasan") != "1":       # a plain web page elsewhere cannot send this
                return self._json({"error": "forbidden"}, 403)
            path = self.path.split("?")[0]
            if path == "/api/recenter":
                app.rig.recenter()
            elif path == "/api/camera_next":
                app.camera.next()
            elif path == "/api/quit":
                self._json({"ok": True})
                app.quit.set()
                return
            else:
                return self._json({"error": "unknown"}, 404)
            self._json({"ok": True})

        def _stream_camera(self):
            if not app.camera.enabled:
                self.send_response(404)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            gen, last = app.camera.gen, None
            try:
                while not app.quit.is_set() and app.camera.gen == gen:
                    frame = app.camera.wait_frame()
                    if frame is None or frame is last:
                        continue
                    last = frame
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                    time.sleep(1 / 20)
            except (BrokenPipeError, ConnectionError, OSError):
                pass

    return Handler


def open_window(url):
    """An app-style window if Edge or Chrome is there, otherwise the default browser."""
    names = ["msedge", "chrome", "google-chrome", "chromium"]
    paths = []
    for env in ("PROGRAMFILES(X86)", "PROGRAMFILES", "LOCALAPPDATA"):
        root = os.environ.get(env)
        if root:
            paths += [os.path.join(root, "Microsoft", "Edge", "Application", "msedge.exe"),
                      os.path.join(root, "Google", "Chrome", "Application", "chrome.exe")]
    for n in names:
        found = shutil.which(n)
        if found:
            paths.append(found)
    for p in paths:
        if os.path.exists(p):
            try:
                subprocess.Popen([p, f"--app={url}", "--window-size=1480,940"])
                return True
            except OSError:
                pass
    return webbrowser.open(url)


def main():
    ap = argparse.ArgumentParser(description="RASAN remote console")
    ap.add_argument("--port", help="serial port of the transmitter (default: auto-detect)")
    ap.add_argument("--exclude-port", action="append", default=[], metavar="COMx",
                    help="never open this serial port (repeat for more), e.g. the base station's")
    ap.add_argument("--dry-run", action="store_true", help="do not open a serial port")
    ap.add_argument("--base-url", default="http://192.168.4.1", help="address of the base station dashboard")
    ap.add_argument("--no-car-data", action="store_true", help="do not read car data from the base station")
    ap.add_argument("--fake-car", action="store_true", help="made-up car data (no base station needed)")
    ap.add_argument("--camera", type=int, default=0, help="camera to start on (V switches)")
    ap.add_argument("--no-camera", action="store_true", help="do not use a camera")
    ap.add_argument("--web-port", type=int, default=8765, help="local port of the screen")
    ap.add_argument("--no-browser", action="store_true", help="do not open a window, just print the address")
    args = ap.parse_args()

    web_dir = resource_dir()
    if not os.path.exists(os.path.join(web_dir, "index.html")):
        sys.exit(f"The screen files are missing: {web_dir}\\index.html not found.")

    app = App(args)
    atexit.register(app.stop)
    app.start()

    server = None
    for port in range(args.web_port, args.web_port + 20):
        try:
            server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(app, web_dir))
            break
        except OSError:
            continue
    if server is None:
        sys.exit("Could not open a local port for the screen.")
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name="web", daemon=True).start()

    url = f"http://127.0.0.1:{server.server_port}/"
    print(f"RASAN console is running at {url}")
    print("Close this window or press Ctrl+C (or use Quit in the console) to stop;"
          " a stop command is sent to the car first.")
    if not args.no_browser:
        open_window(url)
    try:
        while not app.quit.is_set():
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        app.stop()


if __name__ == "__main__":
    main()
