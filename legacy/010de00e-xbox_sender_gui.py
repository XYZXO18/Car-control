#!/usr/bin/env python3
"""
xbox_sender_gui.py -- on-screen console for the steering + pedal rig.

On start it looks for the Xbox controller, then for the Arduino transmitter
(USB serial), and only then starts driving the link.  It sends exactly the
same 3-byte packets as xbox_sender.py (so receiver.ino / transmitter.ino stay
unchanged) and shows:

  * a steering wheel that turns left / right with the left stick
  * Actuator 1 = FUEL pedal (RT pushes, RB releases)
  * Actuator 2 = BRAKE pedal (LT pushes, LB releases)
  * link / packet / speed information

IMPORTANT: the rig has no position sensors and the receiver sends nothing back,
so the wheel angle and pedal positions are ESTIMATED by integrating the
commands that are sent.  Calibrate the three constants in the "Estimator"
block below once, and press C / R (or L3 / R3) to re-zero them.

Usage:
    python xbox_sender_gui.py                 # auto-detect everything
    python xbox_sender_gui.py --port COM7     # force a serial port
    python xbox_sender_gui.py --dry-run       # no serial port, UI only

Needs:  pip install pygame pyserial
"""
import argparse
import math
import time
from collections import deque
from dataclasses import dataclass

import pygame
import serial
from serial.tools import list_ports

# =========================================================================
# Link settings (same as xbox_sender.py)
# =========================================================================
SERIAL_PORT = "COM5"      # preferred port; tried first if it exists
BAUD_RATE = 115200
ARDUINO_RESET_S = 2.0     # the Arduino reboots when the port is opened

# Must match AT+LEVEL on BOTH DX-LR22 modules.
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
BUTTON_R3 = 9  # stick click: reset the pedal estimates

DEADZONE = 0.15
SPEED_STEP = 25
TRIGGER_ENGAGE_THRESHOLD = -0.5
LEVEL_MAX = 7  # 3 bits per speed: 0 = stop, 1-7 = speed

# =========================================================================
# Estimator -- CALIBRATE THESE (the rig has no position feedback)
# =========================================================================
STEER_DEG_PER_S_PER_LEVEL = 25.0  # wheel degrees per second at level 1; time a
                                  # full turn at a known level and adjust
STEER_MAX_DEG = 540.0             # wheel travel each side of centre
PEDAL_FULL_STROKE_S = (5.0, 4.0)  # seconds for a full push at level 7:
                                  # (actuator 1 / fuel, actuator 2 / brake)

# =========================================================================
# Look
# =========================================================================
W, H = 1180, 720
BG = (9, 9, 9)
PANEL = (20, 20, 20)
LINE = (46, 46, 44)
TEXT = (236, 236, 230)
DIM = (128, 128, 122)
GREEN = (84, 222, 124)
RED = (255, 74, 62)
AMBER = (255, 178, 36)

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


def steer_to_level(axis, steer_speed):
    if abs(axis) < DEADZONE:
        return 0, 0
    deflect = min(1.0, (abs(axis) - DEADZONE) / (1.0 - DEADZONE))
    cap = steer_cap(steer_speed)  # X/B setting = top speed
    level = max(1, round(deflect * cap))
    return (1 if axis > 0 else 0), level


def steer_cap(steer_speed):
    return 1 + round(steer_speed / 255 * (LEVEL_MAX - 1))


def actuator_level(speed):
    if speed <= 0:
        return 0
    return max(1, round(speed / 255 * LEVEL_MAX))


@dataclass
class Cmd:
    st_dir: int = 0
    st_level: int = 0
    a1_dir: int = 0
    a1_level: int = 0
    a2_dir: int = 0
    a2_level: int = 0


# =========================================================================
# Serial port discovery
# =========================================================================
def find_ports(forced=None):
    """Return [(device, description)] of ports worth trying, best first.

    Unknown ports (e.g. Windows' Bluetooth COM ports) are skipped on purpose --
    opening those can hang -- unless the user named one with --port.
    """
    found = []
    for p in list_ports.comports():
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
# Drawing helpers
# =========================================================================
def mix(c1, c2, t):
    t = max(0.0, min(1.0, t))
    return tuple(int(a + (b - a) * t) for a, b in zip(c1, c2))


def put(dst, font, text, pos, color=TEXT, anchor="topleft"):
    img = font.render(text, True, color)
    r = img.get_rect(**{anchor: pos})
    dst.blit(img, r)
    return r


def panel(dst, rect, fonts, title=None):
    pygame.draw.rect(dst, PANEL, rect, border_radius=14)
    pygame.draw.rect(dst, LINE, rect, 1, border_radius=14)
    if title:
        put(dst, fonts["tiny"], title, (rect.x + 20, rect.y + 16), DIM)


def arrow(dst, cx, cy, direction, color, size=12):
    """Solid arrowhead. direction: -1 left, +1 right, 0 none."""
    if direction == 0:
        return
    s = size
    pts = [(cx + direction * s, cy), (cx - direction * s * 0.6, cy - s * 0.8),
           (cx - direction * s * 0.6, cy + s * 0.8)]
    pygame.draw.polygon(dst, color, pts)


def spinner(dst, cx, cy, t, color, r=9):
    for i in range(8):
        a = t * 6.0 - i * math.pi / 4
        k = 1 - i / 8
        col = mix(PANEL, color, k)
        pygame.draw.circle(dst, col, (int(cx + math.cos(a) * r), int(cy + math.sin(a) * r)), 2)


def level_pips(dst, x, y, level, color):
    for i in range(LEVEL_MAX):
        r = pygame.Rect(x + i * 14, y, 10, 10)
        pygame.draw.rect(dst, color if i < level else (40, 40, 38), r, border_radius=2)


def build_wheel(radius, ss=2):
    """Pre-render the steering wheel (supersampled, rotated later)."""
    size = int((2 * radius + 24) * ss)
    surf = pygame.Surface((size, size), pygame.SRCALPHA)
    c = size // 2
    r = radius * ss
    rim_w = int(r * 0.15)
    # rim
    pygame.draw.circle(surf, (30, 30, 29), (c, c), r, rim_w)
    pygame.draw.circle(surf, (78, 78, 73), (c, c), r, 3 * ss)
    pygame.draw.circle(surf, (58, 58, 54), (c, c), r - rim_w + 2 * ss, 2 * ss)
    # grip texture
    for deg in range(0, 360, 6):
        a = math.radians(deg)
        p1 = (c + math.cos(a) * (r - rim_w + 6 * ss), c + math.sin(a) * (r - rim_w + 6 * ss))
        p2 = (c + math.cos(a) * (r - 6 * ss), c + math.sin(a) * (r - 6 * ss))
        pygame.draw.line(surf, (19, 19, 18), p1, p2, max(1, ss))
    # spokes: left, right, bottom
    for deg in (180, 0, 90):
        a = math.radians(deg)
        end = (c + math.cos(a) * (r - rim_w + 4 * ss), c + math.sin(a) * (r - rim_w + 4 * ss))
        pygame.draw.line(surf, (36, 36, 34), (c, c), end, int(r * 0.13))
        pygame.draw.line(surf, (62, 62, 58), (c, c), end, int(r * 0.13), )
        pygame.draw.line(surf, (36, 36, 34), (c, c), end, int(r * 0.10))
    # hub
    pygame.draw.circle(surf, (24, 24, 23), (c, c), int(r * 0.26))
    pygame.draw.circle(surf, (78, 78, 73), (c, c), int(r * 0.26), 3 * ss)
    pygame.draw.circle(surf, (40, 40, 38), (c, c), int(r * 0.12))
    # 12 o'clock marker
    mk = pygame.Rect(0, 0, int(r * 0.07), int(rim_w * 1.05))
    mk.midtop = (c, c - r)
    pygame.draw.rect(surf, AMBER, mk, border_radius=2 * ss)
    return surf


# =========================================================================
# The app
# =========================================================================
class App:
    def __init__(self, args):
        self.args = args
        self.fonts = self._load_fonts()
        self.wheel_img = build_wheel(185)
        self.wheel_cx, self.wheel_cy = 385, 345

        self.t = 0.0
        # controller
        self.joy = None
        self.joy_name = ""
        self.joy_note = ""
        self.next_joy_scan = 0.0
        # transmitter
        self.ser = None
        self.tx_state = "waiting"  # waiting | searching | ready
        self.tx_name = ""
        self.tx_msg = ""
        self.tx_ready_at = 0.0
        self.next_port_scan = 0.0
        # settings changed with X/B/Y/A
        self.steer_speed = 0
        self.actuator_speed = 100
        self.prev_btn = {"x": False, "b": False, "y": False, "a": False,
                         "l3": False, "r3": False}
        # commanded state + estimates
        self.cmd = Cmd()
        self.held6 = self.held7 = 0
        self.angle = 0.0
        self.pedal = [0.0, 0.0]
        # link state
        self.desired = None
        self.repeats_left = 0
        self.last_send = 0.0
        self.left6 = self.left7 = 0
        self.sent = 0
        self.send_times = deque()
        self.last_packet = None
        self.flash = 0.0

    # ---------------------------------------------------------------- fonts
    @staticmethod
    def _load_fonts():
        sans = "bahnschrift,segoeui,arial,dejavusans"
        mono = "consolas,dejavusansmono,couriernew,monospace"
        return {
            "tiny": pygame.font.SysFont(sans, 13, bold=True),
            "small": pygame.font.SysFont(sans, 16),
            "mid": pygame.font.SysFont(sans, 20, bold=True),
            "title": pygame.font.SysFont(sans, 24, bold=True),
            "big": pygame.font.SysFont(mono, 68, bold=True),
            "pedal": pygame.font.SysFont(sans, 30, bold=True),
            "mono": pygame.font.SysFont(mono, 16),
        }

    # ---------------------------------------------------------------- status
    @property
    def tx_ok(self):
        return self.tx_state == "ready" and time.time() >= self.tx_ready_at

    @property
    def all_ok(self):
        return self.joy is not None and self.tx_ok

    # ---------------------------------------------------------------- events
    def handle_event(self, e):
        if e.type == pygame.KEYDOWN:
            if e.key == pygame.K_c:
                self.angle = 0.0
            elif e.key == pygame.K_r:
                self.pedal = [0.0, 0.0]
        elif e.type == getattr(pygame, "JOYDEVICEREMOVED", -1) and self.joy is not None:
            try:
                if e.instance_id == self.joy.get_instance_id():
                    self._drop_joy()
            except pygame.error:
                self._drop_joy()

    # ---------------------------------------------------------------- update
    def update(self, dt):
        now = time.time()
        self.t += dt
        self.flash = max(0.0, self.flash - dt * 3)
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
                "l3": j.get_button(BUTTON_L3), "r3": j.get_button(BUTTON_R3),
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
        if btn["r3"] and not p["r3"]:
            self.pedal = [0.0, 0.0]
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
            if self.joy is not None and self.tx_state != "ready":
                self.tx_state, self.tx_name, self.tx_ready_at = "ready", "DRY RUN (no serial port)", 0.0
            return
        if self.tx_state == "ready":
            return
        if self.tx_state == "waiting":
            if self.joy is None:
                return  # controller first, then the transmitter
            self.tx_state = "searching"
        if now < self.next_port_scan:
            return
        self.next_port_scan = now + 1.0
        candidates = find_ports(self.args.port)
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
            self.tx_state = "ready"
            self.tx_ready_at = now + ARDUINO_RESET_S
            self.tx_msg = ""
            self.desired = None
            self.last_send = 0.0
            return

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
            self.flash = 1.0
            self.send_times.append(now)
            if self.repeats_left > 0:
                self.repeats_left -= 1
            if self.left6 > 0 and not self.held6:
                self.left6 -= 1
            if self.left7 > 0 and not self.held7:
                self.left7 -= 1
        while self.send_times and now - self.send_times[0] > 10:
            self.send_times.popleft()

    # ---- estimates ----------------------------------------------------------
    def _integrate(self, dt):
        c = self.cmd
        if c.st_level:
            sign = 1 if c.st_dir else -1
            self.angle += sign * c.st_level * STEER_DEG_PER_S_PER_LEVEL * dt
            self.angle = max(-STEER_MAX_DEG, min(STEER_MAX_DEG, self.angle))
        for i, (d, lvl) in enumerate(((c.a1_dir, c.a1_level), (c.a2_dir, c.a2_level))):
            if lvl:
                sign = 1 if d else -1
                self.pedal[i] += sign * (lvl / LEVEL_MAX) / PEDAL_FULL_STROKE_S[i] * dt
                self.pedal[i] = max(0.0, min(1.0, self.pedal[i]))

    # ---- shutdown -----------------------------------------------------------
    def shutdown(self):
        """Tell the car to stop before the program ends."""
        if self.tx_state == "ready" and self.ser is not None:
            stop = make_packet(0, 0, 0, 0, 0, 0, 0, 0)
            try:
                for _ in range(3):
                    self.ser.write(stop)
                    time.sleep(PACKET_INTERVAL)
            except (serial.SerialException, OSError):
                pass
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass

    # =====================================================================
    # Drawing
    # =====================================================================
    def draw(self, dst):
        dst.fill(BG)
        self._draw_header(dst)
        self._draw_wheel_panel(dst)
        self._draw_pedals_panel(dst)
        self._draw_link_panel(dst)
        self._draw_hints(dst)
        if not self.all_ok:
            self._draw_overlay(dst)

    # ---- header -------------------------------------------------------------
    def _chip(self, dst, x, label, value, color):
        f = self.fonts
        pygame.draw.circle(dst, color, (x + 8, 32), 6)
        put(dst, f["tiny"], label, (x + 24, 16), DIM)
        r = put(dst, f["small"], value, (x + 24, 33), TEXT)
        return r.right

    def _draw_header(self, dst):
        f = self.fonts
        put(dst, f["title"], "STEERING RIG", (30, 20), TEXT)
        put(dst, f["small"], "REMOTE CONSOLE", (190, 25), DIM)
        pygame.draw.line(dst, LINE, (30, 66), (W - 30, 66))

        joy_c = GREEN if self.joy else (AMBER if int(self.t * 2) % 2 else RED)
        joy_t = self.joy_name[:26] if self.joy else "searching..."
        tx_c = RED
        tx_t = "waiting for controller"
        if self.tx_state == "ready":
            tx_c = GREEN if self.tx_ok else AMBER
            tx_t = self.tx_name[:30] if self.tx_ok else "Arduino resetting..."
        elif self.tx_state == "searching":
            tx_c = AMBER if int(self.t * 2) % 2 else RED
            tx_t = "searching..."
        x = 560
        x = self._chip(dst, x, "CONTROLLER", joy_t, joy_c) + 40
        self._chip(dst, x, "TRANSMITTER", tx_t, tx_c)

    # ---- steering panel -----------------------------------------------------
    def _draw_wheel_panel(self, dst):
        f = self.fonts
        rect = pygame.Rect(30, 80, 690, 550)
        panel(dst, rect, f, "STEERING  -  LEFT STICK")

        a = self.angle
        sign = "+" if a > 0.5 else ("-" if a < -0.5 else " ")
        put(dst, f["big"], f"{sign}{abs(a):.0f}°", (50, 36 + 80), TEXT)
        put(dst, f["tiny"], "ESTIMATED FROM COMMANDS - NO POSITION SENSOR", (52, 190 + 0), DIM)

        # live command (top right of the panel)
        c = self.cmd
        if c.st_level:
            d = 1 if c.st_dir else -1
            word, col = ("TURNING RIGHT" if d > 0 else "TURNING LEFT"), AMBER
        else:
            d, word, col = 0, "HOLD", DIM
        right = rect.right - 24
        put(dst, f["mid"], word, (right, 112), col, "topright")
        level_pips(dst, right - (LEVEL_MAX * 14 - 4), 142, c.st_level, AMBER)
        put(dst, f["tiny"], f"SPEED CAP L{steer_cap(self.steer_speed)}  (X / B)",
            (right, 160), DIM, "topright")
        if d:
            arrow(dst, right - 175 if d > 0 else right - 195, 124, d, AMBER, 9)

        # wheel
        rot = pygame.transform.rotozoom(self.wheel_img, -a, 0.5)
        dst.blit(rot, rot.get_rect(center=(self.wheel_cx, self.wheel_cy)))
        # fixed top reference tick
        pygame.draw.polygon(dst, DIM, [(self.wheel_cx, self.wheel_cy - 200),
                                       (self.wheel_cx - 7, self.wheel_cy - 213),
                                       (self.wheel_cx + 7, self.wheel_cy - 213)])

        # travel gauge
        gx0, gx1, gy = rect.x + 40, rect.right - 40, rect.bottom - 44
        mid = (gx0 + gx1) // 2
        bar = pygame.Rect(gx0, gy, gx1 - gx0, 10)
        pygame.draw.rect(dst, (34, 34, 32), bar, border_radius=5)
        pos = mid + (a / STEER_MAX_DEG) * (gx1 - gx0) / 2
        fill = pygame.Rect(min(mid, pos), gy, abs(pos - mid), 10)
        if fill.width:
            pygame.draw.rect(dst, AMBER, fill, border_radius=5)
        pygame.draw.line(dst, TEXT, (mid, gy - 6), (mid, gy + 16), 2)
        pygame.draw.circle(dst, TEXT, (int(pos), gy + 5), 8)
        put(dst, f["tiny"], f"LEFT  {STEER_MAX_DEG:.0f}°", (gx0, gy + 20), DIM)
        put(dst, f["tiny"], f"{STEER_MAX_DEG:.0f}°  RIGHT", (gx1, gy + 20), DIM, "topright")
        put(dst, f["tiny"], "C / L3  RE-CENTRE", (mid, gy + 20), DIM, "midtop")

    # ---- pedals -------------------------------------------------------------
    def _draw_pedals_panel(self, dst):
        f = self.fonts
        rect = pygame.Rect(740, 80, 410, 360)
        panel(dst, rect, f, "PEDALS  -  ACTUATORS")
        specs = (
            ("ACTUATOR 1", "FUEL", GREEN, 40, self.cmd.a1_dir, self.cmd.a1_level, "RT push  /  RB release"),
            ("ACTUATOR 2", "BRAKE", RED, 58, self.cmd.a2_dir, self.cmd.a2_level, "LT push  /  LB release"),
        )
        for i, (tag, name, col, pad_len, d, lvl, keys) in enumerate(specs):
            x0 = rect.x + i * 205
            if i:
                pygame.draw.line(dst, LINE, (x0, rect.y + 56), (x0, rect.bottom - 24))
            self._draw_pedal(dst, x0, rect.y, tag, name, col, pad_len, self.pedal[i], d, lvl, keys)

    def _draw_pedal(self, dst, x0, y0, tag, name, col, pad_len, pos, d, lvl, keys):
        f = self.fonts
        put(dst, f["tiny"], tag, (x0 + 20, y0 + 44), DIM)
        put(dst, f["pedal"], name, (x0 + 20, y0 + 60), col)

        # side view: bulkhead on the right, pedal hinged at the top
        pivot = (x0 + 70, y0 + 118)
        wall_x = x0 + 128
        for yy in range(y0 + 108, y0 + 272, 9):
            pygame.draw.line(dst, (52, 52, 49), (wall_x + 10, yy + 8), (wall_x, yy), 2)
        pygame.draw.line(dst, (96, 96, 90), (wall_x, y0 + 108), (wall_x, y0 + 272), 3)
        pygame.draw.line(dst, (40, 40, 38), (x0 + 20, y0 + 272), (wall_x + 10, y0 + 272), 2)

        theta = math.radians(-16 + 32 * pos)
        u = (math.sin(theta), math.cos(theta))     # along the arm
        v = (math.cos(theta), -math.sin(theta))    # across it
        length = 150
        end = (pivot[0] + u[0] * length, pivot[1] + u[1] * length)
        top = (end[0] - u[0] * pad_len / 2, end[1] - u[1] * pad_len / 2)
        active = lvl > 0
        body = mix((70, 70, 66), col, pos * 0.8 + (0.25 if active else 0))
        pygame.draw.line(dst, (92, 92, 86), pivot, top, 6)
        corners = []
        for su, sv in ((-1, -1), (-1, 1), (1, 1), (1, -1)):
            corners.append((end[0] + u[0] * su * pad_len / 2 + v[0] * sv * 7,
                            end[1] + u[1] * su * pad_len / 2 + v[1] * sv * 7))
        pygame.draw.polygon(dst, body, corners)
        pygame.draw.polygon(dst, col if active else (110, 110, 104), corners, 2)
        pygame.draw.circle(dst, TEXT, pivot, 6)
        pygame.draw.circle(dst, BG, pivot, 3)

        # push / release arrow beside the pad
        if active:
            arrow(dst, int(end[0] - 26), int(end[1]), 1 if d else -1, col, 9)

        # position gauge
        gx, gtop, gh = x0 + 172, y0 + 108, 164
        track = pygame.Rect(gx, gtop, 14, gh)
        pygame.draw.rect(dst, (34, 34, 32), track, border_radius=7)
        fh = int(gh * pos)
        if fh:
            pygame.draw.rect(dst, col, pygame.Rect(gx, gtop + gh - fh, 14, fh), border_radius=7)

        put(dst, f["mid"], f"{pos * 100:3.0f}%", (gx + 7, gtop + gh + 8), TEXT, "midtop")

        # state line
        if active:
            word, wcol = ("PUSHING", col) if d else ("RELEASING", AMBER)
        else:
            word, wcol = ("HOLD" if pos > 0.005 else "RELEASED"), DIM
        put(dst, f["mid"], word, (x0 + 20, y0 + 286), wcol)
        level_pips(dst, x0 + 20, y0 + 316, lvl, wcol if active else col)
        put(dst, f["tiny"], keys, (x0 + 20, y0 + 334), DIM)

    # ---- link ---------------------------------------------------------------
    def _draw_link_panel(self, dst):
        f = self.fonts
        rect = pygame.Rect(740, 450, 410, 180)
        panel(dst, rect, f, "LINK")
        # TX activity LED
        led = mix((40, 40, 38), GREEN, self.flash)
        pygame.draw.circle(dst, led, (rect.right - 30, rect.y + 24), 7)
        put(dst, f["tiny"], "TX", (rect.right - 48, rect.y + 17), DIM, "topright")

        rate = len(self.send_times) / 10.0
        pkt = " ".join(f"{b:02X}" for b in self.last_packet) if self.last_packet else "-- -- --"
        bits = " ".join(f"{b:08b}" for b in self.last_packet) if self.last_packet else ""
        rows = [
            ("LEVEL", f"{LORA_LEVEL}   airtime {AIRTIME_S * 1000:.0f} ms"),
            ("INTERVAL", f"{PACKET_INTERVAL * 1000:.0f} ms   beat {HEARTBEAT_S:.2f} s"),
            ("SENT", f"{self.sent}   ({rate:.1f}/s)"),
            ("PACKET", pkt),
            ("", bits),
            ("PEDAL SPEED", f"L{actuator_level(self.actuator_speed)}  (Y / A)"),
        ]
        y = rect.y + 46
        for k, v in rows:
            put(dst, f["tiny"], k, (rect.x + 20, y + 2), DIM)
            put(dst, f["mono"], v, (rect.x + 130, y), TEXT)
            y += 21

        # Back / Start chips
        for j, (label, on) in enumerate((("BACK", self.left6 > 0), ("START", self.left7 > 0))):
            r = pygame.Rect(rect.right - 150 + j * 70, rect.bottom - 34, 62, 22)
            pygame.draw.rect(dst, AMBER if on else (34, 34, 32), r, border_radius=6)
            put(dst, f["tiny"], label, r.center, BG if on else DIM, "center")

    # ---- hints --------------------------------------------------------------
    def _draw_hints(self, dst):
        f = self.fonts
        pygame.draw.line(dst, LINE, (30, 646), (W - 30, 646))
        l1 = ("L-STICK steer     RT / RB  fuel push / release     LT / LB  brake push / release"
              "     X / B  steer speed + / -     Y / A  pedal speed + / -")
        l2 = ("BACK  sequence / undo     START  protection     C / L3  re-centre wheel"
              "     R / R3  zero pedals     ESC  quit (sends stop)")
        put(dst, f["tiny"], l1, (30, 656), DIM)
        put(dst, f["tiny"], l2, (30, 678), DIM)

    # ---- connection overlay -------------------------------------------------
    def _draw_overlay(self, dst):
        f = self.fonts
        veil = pygame.Surface((W, H - 67), pygame.SRCALPHA)
        veil.fill((0, 0, 0, 205))
        dst.blit(veil, (0, 67))

        card = pygame.Rect(0, 0, 640, 330)
        card.center = (W // 2, 380)
        pygame.draw.rect(dst, (16, 16, 15), card, border_radius=18)
        pygame.draw.rect(dst, (70, 70, 66), card, 1, border_radius=18)
        put(dst, f["title"], "CONNECTING", (card.x + 36, card.y + 30), TEXT)
        put(dst, f["small"], "Controller first, then the Arduino transmitter.",
            (card.x + 36, card.y + 62), DIM)

        # step 1: controller
        if self.joy:
            s1, d1 = "ok", self.joy_name
        else:
            s1 = "search"
            d1 = self.joy_note or "Turn the Xbox controller on (Bluetooth) - waiting..."
        # step 2: transmitter
        if self.tx_state == "ready":
            if self.tx_ok:
                s2, d2 = "ok", self.tx_name
            else:
                s2, d2 = "search", f"{self.tx_name} - Arduino is resetting..."
        elif self.tx_state == "searching":
            s2, d2 = "search", self.tx_msg or "Looking for the Arduino on USB..."
        else:
            s2, d2 = "wait", "Waiting for the controller"

        y = card.y + 120
        for title, state, detail in (("XBOX CONTROLLER", s1, d1), ("ARDUINO TRANSMITTER", s2, d2)):
            cx, cy = card.x + 56, y + 22
            if state == "ok":
                pygame.draw.circle(dst, GREEN, (cx, cy), 12)
                pygame.draw.lines(dst, BG, False, [(cx - 5, cy), (cx - 1, cy + 5), (cx + 6, cy - 5)], 3)
            elif state == "search":
                spinner(dst, cx, cy, self.t, AMBER, 11)
            else:
                pygame.draw.circle(dst, (70, 70, 66), (cx, cy), 12, 2)
            put(dst, f["mid"], title, (card.x + 90, y + 2), TEXT if state != "wait" else DIM)
            put(dst, f["small"], detail[:62], (card.x + 90, y + 28), GREEN if state == "ok" else DIM)
            y += 80
        put(dst, f["tiny"], "ESC to quit", (card.right - 36, card.bottom - 30), DIM, "topright")


# =========================================================================
def main():
    ap = argparse.ArgumentParser(description="Steering rig console")
    ap.add_argument("--port", help="serial port of the transmitter (default: auto-detect)")
    ap.add_argument("--dry-run", action="store_true",
                    help="do not open a serial port (UI test with a controller only)")
    args = ap.parse_args()

    pygame.init()
    pygame.display.set_caption("Steering Rig - Remote Console")
    try:
        screen = pygame.display.set_mode((W, H), pygame.RESIZABLE | pygame.SCALED)
    except pygame.error:
        screen = pygame.display.set_mode((W, H))
    clock = pygame.time.Clock()
    app = App(args)

    running = True
    try:
        while running:
            dt = clock.tick(60) / 1000.0
            for e in pygame.event.get():
                if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE):
                    running = False
                else:
                    app.handle_event(e)
            app.update(dt)
            app.draw(screen)
            pygame.display.flip()
    except KeyboardInterrupt:
        pass
    finally:
        app.shutdown()
        pygame.quit()


if __name__ == "__main__":
    main()
