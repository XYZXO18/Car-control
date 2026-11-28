#!/usr/bin/env python3
"""
battery_test.py -- endurance / battery test for the steering rig.

Keeps driving the rig non-stop until you stop it, while the capture-dongle camera
is shown and watched.

  pulse mode (default):  steering motor runs 3 s every 5 s (right, left, left, right ...);
                         fuel and brake are each pushed 2 s and pulled back 2 s every 10 s
                         (brake half a period after fuel). Change with --steer-every,
                         --steer-on, --pedal-every, --pedal-on, --steer-level, --pedal-level.
  drive mode (--mode drive):  realistic endless driving (idle -> pull away -> accelerate ->
                         cruise -> corners / lane changes -> brake -> stop -> ...)

What it records (folder  battery_test_<date>_<time>  next to this file):
  log.csv       one line per second: elapsed time, phase, pedal / steering estimates,
                levels sent, packet count, camera state
  events.txt    start, every trip, camera lost / back, notes you type, snapshots, end
  snapshots/    a picture from the camera every few minutes with the elapsed time
                burned in -- point the camera at the battery voltmeter / charge
                indicator and you get the battery curve afterwards

Camera battery: when the camera (or its transmitter) battery dies the picture
disappears or turns into a flat colour / noise. That moment is logged as
"CAMERA LOST" with the elapsed time = how long the camera battery lasted.

Keys:  SPACE pause / resume   N type a note (Enter saves, Esc cancels)
       S snapshot now         C steering is centred (reset estimate)
       H pedals are released (reset estimate)   V next camera
       ESC twice quit (stop packets are sent first)

    python battery_test.py                 auto-detect everything
    python battery_test.py --port COM5 --camera 1
    python battery_test.py --dry-run --no-camera     UI only, nothing is sent

SAFETY: this drives the pedals and steering non-stop for hours. Run it with the
car stationary (wheels off the ground or on a dyno / in a safe area), keep the
emergency stop within reach, and look at the rig now and then -- the positions
are estimates (no feedback), so slow drift is possible. Use C and H when you
see it drift.
"""
import argparse
import csv
import math
import os
import random
import sys
import time
from collections import deque
from datetime import datetime

import pygame
import serial

import xbox_sender_gui as g
from xbox_sender_gui import Cmd, make_packet, find_ports, CameraFeed

try:
    import numpy as np
except Exception:  # numpy comes with opencv; only the "picture check" needs it
    np = None

W, H = 1120, 700
LEVEL_MAX = g.LEVEL_MAX


def smooth(u):
    u = max(0.0, min(1.0, u))
    return u * u * (3 - 2 * u)


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def hms(s):
    s = int(max(0, s))
    return f"{s // 3600:02d}:{s % 3600 // 60:02d}:{s % 60:02d}"


# =========================================================================
# The drive cycle
# =========================================================================
class Planner:
    """Endless sequence of trips. Each node = (phase, seconds, throttle, brake, steer_deg):
    'move to these values over this many seconds' (smooth start and end)."""

    def __init__(self, seed, steer_limit, pace, steer_rate, pedal_rates):
        self.rng = random.Random(seed)
        self.limit = steer_limit
        self.pace = pace
        self.rates = (pedal_rates[0], pedal_rates[1], steer_rate)   # max speed of each channel
        self.nodes = deque()
        self.trip = 0
        self.cur = (0.0, 0.0, 0.0)
        self.a = self.b = self.cur
        self.t, self.dur = 0.0, 0.0
        self.phase = "start"

    # ---- building a trip ----
    def _make_trip(self):
        r, n, lim = self.rng, self.nodes, self.limit
        self.trip += 1
        th_c = r.uniform(0.18, 0.40)           # cruise throttle (fraction of pedal travel)
        hold = r.uniform(0.25, 0.40)           # brake held while stopped

        n.append(("Stopped", r.uniform(4, 9), 0.0, hold, 0.0))
        if r.random() < 0.25:                  # parking-lot style wheel work while stopped
            lock = min(lim, r.uniform(120, 320))
            side = r.choice((-1, 1))
            n.append(("Wheel lock", r.uniform(5, 8), 0.0, hold, side * lock))
            n.append(("Wheel lock", r.uniform(8, 12), 0.0, hold, -side * lock))
            n.append(("Wheel centre", r.uniform(5, 8), 0.0, hold, 0.0))
        n.append(("Pull away", r.uniform(1.2, 2.0), 0.08, 0.0, 0.0))
        n.append(("Accelerate", r.uniform(3.5, 6.5), th_c, 0.0, 0.0))

        for _ in range(r.randint(2, 5)):
            kind = r.choices(("straight", "corner", "lane"), (4, 3, 2))[0]
            if kind == "straight":
                for _ in range(r.randint(3, 6)):
                    n.append(("Cruise", r.uniform(2.5, 4.5), th_c + r.uniform(-0.03, 0.03),
                              0.0, r.uniform(-6, 6)))
            elif kind == "corner":
                ang = min(lim, r.uniform(60, 220)) * r.choice((-1, 1))
                n.append(("Lift for corner", r.uniform(1.5, 2.5), th_c * 0.6, 0.0, 0.0))
                n.append(("Turn in", r.uniform(2.0, 3.2), th_c * 0.6, 0.0, ang))
                n.append(("Corner", r.uniform(2.0, 4.0), th_c * 0.6, 0.0, ang * r.uniform(0.9, 1.0)))
                n.append(("Unwind", r.uniform(2.5, 3.5), th_c, 0.0, 0.0))
            else:
                ang = min(lim, r.uniform(20, 55)) * r.choice((-1, 1))
                n.append(("Lane change", r.uniform(1.3, 2.0), th_c, 0.0, ang))
                n.append(("Lane change", r.uniform(1.3, 2.0), th_c, 0.0, 0.0))

        n.append(("Lift off", r.uniform(1.5, 2.5), 0.0, 0.0, r.uniform(-4, 4)))
        n.append(("Braking", r.uniform(2.5, 4.0), 0.0, r.uniform(0.35, 0.75), 0.0))
        n.append(("Braking", r.uniform(1.0, 2.0), 0.0, hold, 0.0))

    def _next(self):
        if not self.nodes:
            self._make_trip()
        phase, dur, th, br, st = self.nodes.popleft()
        self.a = self.cur
        self.b = (th, br, clamp(st, -self.limit, self.limit))
        # never ask for a move the rig cannot make in time (smoothstep peaks at 1.5x the
        # average speed, and keep 15 % in reserve)
        need = max(abs(b - a) / r for a, b, r in zip(self.a, self.b, self.rates)) * 1.5 / 0.85
        self.dur = max(0.05, dur * self.pace, need)
        self.t = 0.0
        self.phase = phase

    def step(self, dt):
        """Advance dt seconds -> (throttle 0-1, brake 0-1, steer deg, phase)."""
        self.t += dt
        while self.t >= self.dur:
            self.t -= self.dur
            self.cur = self.b
            self._next()
        u = smooth(self.t / self.dur)
        self.cur = tuple(a + (b - a) * u for a, b in zip(self.a, self.b))
        th, br, st = self.cur
        if br > 0.05:
            th = 0.0                 # never both pedals at once
        return th, br, st, self.phase


class PulseDriver:
    """Simple timed test (default mode):
      * steering: the motor runs for `steer_on` s at the start of every `steer_every` s,
        direction right, left, left, right, ... so the wheel returns to centre every 4 moves
      * fuel: pushed for `pedal_on` s then pulled back for `pedal_on` s, every `pedal_every` s
      * brake: same, but half a period later, so the two pedals never move together"""
    kind = "pulse"

    def __init__(self, steer_every, steer_on, pedal_every, pedal_on, steer_level, pedal_level):
        self.se, self.so = steer_every, steer_on
        self.pe, self.po = pedal_every, pedal_on
        self.sl, self.pl = steer_level, pedal_level
        self.t = 0.0
        self.trip = 0
        self.cur = (0.0, 0.0, 0.0)
        self.phase = "Resting"

    def _pedal(self, x):
        """x = seconds since this pedal's cycle started -> (dir, level)."""
        if x < 0:
            return 0, 0
        x %= self.pe
        if x < self.po:
            return 1, self.pl          # push
        if x < 2 * self.po:
            return 0, self.pl          # pull back
        return 0, 0

    def step(self, dt):
        """Advance dt seconds -> (Cmd, phase text)."""
        self.t += dt
        t = self.t
        k, within = int(t // self.se), t % self.se
        if within < self.so:
            ds, ls = (1 if k % 4 in (0, 3) else 0), self.sl
        else:
            ds, ls = 0, 0
        d1, l1 = self._pedal(t)
        d2, l2 = self._pedal(t - self.pe / 2)
        self.trip = int(t // self.pe) + 1
        parts = []
        if ls:
            parts.append("Steering " + ("right" if ds else "left"))
        if l1:
            parts.append("Fuel " + ("push" if d1 else "back"))
        if l2:
            parts.append("Brake " + ("push" if d2 else "back"))
        self.phase = " + ".join(parts) if parts else "Resting"
        return Cmd(ds, ls, d1, l1, d2, l2), self.phase


# =========================================================================
# Turns "where I want the pedal / wheel" into packet levels
# =========================================================================
class Tracker:
    def __init__(self, pedal_levels, steer_level):
        self.pedal_max = pedal_levels
        self.steer_max = steer_level
        self.on = [False, False, False]

    def pedal(self, i, est, target):
        err = target - est
        if abs(err) < (0.015 if self.on[i] else 0.03):
            self.on[i] = False
            return 0, 0
        self.on[i] = True
        rate = abs(err) / 0.6                                   # aim to arrive in ~0.6 s
        lvl = round(rate * g.PEDAL_FULL_STROKE_S[i] * LEVEL_MAX)
        return (1 if err > 0 else 0), int(clamp(lvl, 1, self.pedal_max))

    def steer(self, est, target):
        err = target - est
        if abs(err) < (1.5 if self.on[2] else 3.0):
            self.on[2] = False
            return 0, 0
        self.on[2] = True
        lvl = round(abs(err) / 0.5 / g.STEER_DEG_PER_S_PER_LEVEL)
        return (1 if err > 0 else 0), int(clamp(lvl, 1, self.steer_max))


class Rig:
    """Dead-reckoned wheel angle / pedal positions (same model as the console)."""

    def __init__(self):
        self.angle = 0.0
        self.pedal = [0.0, 0.0]
        self.speed = 0.0   # simulated km/h, display only

    def integrate(self, c, dt):
        if c.st_level:
            self.angle += (1 if c.st_dir else -1) * c.st_level * g.STEER_DEG_PER_S_PER_LEVEL * dt
            self.angle = clamp(self.angle, -g.STEER_MAX_DEG, g.STEER_MAX_DEG)
        for i, (d, lvl) in enumerate(((c.a1_dir, c.a1_level), (c.a2_dir, c.a2_level))):
            if lvl:
                self.pedal[i] += (1 if d else -1) * (lvl / LEVEL_MAX) / g.PEDAL_FULL_STROKE_S[i] * dt
                self.pedal[i] = clamp(self.pedal[i], 0.0, 1.0)
        # toy car for the speedometer
        acc = 12.0 * self.pedal[0] - 0.12 * self.speed - 14.0 * self.pedal[1]
        self.speed = max(0.0, self.speed + acc * dt)


# =========================================================================
# Serial link to the transmitter Arduino
# =========================================================================
class Link:
    def __init__(self, port, dry):
        self.port, self.dry = port, dry
        self.ser = None
        self.state = "ready" if dry else "searching"
        self.name = "DRY RUN (nothing is sent)" if dry else ""
        self.msg = ""
        self.next_scan = 0.0
        self.ready_at = 0.0
        self.desired = None
        self.repeats = 0
        self.last_send = 0.0
        self.sent = 0
        self.times = deque()

    def ok(self, now):
        return self.state == "ready" and now >= self.ready_at

    def update(self, now):
        if self.dry or self.state == "ready" or now < self.next_scan:
            return
        self.next_scan = now + 1.0
        cands = find_ports(self.port)
        if not cands:
            self.msg = (f"{self.port} not found" if self.port else
                        "No Arduino USB serial port found -- plug the transmitter in")
            return
        for dev, desc in cands:
            try:
                ser = serial.Serial(dev, g.BAUD_RATE, timeout=0, write_timeout=0.3)
            except (serial.SerialException, OSError) as ex:
                self.msg = f"Could not open {dev}: {str(ex)[:60]}"
                continue
            self.ser, self.name, self.state = ser, f"{dev}  {desc}", "ready"
            self.ready_at = now + g.ARDUINO_RESET_S
            self.msg = ""
            self.desired = None
            self.last_send = 0.0
            return

    def _lost(self, why):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser, self.state, self.desired = None, "searching", None
        self.msg = f"Transmitter lost ({why[:50]}) -- plug it back in"
        self.next_scan = time.time() + 1.0

    def send(self, cmd, now):
        """Same send rules as the console: changes twice, otherwise a heartbeat."""
        if not self.ok(now):
            return False
        pkt = make_packet(cmd.st_dir, cmd.st_level, cmd.a1_dir, cmd.a1_level,
                          cmd.a2_dir, cmd.a2_level, 0, 0)
        if pkt != self.desired:
            self.desired, self.repeats = pkt, g.REPEATS
        if now - self.last_send >= g.PACKET_INTERVAL and (
                self.repeats > 0 or now - self.last_send >= g.HEARTBEAT_S):
            try:
                if self.ser is not None:
                    self.ser.write(self.desired)
            except (serial.SerialException, OSError) as ex:
                self._lost(str(ex))
                return False
            self.last_send = now
            self.sent += 1
            self.times.append(now)
            if self.repeats > 0:
                self.repeats -= 1
        while self.times and now - self.times[0] > 10:
            self.times.popleft()
        return True

    def rate(self):
        return len(self.times) / 10.0

    def close(self):
        if self.ser is not None:
            stop = make_packet(0, 0, 0, 0, 0, 0, 0, 0)
            try:
                for _ in range(3):
                    self.ser.write(stop)
                    time.sleep(g.PACKET_INTERVAL)
            except (serial.SerialException, OSError):
                pass
            try:
                self.ser.close()
            except Exception:
                pass


# =========================================================================
# The test application
# =========================================================================
class App:
    def __init__(self, args, outdir=None):
        self.args = args
        self.t0 = time.time()
        base = os.path.dirname(os.path.abspath(sys.argv[0]))
        self.dir = outdir or os.path.join(base, "battery_test_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
        os.makedirs(os.path.join(self.dir, "snapshots"), exist_ok=True)
        self.csv_f = open(os.path.join(self.dir, "log.csv"), "w", newline="", encoding="utf-8")
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(["elapsed_s", "wall_time", "phase", "trip", "throttle", "brake", "steer_deg",
                           "steer_level", "fuel_level", "brake_level", "packets", "link",
                           "camera_status", "picture"])
        self.ev_f = open(os.path.join(self.dir, "events.txt"), "a", encoding="utf-8")
        self.events = deque(maxlen=9)

        if args.mode == "pulse":
            self.planner = PulseDriver(args.steer_every, args.steer_on, args.pedal_every, args.pedal_on,
                                       args.steer_level, args.pedal_level)
            self.tracker = None
        else:
            self.planner = Planner(args.seed, args.steer_limit, args.pace,
                                   args.steer_level * g.STEER_DEG_PER_S_PER_LEVEL,
                                   [args.pedal_level / LEVEL_MAX / t for t in g.PEDAL_FULL_STROKE_S])
            self.tracker = Tracker(args.pedal_level, args.steer_level)
        self.rig = Rig()
        self.cmd = Cmd()
        self.phase = "Waiting"
        self.link = Link(args.port, args.dry_run)
        self.camera = CameraFeed(preferred=args.camera, enabled=not args.no_camera)
        self.camera.start()
        self.paused = False
        self.run_clock = 0.0           # seconds the drive cycle has actually run
        self.started = False

        self.fonts = {k: pygame.font.SysFont("segoeui,arial,dejavusans", s, bold=b)
                      for k, (s, b) in dict(huge=(52, True), big=(30, True), mid=(19, True),
                                            norm=(16, False), small=(13, False)).items()}
        # camera watching
        self.cam_first_live = None
        self.cam_last_live = None
        self.cam_bad_since = None
        self.cam_lost = False
        self.picture = "n/a"
        self.next_pic_check = 0.0
        self.snap_every = args.snapshot_min * 60.0
        self.next_snap = None
        self.last_snap_txt = "none yet"
        self.last_log = 0.0
        self.note_mode = False
        self.note_text = ""
        self.esc_at = -10.0
        self.running = True
        self.event("START", f"log folder {self.dir}")

    # ---- logging ----------------------------------------------------------
    def elapsed(self):
        return time.time() - self.t0

    def event(self, tag, text=""):
        line = f"{hms(self.elapsed())}  {datetime.now().strftime('%H:%M:%S')}  {tag}  {text}".rstrip()
        self.ev_f.write(line + "\n")
        self.ev_f.flush()
        self.events.append(line)

    # ---- input --------------------------------------------------------------
    def handle_event(self, e):
        if e.type == pygame.QUIT:
            self.running = False
            return
        if self.note_mode:
            if e.type == pygame.TEXTINPUT:
                self.note_text += e.text
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_RETURN:
                    if self.note_text.strip():
                        self.event("NOTE", self.note_text.strip())
                    self.note_mode, self.note_text = False, ""
                    pygame.key.stop_text_input()
                elif e.key == pygame.K_ESCAPE:
                    self.note_mode, self.note_text = False, ""
                    pygame.key.stop_text_input()
                elif e.key == pygame.K_BACKSPACE:
                    self.note_text = self.note_text[:-1]
            return
        if e.type != pygame.KEYDOWN:
            return
        if e.key == pygame.K_ESCAPE:
            if time.time() - self.esc_at < 2.0:
                self.running = False
            else:
                self.esc_at = time.time()
                self.event("INFO", "Press ESC again within 2 s to quit")
        elif e.key == pygame.K_SPACE:
            self.paused = not self.paused
            self.event("PAUSE" if self.paused else "RESUME")
        elif e.key == pygame.K_n:
            self.note_mode, self.note_text = True, ""
            pygame.key.start_text_input()
        elif e.key == pygame.K_s:
            self.snapshot("manual")
        elif e.key == pygame.K_c:
            self.rig.angle = 0.0
            if self.args.mode == "drive":
                self.planner.cur = (self.planner.cur[0], self.planner.cur[1], 0.0)
            self.event("RESET", "steering estimate set to centre")
        elif e.key == pygame.K_h:
            self.rig.pedal = [0.0, 0.0]
            self.event("RESET", "pedal estimates set to released")
        elif e.key == pygame.K_v:
            self.camera.next_device()

    # ---- camera watching ----------------------------------------------------
    def _picture_ok(self):
        """False when the frame is a flat colour / blank (dead transmitter, no signal)."""
        if np is None:
            return True
        with self.camera._lock:
            frame = self.camera._frame
        if frame is None:
            return False
        small = frame[::8, ::8]
        return float(small.std()) > 4.0

    def _watch_camera(self, now):
        if not self.camera.enabled or now < self.next_pic_check:
            return
        self.next_pic_check = now + 1.0
        live = self.camera.status == "live" and self.camera.surface() is not None
        pic = live and self._picture_ok()
        self.picture = "n/a" if not self.camera.enabled else ("ok" if pic else ("blank" if live else "none"))
        if pic:
            if self.cam_first_live is None:
                self.cam_first_live = self.elapsed()
                self.next_snap = now + 5.0
                self.event("CAMERA", f"first picture ({self.camera.name}, {self.camera.mode})")
            self.cam_last_live = self.elapsed()
            self.cam_bad_since = None
            if self.cam_lost:
                self.cam_lost = False
                self.event("CAMERA BACK", "picture is back")
        elif self.cam_first_live is not None:
            if self.cam_bad_since is None:
                self.cam_bad_since = now
            elif now - self.cam_bad_since > 5.0 and not self.cam_lost:
                self.cam_lost = True
                self.event("CAMERA LOST",
                           f"no picture since {hms(self.cam_last_live)} -> camera ran "
                           f"{hms(self.cam_last_live - self.cam_first_live)}")
        if self.next_snap is not None and now >= self.next_snap:
            self.next_snap = now + self.snap_every
            self.snapshot("auto")

    def snapshot(self, why):
        surf = self.camera.surface()
        if surf is None:
            self.event("SNAPSHOT", f"{why}: no picture to save")
            return
        img = surf.copy()
        bar = pygame.Surface((img.get_width(), 30))
        bar.fill((0, 0, 0))
        img.blit(bar, (0, 0))
        txt = f"elapsed {hms(self.elapsed())}   {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}"
        img.blit(self.fonts["mid"].render(txt, True, (255, 255, 255)), (8, 4))
        name = f"snap_{int(self.elapsed()):06d}s_{hms(self.elapsed()).replace(':', '-')}.jpg"
        try:
            pygame.image.save(img, os.path.join(self.dir, "snapshots", name))
            self.last_snap_txt = f"{hms(self.elapsed())}"
            self.event("SNAPSHOT", f"{why}: {name}")
        except Exception as ex:
            self.event("SNAPSHOT", f"failed: {ex}")

    # ---- the control loop ---------------------------------------------------
    def update(self, dt):
        now = time.time()
        self.link.update(now)
        link_ok = self.link.ok(now)
        self._watch_camera(now)

        running = link_ok and not self.paused
        if running:
            if not self.started:
                self.started = True
                self.event("TEST", f"{self.args.mode} mode started: " + self.args.describe)
            if self.args.mode == "pulse":
                self.cmd, self.phase = self.planner.step(dt)
            else:
                th, br, st, phase = self.planner.step(dt)
                self.phase = phase
                d1, l1 = self.tracker.pedal(0, self.rig.pedal[0], th)
                d2, l2 = self.tracker.pedal(1, self.rig.pedal[1], br)
                ds, ls = self.tracker.steer(self.rig.angle, st)
                self.cmd = Cmd(ds, ls, d1, l1, d2, l2)
            self.run_clock += dt
            trip = self.planner.trip
            if self.args.mode == "drive" and getattr(self, "_last_trip", 0) != trip:
                self._last_trip = trip
                self.event("TRIP", f"#{trip} started")
        else:
            self.cmd = Cmd()
            if self.paused:
                self.phase = "PAUSED"
            elif not link_ok:
                self.phase = "Waiting for the transmitter"
        self.rig.integrate(self.cmd, dt)
        self.link.send(self.cmd, now)

        if now - self.last_log >= 1.0:
            self.last_log = now
            c = self.cmd
            self.csv.writerow([f"{self.elapsed():.0f}", datetime.now().strftime("%H:%M:%S"), self.phase,
                               self.planner.trip, f"{self.rig.pedal[0]:.2f}", f"{self.rig.pedal[1]:.2f}",
                               f"{self.rig.angle:.0f}", c.st_level, c.a1_level, c.a2_level,
                               self.link.sent, "ok" if link_ok else "down",
                               self.camera.status if self.camera.enabled else "off", self.picture])
            self.csv_f.flush()
        if self.args.hours and self.elapsed() >= self.args.hours * 3600:
            self.event("INFO", f"time limit of {self.args.hours} h reached")
            self.running = False

    def shutdown(self):
        self.event("END", f"test ran {hms(self.elapsed())}; drive cycle ran {hms(self.run_clock)}")
        if self.cam_first_live is not None:
            cam_run = (self.cam_last_live or 0) - self.cam_first_live
            self.event("SUMMARY", f"camera picture lasted {hms(cam_run)} "
                                  f"({'lost' if self.cam_lost else 'still ok at the end'})")
        self.link.close()
        self.camera.stop()
        for f in (self.csv_f, self.ev_f):
            try:
                f.close()
            except Exception:
                pass

    # ---- drawing --------------------------------------------------------
    def _text(self, dst, key, s, pos, col=g.TEXT, anchor="topleft"):
        img = self.fonts[key].render(s, True, col)
        r = img.get_rect(**{anchor: pos})
        dst.blit(img, r)
        return r

    def _panel(self, dst, rect, title):
        pygame.draw.rect(dst, g.PANEL, rect, border_radius=10)
        pygame.draw.rect(dst, g.LINE, rect, 1, border_radius=10)
        self._text(dst, "small", title.upper(), (rect.x + 14, rect.y + 9), g.DIM)

    def draw(self, dst):
        now = time.time()
        dst.fill(g.BG)
        link_ok = self.link.ok(now)
        # header
        self._text(dst, "mid", "BATTERY ENDURANCE TEST", (20, 18), g.TEXT)
        self._text(dst, "huge", hms(self.elapsed()), (W - 20, 4), g.TEXT, "topright")
        self._text(dst, "small", "elapsed", (W - 20, 56), g.DIM, "topright")

        # camera
        cam_r = pygame.Rect(20, 72, 680, 510)
        pygame.draw.rect(dst, (0, 0, 0), cam_r, border_radius=10)
        surf = self.camera.surface() if self.camera.enabled else None
        if surf is not None:
            sw, sh = surf.get_size()
            k = min(cam_r.w / sw, cam_r.h / sh)
            img = pygame.transform.smoothscale(surf, (int(sw * k), int(sh * k)))
            dst.blit(img, img.get_rect(center=cam_r.center))
        else:
            msg = "Camera off" if not self.camera.enabled else f"Camera: {self.camera.status}"
            self._text(dst, "big", msg, cam_r.center, g.DIM, "center")
        pygame.draw.rect(dst, g.LINE, cam_r, 1, border_radius=10)
        if self.cam_lost:
            band = pygame.Rect(cam_r.x, cam_r.y, cam_r.w, 46)
            pygame.draw.rect(dst, g.RED, band, border_top_left_radius=10, border_top_right_radius=10)
            self._text(dst, "mid", f"CAMERA LOST - ran {hms((self.cam_last_live or 0) - (self.cam_first_live or 0))}",
                       band.center, (255, 255, 255), "center")
        # camera status line
        up = hms((self.cam_last_live or 0) - self.cam_first_live) if self.cam_first_live is not None else "--:--:--"
        col = g.RED if self.cam_lost else (g.GREEN if self.picture == "ok" else g.AMBER)
        pygame.draw.circle(dst, col, (32, 604), 6)
        self._text(dst, "norm", f"{self.camera.name or 'camera'}   {self.camera.mode}   picture: {self.picture}",
                   (48, 594), g.TEXT)
        self._text(dst, "small", f"camera picture time {up}     last snapshot {self.last_snap_txt}     "
                                 f"every {self.args.snapshot_min:g} min", (48, 620), g.DIM)

        # right column
        x, w = 724, W - 724 - 20
        # drive
        r = pygame.Rect(x, 72, w, 112)
        pulse = self.args.mode == "pulse"
        self._panel(dst, r, "pulse test" if pulse else "drive cycle")
        self._text(dst, "big" if len(self.phase) < 24 else "mid", self.phase,
                   (r.x + 14, r.y + (28 if len(self.phase) < 24 else 33)), g.AMBER if self.paused else g.TEXT)
        self._text(dst, "small", f"{'cycle' if pulse else 'trip'} #{self.planner.trip}     "
                                 f"running {hms(self.run_clock)}", (r.x + 14, r.y + 70), g.DIM)
        if pulse:
            self._text(dst, "small", self.args.describe, (r.x + 14, r.y + 90), g.DIM)
        else:
            self._text(dst, "mid", f"{self.rig.speed:4.0f} km/h", (r.right - 14, r.y + 66), g.TEXT, "topright")
            self._text(dst, "small", "simulated", (r.right - 14, r.y + 90), g.DIM, "topright")

        # steering
        r = pygame.Rect(x, 196, w, 92)
        self._panel(dst, r, "steering wheel (estimate)")
        bar = pygame.Rect(r.x + 16, r.y + 44, r.w - 32, 12)
        pygame.draw.rect(dst, g.LINE, bar, border_radius=6)
        cx = bar.centerx
        pygame.draw.line(dst, g.DIM, (cx, bar.y - 5), (cx, bar.bottom + 5), 2)
        frac = clamp(self.rig.angle / g.STEER_MAX_DEG, -1, 1)
        mx = int(cx + frac * bar.w / 2)
        c = self.cmd
        pygame.draw.circle(dst, g.GREEN if c.st_level else g.TEXT, (mx, bar.centery), 10)
        side = "" if abs(self.rig.angle) < 1 else ("R" if self.rig.angle > 0 else "L")
        self._text(dst, "mid", f"{abs(self.rig.angle):.0f}° {side}", (r.right - 14, r.y + 8), g.TEXT, "topright")
        self._text(dst, "small", f"speed level {c.st_level}", (r.x + 16, r.y + 66), g.DIM)

        # pedals
        r = pygame.Rect(x, 300, w, 150)
        self._panel(dst, r, "pedals (estimate)")
        for i, (label, colr) in enumerate((("FUEL", g.GREEN), ("BRAKE", g.RED))):
            bx = r.x + 40 + i * (w // 2)
            trk = pygame.Rect(bx, r.y + 32, 34, 92)
            pygame.draw.rect(dst, g.LINE, trk, border_radius=6)
            hgt = int(trk.h * self.rig.pedal[i])
            if hgt > 0:
                pygame.draw.rect(dst, colr, (trk.x, trk.bottom - hgt, trk.w, hgt), border_radius=6)
            lvl = (c.a1_level, c.a2_level)[i]
            self._text(dst, "norm", label, (trk.right + 14, trk.y + 6), g.TEXT)
            self._text(dst, "small", f"level {lvl}" if lvl else "holding", (trk.right + 14, trk.y + 30), g.DIM)

        # link
        r = pygame.Rect(x, 462, w, 92)
        self._panel(dst, r, "link")
        lcol = g.GREEN if link_ok else (g.AMBER if self.link.state == "ready" else g.RED)
        pygame.draw.circle(dst, lcol, (r.x + 22, r.y + 42), 6)
        self._text(dst, "norm", (self.link.name or "searching...")[:34], (r.x + 38, r.y + 32), g.TEXT)
        self._text(dst, "small", self.link.msg[:52] if self.link.msg else
                   f"{self.link.rate():.1f} packets/s    {self.link.sent} sent", (r.x + 16, r.y + 62), g.DIM)

        # events
        r = pygame.Rect(x, 566, w, 124)
        self._panel(dst, r, "events")
        y = r.y + 28
        for line in list(self.events)[-6:]:
            self._text(dst, "small", line[:58], (r.x + 14, y), g.TEXT if "LOST" not in line else g.RED)
            y += 15

        # footer
        if self.note_mode:
            box = pygame.Rect(20, 648, 680, 36)
            pygame.draw.rect(dst, g.PANEL, box, border_radius=8)
            pygame.draw.rect(dst, g.AMBER, box, 1, border_radius=8)
            self._text(dst, "norm", "Note: " + self.note_text + "_", (box.x + 12, box.y + 8), g.TEXT)
        else:
            self._text(dst, "small", "SPACE pause   N note   S snapshot   C wheel centred   "
                                     "H pedals released   V camera   ESC x2 quit", (20, 660), g.DIM)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Steering rig battery endurance test")
    ap.add_argument("--port", help="serial port of the transmitter (default: auto-detect)")
    ap.add_argument("--dry-run", action="store_true", help="do not open a serial port")
    ap.add_argument("--camera", type=int, help="camera index (default: auto)")
    ap.add_argument("--no-camera", action="store_true", help="do not open any camera")
    ap.add_argument("--hours", type=float, default=0.0, help="stop by itself after this many hours (0 = never)")
    ap.add_argument("--snapshot-min", type=float, default=5.0, help="minutes between camera snapshots")
    ap.add_argument("--mode", choices=("pulse", "drive"), default="pulse",
                    help="pulse = timed steering / pedal moves (default); drive = realistic endless driving")
    ap.add_argument("--steer-every", type=float, default=5.0, help="pulse mode: seconds between steering moves")
    ap.add_argument("--steer-on", type=float, default=3.0, help="pulse mode: seconds the steering motor runs")
    ap.add_argument("--pedal-every", type=float, default=10.0, help="pulse mode: seconds between fuel / brake presses")
    ap.add_argument("--pedal-on", type=float, default=2.0,
                    help="pulse mode: seconds a pedal is pushed (and the same again to pull it back)")
    ap.add_argument("--pedal-level", type=int, default=None,
                    help="pedal speed level, 1-7 (default 5 in pulse mode, 3 in drive mode)")
    ap.add_argument("--steer-level", type=int, default=None,
                    help="steering speed level, 1-7 (default 2)")
    ap.add_argument("--steer-limit", type=float, default=180.0,
                    help="largest wheel angle (degrees each side) the cycle may ask for")
    ap.add_argument("--pace", type=float, default=1.0, help="time scale of the cycle (0.7 = faster, 1.5 = slower)")
    ap.add_argument("--seed", type=int, default=None, help="random seed (same seed = same drive)")
    a = ap.parse_args(argv)
    if a.pedal_level is None:
        a.pedal_level = 5 if a.mode == "pulse" else g.PEDAL_LEVEL_DEFAULT
    if a.steer_level is None:
        a.steer_level = 2
    a.pedal_level = int(clamp(a.pedal_level, 1, LEVEL_MAX))
    a.steer_level = int(clamp(a.steer_level, 1, LEVEL_MAX))
    a.steer_limit = clamp(a.steer_limit, 10.0, g.STEER_MAX_DEG)
    if a.mode == "pulse":
        a.steer_on = clamp(a.steer_on, 0.2, a.steer_every)
        a.pedal_every = max(a.pedal_every, 1.0)
        a.pedal_on = clamp(a.pedal_on, 0.2, a.pedal_every / 4)   # push + pull back must finish in half a period
        # keep one steering move inside the wheel's travel limit
        top = max(1, int(a.steer_limit // (g.STEER_DEG_PER_S_PER_LEVEL * a.steer_on)))
        a.steer_level = min(a.steer_level, top)
        a.describe = (f"steering {a.steer_on:g}s every {a.steer_every:g}s (level {a.steer_level}), "
                      f"fuel+brake {a.pedal_on:g}s every {a.pedal_every:g}s (level {a.pedal_level})")
    else:
        a.describe = "realistic drive cycle"
    a.pace = clamp(a.pace, 0.3, 4.0)
    return a


def main():
    args = parse_args()
    pygame.init()
    pygame.display.set_caption("Steering Rig - Battery Test")
    try:
        screen = pygame.display.set_mode((W, H), pygame.RESIZABLE | pygame.SCALED)
    except pygame.error:
        screen = pygame.display.set_mode((W, H))
    clock = pygame.time.Clock()
    app = App(args)
    try:
        while app.running:
            dt = min(clock.tick(60) / 1000.0, 0.25)
            for e in pygame.event.get():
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
