#!/usr/bin/env python3
"""
base_station.py -- reads the car's OBD values from the RASAN base station.

The base station (the ESP32 on the laptop's side of the LoRa link) serves a
dashboard at http://192.168.4.1 once the PC has joined its Wi-Fi network
(TJL-RASAN).  This module finds where that dashboard gets its numbers from,
polls it in a background thread and hands the console a plain dict.

No extra packages are needed (standard library only).

How it finds the data, in order:
  1. It reads the dashboard page and the scripts it loads, and collects every
     address that looks like a data endpoint (REST, event stream, metrics).
  2. It tries each one and keeps the one that contains the most known
     measurements (engine speed, coolant, throttle ...).
  3. If none works it falls back to reading the numbers printed on the page.

Run it on its own to see what it found:

    python base_station.py --probe              # list every endpoint it sees
    python base_station.py --probe --out probe.txt
    python base_station.py --watch              # print the values as they change
    python base_station.py --watch --fake       # no base station: made-up values

A missing measurement is None, never 0.  Values are as the car reports them:
they can be seconds old, and the base station does not say how old unless its
data carries an age field (then `age_s` is filled in).
"""
import argparse
import json
import math
import re
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from html.parser import HTMLParser

BASE_URL = "http://192.168.4.1"

# key, label on the dashboard, unit, decimals, OBD PID, names the data may use.
# Names are compared after lower-casing and dropping everything but letters and
# digits, so "Engine speed", "engine_speed" and "engineSpeed" all match.
FIELDS = [
    ("rpm",          "Engine speed",   "rpm",  0, 0x0C, ("rpm", "enginespeed", "enginerpm")),
    ("speed",        "Vehicle speed",  "km/h", 0, 0x0D, ("vehiclespeed", "speed", "speedkmh", "vss")),
    ("coolant",      "Coolant",        "°C",   0, 0x05, ("coolant", "coolanttemp", "ect", "enginecoolanttemperature")),
    ("throttle",     "Throttle",       "%",    0, 0x11, ("throttle", "throttlepos", "throttleposition", "tps")),
    ("rel_throttle", "Rel. throttle",  "%",    0, 0x45, ("relthrottle", "relativethrottle", "relativethrottleposition")),
    ("load",         "Engine load",    "%",    0, 0x04, ("engineload", "calculatedload", "calcload", "load")),
    ("fuel_level",   "Fuel level",     "%",    0, 0x2F, ("fuellevel", "fuellevelinput")),
    ("manifold",     "Manifold",       "kPa",  0, 0x0B, ("manifold", "map", "manifoldpressure", "intakemanifoldpressure")),
    ("intake_air",   "Intake air",     "°C",   0, 0x0F, ("intakeair", "intakeairtemp", "iat", "intaketemp")),
    ("stft",         "Short trim",     "%",    1, 0x06, ("shorttrim", "stft", "shorttermfueltrim")),
    ("ltft",         "Long trim",      "%",    1, 0x07, ("longtrim", "ltft", "longtermfueltrim")),
    ("timing",       "Timing",         "°",    0, 0x0E, ("timing", "timingadvance", "ignitiontiming")),
    ("abs_load",     "Abs. load",      "%",    0, 0x43, ("absload", "absoluteload")),
    ("o2_1",         "O2 sensor 1",    "V",    2, 0x14, ("o2sensor1", "o2s1", "o2b1s1", "o21")),
    ("o2_2",         "O2 sensor 2",    "V",    2, 0x15, ("o2sensor2", "o2s2", "o2b1s2", "o22")),
    ("ambient",      "Ambient",        "°C",   0, 0x46, ("ambient", "ambienttemp", "ambientairtemp")),
    ("evap",         "Evap purge",     "%",    0, 0x2E, ("evap", "evappurge", "commandedevap")),
    ("ecu_v",        "ECU voltage",    "V",    1, 0x42, ("ecuvoltage", "ecuv", "controlmodulevoltage")),
    ("obd_v",        "OBD supply",     "V",    1, None, ("obdsupply", "obdvoltage", "obdv", "adaptervoltage")),
]
KEYS = [f[0] for f in FIELDS]
LABEL = {f[0]: f[1] for f in FIELDS}
UNIT = {f[0]: f[2] for f in FIELDS}
DECIMALS = {f[0]: f[3] for f in FIELDS}
BY_PID = {f[4]: f[0] for f in FIELDS if f[4] is not None}
BY_ALIAS = {}
for _f in FIELDS:
    for _a in _f[5]:
        BY_ALIAS[_a] = _f[0]
    BY_ALIAS[re.sub(r"[^a-z0-9]", "", _f[1].lower())] = _f[0]

VALUE_KEYS = ("value", "val", "v", "reading", "data", "now", "current")
NAME_KEYS = ("name", "label", "title", "pid", "id", "key", "param", "metric", "signal")
AGE_KEYS = ("age_s", "age", "frame_age", "frame_age_s", "last_frame_age", "last_seen_s", "lastseen")
SKIP_EXT = (".css", ".js", ".png", ".jpg", ".jpeg", ".svg", ".ico", ".woff", ".woff2",
            ".ttf", ".map", ".gif", ".webp", ".html", ".htm")
HINTS = ("api", "live", "state", "status", "pid", "data", "json", "event", "stream", "sse",
         "metric", "car", "obd", "frame", "vehicle")
GUESSES = ("/api/live", "/api/state", "/api/status", "/api/pids", "/api/pid", "/api/car",
           "/api/obd", "/api/vehicle", "/api/latest", "/api/data", "/api/frame", "/api/all",
           "/live", "/state", "/status", "/pids", "/data", "/json", "/car", "/obd",
           "/events", "/stream", "/sse", "/api/events", "/api/stream", "/metrics")


def norm(text):
    return re.sub(r"[^a-z0-9]", "", str(text).lower())


def to_number(v):
    """A number from whatever the data holds, or None for a missing value."""
    if v is None or isinstance(v, bool):
        return None
    if isinstance(v, (int, float)):
        return None if (isinstance(v, float) and not math.isfinite(v)) else float(v)
    if isinstance(v, str):
        m = re.search(r"-?\d+(?:\.\d+)?", v)
        return float(m.group(0)) if m else None
    return None


def field_for(name=None, pid=None):
    """Which of our fields a name or PID refers to, or None."""
    if isinstance(pid, int) and not isinstance(pid, bool) and pid in BY_PID:
        return BY_PID[pid]
    for text in (pid, name):
        if text is None:
            continue
        s = str(text).strip().lower()
        m = re.fullmatch(r"(?:0x|pid[_ ]?)([0-9a-f]{1,2})", s)
        if m and int(m.group(1), 16) in BY_PID:
            return BY_PID[int(m.group(1), 16)]
        n = norm(s)
        if n in BY_ALIAS:
            return BY_ALIAS[n]
        for alias, key in BY_ALIAS.items():          # long names only, to avoid false hits
            if len(alias) >= 7 and alias in n:
                return key
    return None


# --------------------------------------------------------------------------
# Reading values out of whatever the base station sends
# --------------------------------------------------------------------------
def extract(obj):
    """Walk JSON and return ({field: number or None}, age_seconds or None)."""
    out, age = {}, []
    _walk(obj, out, age, 0)
    return out, (age[0] if age else None)


def _walk(obj, out, age, depth):
    if depth > 6:
        return
    if isinstance(obj, list):
        for item in obj:
            _walk(item, out, age, depth + 1)
        return
    if not isinstance(obj, dict):
        return
    for ak in AGE_KEYS:
        if ak in obj and not age:
            a = to_number(obj[ak])
            if a is not None and a >= 0:
                age.append(a)
    # a record: {"name": "Engine speed", "value": 812}  or  {"pid": "0x0C", "value": 812}
    vk = next((k for k in VALUE_KEYS if k in obj and not isinstance(obj[k], (dict, list))), None)
    if vk is not None:
        name = next((obj[k] for k in NAME_KEYS if k in obj and not isinstance(obj[k], (dict, list))), None)
        key = field_for(name, obj.get("pid")) or (field_for(name) if name is not None else None)
        if key:
            out[key] = to_number(obj[vk])
    for k, v in obj.items():
        key = field_for(k)
        if isinstance(v, dict):
            vk2 = next((x for x in VALUE_KEYS if x in v and not isinstance(v[x], (dict, list))), None)
            if key and vk2 is not None:                       # "rpm": {"value": 812, ...}
                out[key] = to_number(v[vk2])
            else:
                _walk(v, out, age, depth + 1)
        elif isinstance(v, list):
            _walk(v, out, age, depth + 1)
        elif key and key not in out:
            out[key] = to_number(v)


def parse_prometheus(text):
    out = {}
    for line in text.splitlines():
        if not line or line.startswith("#"):
            continue
        m = re.match(r"([A-Za-z_:][\w:]*)(\{[^}]*\})?\s+(\S+)", line)
        if not m:
            continue
        key = field_for(m.group(1) + " " + (m.group(2) or ""))
        if key is None:
            key = field_for(m.group(1))
        if key is None and m.group(2):
            pm = re.search(r'pid="?(0x[0-9A-Fa-f]+|\d+)', m.group(2))
            if pm:
                key = field_for(pm.group(1))
        if key:
            out[key] = to_number(m.group(3))
    return out


class _TextTokens(HTMLParser):
    def __init__(self):
        super().__init__()
        self.tokens, self._skip = [], 0

    def handle_starttag(self, tag, attrs):
        if tag in ("script", "style"):
            self._skip += 1

    def handle_endtag(self, tag):
        if tag in ("script", "style") and self._skip:
            self._skip -= 1

    def handle_data(self, data):
        if not self._skip and data.strip():
            self.tokens.append(data.strip())


def scrape_html(text):
    """Fallback: read the numbers printed under each label on the page itself."""
    p = _TextTokens()
    try:
        p.feed(text)
    except Exception:
        return {}
    labels = {norm(LABEL[k]): k for k in KEYS}
    out, toks = {}, p.tokens
    for i, t in enumerate(toks):
        key = labels.get(norm(t))
        if not key or key in out:
            continue
        for nxt in toks[i + 1:i + 4]:
            if norm(nxt) in labels:
                break
            if re.fullmatch(r"-?\d+(?:\.\d+)?(?:\s*\S{0,6})?", nxt):
                out[key] = to_number(nxt)
                break
            if nxt in ("—", "-", "--", "–"):
                out[key] = None
                break
    return out


def parse_body(body, ctype=""):
    """(fields, age) from a response body of unknown format; ({}, None) if nothing known."""
    body = body.strip()
    if not body:
        return {}, None
    if body[:1] in "{[":
        try:
            return extract(json.loads(body))
        except ValueError:
            pass
    if "text/html" in ctype or body[:1] == "<":
        return scrape_html(body), None
    return parse_prometheus(body), None


# --------------------------------------------------------------------------
# The reader
# --------------------------------------------------------------------------
class BaseStation:
    """Polls the base station in a background thread.  Call snapshot() any time."""

    def __init__(self, base=BASE_URL, interval=1.0, fake=False, endpoint=None):
        self.base = base.rstrip("/")
        self.interval = interval
        self.fake = fake
        self.endpoint = endpoint          # a path such as "/api/live"; found automatically if None
        self.kind = "rest"                # "rest" or "sse"
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self.values = {k: None for k in KEYS}
        self.link = "searching"           # searching | online | offline
        self.error = "starting"
        self.age_s = None                 # age the base station reports, if it does
        self.updated = 0.0                # when the numbers last changed
        self.polled = 0.0                 # when the base station last answered
        self.report = []                  # what discovery saw (for --probe)

    # ---- control ------------------------------------------------------------
    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name="base-station", daemon=True)
            self._thread.start()
        return self

    def stop(self):
        self._stop.set()

    def snapshot(self):
        with self._lock:
            now = time.time()
            return {
                "link": self.link, "error": self.error, "endpoint": self.endpoint,
                "values": dict(self.values), "age_s": self.age_s,
                "since_change": (now - self.updated) if self.updated else None,
                "since_poll": (now - self.polled) if self.polled else None,
                "updated": self.updated,
            }

    # ---- internals ----------------------------------------------------------
    def _set(self, fields, age=None, ok=True):
        with self._lock:
            now = time.time()
            changed = False
            for k, v in fields.items():
                if self.values.get(k) != v:
                    changed = True
                self.values[k] = v
            if changed:
                self.updated = now
            if age is not None:
                self.age_s = age
            if ok:
                self.polled = now
                self.link, self.error = "online", ""

    def _fail(self, why):
        with self._lock:
            self.link, self.error = "offline", why[:90]

    def _get(self, url, timeout=2.5, limit=400_000):
        req = urllib.request.Request(url, headers={"User-Agent": "rasan-console", "Accept": "*/*"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            ctype = r.headers.get("Content-Type", "")
            if "event-stream" in ctype:
                return ctype, self._first_sse(r)
            return ctype, r.read(limit).decode("utf-8", "replace")

    @staticmethod
    def _first_sse(resp):
        """First `data:` payload of an event stream (the stream never ends)."""
        deadline = time.time() + 4
        try:
            while time.time() < deadline:
                line = resp.readline().decode("utf-8", "replace").strip()
                if line.startswith("data:"):
                    return line[5:].strip()
        except (socket.timeout, OSError):
            pass
        return ""

    def _candidates(self):
        found, seen = [], set()

        def add(path):
            path = path.split("#")[0]
            bare = path.split("?")[0].lower()
            if bare in ("", "/") or bare.endswith(SKIP_EXT) or path in seen:
                return
            seen.add(path)
            found.append(path)

        page = ""
        try:
            _, page = self._get(self.base + "/")
        except Exception as ex:
            raise ConnectionError(f"cannot reach {self.base} ({ex})")
        sources = [page]
        for src in re.findall(r"<script[^>]+src=[\"']([^\"']+)", page)[:6]:
            url = urllib.parse.urljoin(self.base + "/", src)
            if url.startswith(self.base):
                try:
                    sources.append(self._get(url)[1])
                except Exception:
                    pass
        for text in sources:
            for m in re.finditer(r"[\"'`](/[A-Za-z0-9_\-./]*[A-Za-z0-9_\-/](?:\?[A-Za-z0-9_=&\-]*)?)[\"'`]", text):
                add(m.group(1))
        hinted = [p for p in found if any(h in p.lower() for h in HINTS)]
        rest = [p for p in found if p not in hinted]
        for g in GUESSES:
            add(g)
        guessed = [p for p in found if p not in hinted and p not in rest]
        return hinted + rest + guessed, page

    def _discover(self):
        cands, page = self._candidates()
        report, best = [], None
        for path in cands[:45]:
            if self._stop.is_set():
                return
            item = {"path": path, "status": "", "ctype": "", "sample": "", "fields": []}
            try:
                ctype, body = self._get(self.base + path, timeout=2.5)
                fields, _ = parse_body(body, ctype)
                item.update(status="ok", ctype=ctype, sample=body[:300].replace("\n", " "), fields=sorted(fields))
                if "text/html" not in ctype and fields:
                    kind = "sse" if "event-stream" in ctype else "rest"
                    score = (len(fields), kind == "rest")
                    if best is None or score > best[0]:
                        best = (score, path, kind)
            except urllib.error.HTTPError as ex:
                item["status"] = f"HTTP {ex.code}"
            except Exception as ex:
                item["status"] = type(ex).__name__
            report.append(item)
        self.report = report
        if best:
            with self._lock:
                self.endpoint, self.kind = best[1], best[2]
            return
        # nothing structured: read the numbers printed on the page itself
        if scrape_html(page):
            with self._lock:
                self.endpoint, self.kind = "/", "page"
            return
        raise LookupError(f"found {len(report)} addresses but none holds vehicle data yet")

    def _run(self):
        if self.fake:
            return self._run_fake()
        retry_at = 0.0
        while not self._stop.is_set():
            try:
                if self.endpoint is None:
                    if time.time() < retry_at:
                        self._stop.wait(0.5)
                        continue
                    self._discover()
                    continue
                if self.kind == "sse":
                    self._run_sse()
                else:
                    ctype, body = self._get(self.base + self.endpoint)
                    fields, age = parse_body(body, ctype)
                    if fields:
                        self._set(fields, age)
                    else:
                        self._set({}, age)            # answered, but nothing we know
                    self._stop.wait(self.interval)
            except LookupError as ex:
                self.link_note(str(ex))
                retry_at = time.time() + 8
            except Exception as ex:
                self._fail(str(ex))
                self._stop.wait(2.0)

    def link_note(self, why):
        with self._lock:
            self.link, self.error = "online", why[:90]
            self.polled = time.time()

    def _run_sse(self):
        req = urllib.request.Request(self.base + self.endpoint, headers={"Accept": "text/event-stream"})
        with urllib.request.urlopen(req, timeout=15) as r:
            while not self._stop.is_set():
                line = r.readline()
                if not line:
                    raise ConnectionError("event stream closed")
                line = line.decode("utf-8", "replace").strip()
                if line.startswith("data:"):
                    fields, age = parse_body(line[5:].strip())
                    self._set(fields, age)

    def _run_fake(self):
        """Made-up values, one frame every 2.05 s -- for trying the screen without a car."""
        t0 = time.time()
        with self._lock:
            self.endpoint = "(made-up values)"
        while not self._stop.is_set():
            t = time.time() - t0
            g = max(0.0, math.sin(t / 6.0))
            v = {
                "rpm": 820 + 2400 * g, "speed": 70 * g, "coolant": 88 + 2 * math.sin(t / 40),
                "throttle": 12 + 60 * g, "rel_throttle": 8 + 40 * g, "load": 18 + 55 * g,
                "fuel_level": 54.0, "manifold": 32 + 50 * g, "intake_air": 31.0,
                "stft": -1.5 + 2 * math.sin(t), "ltft": 1.2, "timing": 11 + 8 * g,
                "abs_load": 20 + 50 * g, "o2_1": 0.45 + 0.3 * math.sin(t * 2), "o2_2": 0.62,
                "ambient": 29.0, "evap": 12.0, "ecu_v": 14.1, "obd_v": 13.9,
            }
            self._set({k: round(x, 2) for k, x in v.items()}, 0.0)
            self._stop.wait(2.05)


# --------------------------------------------------------------------------
# Command line: --probe and --watch
# --------------------------------------------------------------------------
def _probe(base, out):
    bs = BaseStation(base)
    lines = []
    try:
        bs._discover()
    except LookupError as ex:
        lines.append(f"NOTE: {ex}")
    except ConnectionError as ex:
        lines.append(f"CANNOT REACH THE BASE STATION: {ex}")
        lines.append("Join the TJL-RASAN Wi-Fi network first (password rasan-2026).")
    lines.append(f"base station: {base}")
    lines.append(f"chosen: {bs.endpoint} ({bs.kind})" if bs.endpoint else "chosen: nothing yet")
    for it in bs.report:
        lines.append(f"- {it['path']}  [{it['status']}] {it['ctype']}")
        if it["fields"]:
            lines.append(f"    known fields: {', '.join(it['fields'])}")
        if it["sample"] and it["status"] == "ok":
            lines.append(f"    sample: {it['sample']}")
    text = "\n".join(lines)
    print(text)
    if out:
        with open(out, "w", encoding="utf-8") as fh:
            fh.write(text + "\n")
        print(f"\nsaved to {out} -- paste it back so the reader can be matched to the real data")


def _watch(base, fake):
    bs = BaseStation(base, fake=fake).start()
    last = None
    try:
        while True:
            s = bs.snapshot()
            shown = {k: v for k, v in s["values"].items() if v is not None}
            if (s["link"], shown) != last:
                last = (s["link"], shown)
                print(time.strftime("%H:%M:%S"), s["link"], s["endpoint"] or "-", s["error"] or "")
                for k in KEYS:
                    v = s["values"][k]
                    print(f"   {LABEL[k]:<14}{'—' if v is None else f'{v:.{DECIMALS[k]}f} {UNIT[k]}'}")
            time.sleep(0.5)
    except KeyboardInterrupt:
        bs.stop()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="RASAN base station reader")
    ap.add_argument("--url", default=BASE_URL)
    ap.add_argument("--probe", action="store_true", help="list every address the dashboard uses")
    ap.add_argument("--watch", action="store_true", help="print the values as they change")
    ap.add_argument("--fake", action="store_true", help="made-up values, no base station needed")
    ap.add_argument("--out", help="with --probe: save the report to this file")
    a = ap.parse_args()
    if a.probe:
        _probe(a.url, a.out)
    else:
        _watch(a.url, a.fake)
