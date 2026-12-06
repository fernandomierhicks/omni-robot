"""The trip log (Dec 5, Fernando): what the robot did, once a second, always: no ● Rec needed, so a test nobody recorded
can still be looked at afterwards. ● Rec stays the high-rate recorder (recorder.py: the MCU black box, the Teensy's SD
log, the bag); a trip log line names the recording or fault dump running then, so a moment found here leads to those.

ROS-free; mission_node feeds it from what the console already has (its status, at 1 Hz, and its events as they happen),
so it adds no subscription and next to no load.

  <root>/<YYYY-MM-DD_HHMMSS>.jsonl.gz   one file per clock hour (a new one at each start, too: never appended to, so a
                                        file cut off by a power loss stays readable up to its last flush), gzip JSON
                                        Lines, flushed every flush_s (what a power loss can lose)
  records   {"type": "start", t, source, software, firmware, map, host}     the file's first line
            {"type": "s", t, ...}       a sample, 1 Hz: record() says which fields
            {"type": "event", t, level, text, source}     a console event or a fault, when it happens (on the
                                        disk within EVENT_FLUSH_S)
            {"type": "header", t, ...}  map, software or firmware once known or changed (set_header)
  t is wall time (unix s, local clock).

Size: the oldest files go once the folder passes max_bytes (robot.yaml omni_console triplog_max_mb); nothing is written
while the disk has less than MIN_FREE free. ~40 B/s compressed (~0.13 MB an hour of running, a test with random
values): 500 MB is thousands of hours.
root is ~/omni_data/triplog on the robot (beside the recordings, outside the workspace a deploy overwrites), <state_dir>
/triplog in the sim. Fetch with ros/tools/rec_fetch.sh; read with ros/tools/trip_log.py.
"""

from __future__ import annotations

import gzip
import json
import math
import re
import shutil
import time
import zlib
from pathlib import Path

FORMAT = "omni-trip/1"
MAX_MB = 500
FLUSH_S = 10.0
MIN_FREE = 0.3e9                 # bytes: below this free on the disk, the trip log pauses (recordings need 1 GB)
PRUNE_EVERY_S = 60.0
EVENT_FLUSH_S = 1.0              # s: an event is on the disk within this (one flush per burst)
NAME_RE = re.compile(r"\d{4}-\d{2}-\d{2}_\d{6}\.jsonl\.gz")
TEXT_MAX = 300


def _r(v, n=3):
    if isinstance(v, float):
        return round(v, n) if math.isfinite(v) else None
    return v


def _pick(d, keys, n=3):
    if not isinstance(d, dict):
        return None
    return {k: _r(d[k], n) for k in keys if d.get(k) is not None}


def record(s: dict) -> dict:
    """A sample from the console's status (mission_node publish_status's dict): who drives and how, where, the MCU's
    state, the pack, the drive guard, localization, the link, the computer, the arm, a recording. Missing parts are
    left out."""
    r = dict(type="s", t=round(float(s.get("t") or time.time()), 2), mission=s.get("mission"), task=s.get("task"),
             mode=s.get("robot_mode"))
    c = s.get("control") or {}
    if c.get("who"):
        r["who"] = c["who"]
    sp = s.get("speed") or {}
    if sp.get("mode"):
        r["speed"] = sp["mode"]
    p = s.get("pose")
    if p:
        r["pose"] = [p.get("frame"), _r(p.get("x")), _r(p.get("y")), _r(p.get("yaw"))] + (["stale"] if p.get("stale")
                                                                                          else [])
    g = s.get("goal")
    if g:
        r["goal"] = _pick(g, ("name", "x", "y"), 2)
    if s.get("progress") is not None:
        r["progress"] = _r(s["progress"], 2)
    m = s.get("mcu")
    if m:
        r["mcu"] = _pick(m, ("mode", "drive_mode", "profile", "v_bus", "battery_pct", "age", "vx", "vy", "wz", "slip",
                             "roll", "pitch", "sync_rtt_ms"))
        r["mcu"]["faults"] = [f.get("name") if isinstance(f, dict) else f for f in m.get("faults") or []]
        for k in ("wheel_cmd", "wheel_vel", "wheel_cur", "dm_err"):
            if m.get(k):
                r["mcu"][k] = [_r(v, 2) for v in m[k]]
    if s.get("motor_temp"):
        r["motor_temp"] = s["motor_temp"]
    rc = s.get("rc")
    if rc:
        r["rc"] = dict(ok=rc.get("ok"), manual=rc.get("manual"), ch=[_r(v, 2) for v in rc.get("ch") or []])
    man = s.get("manual") or {}
    if man.get("active"):
        r["stick"] = man.get("cmd")
    if s.get("guard"):
        r["guard"] = {k: _r(v) for k, v in s["guard"].items() if not isinstance(v, (list, dict))}
    if s.get("traction"):
        r["traction"] = _pick(s["traction"], ("active", "cap", "slip", "events", "last"))
    loc = s.get("localization")
    if loc:
        r["loc"] = _pick(loc, ("level", "explained", "sigma_xy"))
    if s.get("stuck"):
        r["stuck"] = s["stuck"] if isinstance(s["stuck"], (str, bool)) else True
    if s.get("lost"):
        r["lost"] = True
    lk = s.get("link")
    if lk:
        r["link"] = _pick(lk, ("connected", "drops", "mcu_restarts", "usb_only_drops", "errors", "rtt_ms",
                               "mcu_tick_late", "mcu_tick_max_us"))
        bb = lk.get("blackbox") or {}
        if bb.get("on"):
            r["link"]["blackbox"] = f"{bb.get('kind')}:{bb.get('name') or bb.get('path')}"
        sd = lk.get("sd") or {}
        if sd.get("logger"):
            r["link"]["sd"] = _pick(sd, ("card", "state", "dropped", "fetching"))
    sy = s.get("sys")
    if sy:
        r["sys"] = _pick(sy, ("load", "temp_c"), 2)
    w = s.get("wifi")
    if isinstance(w, dict):
        r["wifi"] = _pick(w, ("quality", "dbm"), 1)
    arm = s.get("arm")
    if arm:
        r["arm"] = _pick(arm, ("torque", "ok", "estop", "strained", "reflex_active", "current"))
        for k in ("joints", "temps", "loads"):
            if arm.get(k):
                r["arm"][k] = [_r(v, 2) for v in arm[k]]
    ai = s.get("ai") or {}
    if ai.get("lease"):
        t = ai.get("task") or {}
        r["ai"] = dict(owner=ai.get("owner"), task=t.get("kind"), state=t.get("state"))
    rec = s.get("rec") or {}
    if rec.get("on"):
        r["rec"] = rec.get("name")
    return r


class TripLog:
    def __init__(self, root, max_bytes: float = MAX_MB * 1e6, flush_s: float = FLUSH_S, min_free: float = MIN_FREE,
                 clock=time.time, disk=shutil.disk_usage, header: dict | None = None):
        self.root = Path(root).expanduser()
        self.max_bytes, self.flush_s, self.min_free = float(max_bytes), float(flush_s), float(min_free)
        self.clock, self.disk = clock, disk
        self.header = dict(header or {})
        self.f = None                    # gzip.GzipFile
        self.path = None
        self.hour = None                 # the open file's clock hour (local)
        self.t_flush = self.t_prune = -math.inf
        self.paused = None               # why nothing is written (a full disk, an error), else None
        self.lines = 0
        self.dirty = False               # events written since the last flush

    # -- writing ------------------------------------------------------------------------------------------------------
    def sample(self, status: dict):
        """One second of the console's status."""
        self.write(record(status))

    def event(self, level: str, text: str, source: str = "console", t: float | None = None):
        self.write(dict(type="event", t=round(t if t is not None else self.clock(), 3), level=level,
                        text=str(text)[:TEXT_MAX], source=source))
        self.dirty = True                # on the disk within EVENT_FLUSH_S (a burst of /rosout errors: one flush)
        if self.clock() - self.t_flush >= EVENT_FLUSH_S:
            self.flush()

    def set_header(self, **fields):
        """What the start line says (map, software, firmware). Known later than the file opened, or changed: a header
        line with the new values goes in now, and the next file starts with them."""
        new = {k: v for k, v in fields.items() if self.header.get(k) != v}
        if not new:
            return
        self.header.update(new)
        if self.f is not None:
            self.write(dict(type="header", t=round(self.clock(), 3), **new))

    def write(self, rec: dict):
        now = self.clock()
        hour = time.strftime("%Y-%m-%d_%H", time.localtime(now))
        if self.f is None or hour != self.hour:
            if not self._open(now, hour):
                return
        try:
            self.f.write((json.dumps(rec, separators=(",", ":"), default=str) + "\n").encode())
            self.lines += 1
        except (OSError, ValueError) as e:
            self._fail(f"write failed: {e}")
            return
        if now - self.t_flush >= self.flush_s or (self.dirty and now - self.t_flush >= EVENT_FLUSH_S):
            self.flush()
        if now - self.t_prune >= PRUNE_EVERY_S:
            self.prune()

    def _open(self, now: float, hour: str) -> bool:
        self.close()
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            free = float(self.disk(str(self.root)).free)
        except OSError as e:
            self.paused = f"no folder: {e}"
            return False
        if free < self.min_free:
            self.prune()
            self.paused = f"only {free / 1e9:.2f} GB free on the disk"
            return False
        name = time.strftime("%Y-%m-%d_%H%M%S", time.localtime(now)) + ".jsonl.gz"
        path = self.root / name
        n = 2
        while path.exists():             # two starts in one second: never append to a file
            path = self.root / name.replace(".jsonl.gz", f"-{n}.jsonl.gz")
            n += 1
        try:
            self.f = gzip.open(path, "wb", compresslevel=6)
        except OSError as e:
            self.paused = f"couldn't open {path}: {e}"
            return False
        self.path, self.hour, self.paused = path, hour, None
        self.t_flush = now
        self.f.write((json.dumps(dict(type="start", t=round(now, 3), format=FORMAT, **self.header),
                                 separators=(",", ":"), default=str) + "\n").encode())
        self.flush()                     # a new file is readable at once (its header and start line)
        self.prune()
        return True

    def _fail(self, why: str):
        self.paused = why
        try:
            if self.f is not None:
                self.f.close()
        except (OSError, ValueError):
            pass
        self.f = None

    def flush(self):
        if self.f is None:
            return
        self.t_flush = self.clock()
        self.dirty = False
        try:
            self.f.flush()               # Z_SYNC_FLUSH: everything so far decompresses
        except (OSError, ValueError) as e:
            self._fail(f"flush failed: {e}")

    def close(self):
        if self.f is not None:
            try:
                self.f.close()
            except (OSError, ValueError):
                pass
        self.f, self.hour = None, None

    # -- the folder ---------------------------------------------------------------------------------------------------
    def files(self) -> list:
        """The trip log's files, oldest first (by name: its start time)."""
        if not self.root.is_dir():
            return []
        return sorted(p for p in self.root.iterdir() if p.is_file() and NAME_RE.fullmatch(re.sub(r"-\d+(?=\.jsonl)",
                                                                                                  "", p.name)))

    def prune(self) -> list:
        """Deletes the oldest files while the folder is over max_bytes (never the open one). Returns their names."""
        self.t_prune = self.clock()
        files = self.files()
        sizes = {}
        for p in files:
            try:
                sizes[p] = p.stat().st_size
            except OSError:
                sizes[p] = 0
        total = sum(sizes.values())
        gone = []
        for p in files:
            if total <= self.max_bytes:
                break
            if p == self.path:
                continue
            try:
                p.unlink()
                total -= sizes[p]
                gone.append(p.name)
            except OSError:
                pass
        return gone

    def status(self) -> dict:
        files = self.files()
        return dict(on=self.f is not None, path=None if self.path is None else str(self.path), files=len(files),
                    bytes=sum(p.stat().st_size for p in files if p.exists()), max_bytes=self.max_bytes,
                    paused=self.paused)


def read(path) -> list:
    """A trip log file's records; a file cut off (power loss, still open) gives what was flushed."""
    try:
        data = Path(path).read_bytes()
    except OSError:
        return []
    try:                                 # zlib, not gzip.open: it gives everything up to a missing end, nothing lost
        text = zlib.decompressobj(16 + zlib.MAX_WBITS).decompress(data)
    except zlib.error:
        return []
    out = []
    for line in text.decode(errors="replace").splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            pass                         # a line cut off
    return out
