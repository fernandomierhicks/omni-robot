"""The arm pen's picks from a terminal (Dec 6): find, pick and attended trials against the arm bench started with --pen
(arm_pen.cmd), straight on arm_node's /arm/request, so no console mode or AI lease is in the way. Run it in WSL through
omni.sh, which sets the bench's ROS domain:

    ros/omni.sh arm-pen find [--color red] [--shape any|square|round|long] [--range 0.8]
    ros/omni.sh arm-pen pick ID                 # one object of the last find: look, grasp, the bin
    ros/omni.sh arm-pen grab [--shape round]    # find, the best candidate, pick; then the camera checks the spot
    ros/omni.sh arm-pen pick ID --hold          # grasp, lift, hold it over its spot (no bin; the pen's pick)
    ros/omni.sh arm-pen place X,Y[,Z]           # put the held thing down there (base_link m), never the bin
    (a pick saves the D435's colour at each step in ~/omni_data/pen/pick_*/; afterwards the camera looks again: an
    object still within 4 cm of its spot is a miss, whatever the gripper read)
    ros/omni.sh arm-pen loadcal [--quick]       # the joints' load model, unattended: holds + sweeps, the driver's
                                                # contact detector and reflex use it once it passes
    ros/omni.sh arm-pen loadcal --attended      # the whole procedure: two weights, ruler heights, a luggage-scale
                                                # pull (the zeros, sag, masses); its prompts here, answers typed
    ros/omni.sh arm-pen contact --moves         # a tour, no one touching: peaks against the thresholds
    ros/omni.sh arm-pen contact 30              # 30 s live: push the arm, each contact is printed
    ros/omni.sh arm-pen tidy                  # everything in reach, one after the other
    ros/omni.sh arm-pen trials 10 [--color red] # attended: place a thing, Enter, find + pick, you say if it is binned
    ros/omni.sh arm-pen tagcal [90] [--cube-kg 0.04]   # the arm against the D435 (tagcal.py): the tag cube on the
                                                # fixed finger, the jaw clamps it; unattended, ~10 min, then the solve
    ros/omni.sh arm-pen stop                    # stop the task; the arm stows

Each find's annotated picture and every trial's row go to ~/omni_data/pen/ (WSL: recordings stay out of Dropbox).
Coordinates are base_link's (the robot's centre on the floor, x ahead): with no base, odom is base_link.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import struct
import sys
import time
import zlib
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

OUT = Path(os.path.expanduser("~/omni_data/pen"))
# base_link m, in front only (a monitor stands behind the pen): juggle's spots, each in the camera's floor view
JUGGLE_SPOTS = [(0.36, 0.06), (0.42, -0.10), (0.34, -0.06), (0.44, 0.10), (0.39, 0.00)]
STILL_R = 0.04                  # m: a candidate this near the picked object's spot after the pick: it is still there


def write_png(path: Path, w: int, h: int, rgb: bytes):
    raw = b"".join(b"\x00" + rgb[y * w * 3:(y + 1) * w * 3] for y in range(h))

    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


class Pen(Node):
    def __init__(self):
        super().__init__("arm_pen")
        self.state: dict | None = None
        self.image: Image | None = None
        self.seen_ev = 0
        self.found: dict | None = None                    # the last find's answer
        self.rec: Path | None = None                      # a pick's frames go here (record())
        self.rec_n, self.t_rec, self.color = 0, 0.0, None
        self.color_sub = None
        self.pub = self.create_publisher(String, "/arm/request", 10)
        self.create_subscription(String, "/arm/state", self._on_state, 10)
        self.create_subscription(Image, "/arm/find_image", lambda m: setattr(self, "image", m), 2)

    def _on_state(self, m: String):
        try:
            self.state = json.loads(m.data)
        except ValueError:
            return
        for ev in self.state.get("events", []):
            if ev["n"] > self.seen_ev:
                self.seen_ev = ev["n"]
                print(f"    arm: {ev['text']}")
                self._snap(ev["text"])

    # -- a pick's pictures: the D435's colour at every event and every REC_DT between -----------------------------
    REC_DT = 0.7

    def record(self, on: bool):
        if on:
            self.rec = OUT / f"pick_{time.strftime('%Y%m%d_%H%M%S')}"
            self.rec.mkdir(parents=True, exist_ok=True)
            self.rec_n, self.t_rec = 0, time.monotonic()
            self.color_sub = self.create_subscription(Image, "/d435/color/image_raw", self._on_color, 2)
        else:
            if self.color_sub is not None:
                self.destroy_subscription(self.color_sub)
            self.color_sub, self.rec = None, None

    def _on_color(self, m: Image):
        self.color = m
        if self.rec is not None and time.monotonic() - self.t_rec >= self.REC_DT:
            self._snap("")

    def _snap(self, what: str):
        m = self.color
        if self.rec is None or m is None or m.encoding != "rgb8":
            return
        self.t_rec = time.monotonic()
        self.rec_n += 1
        tag = "".join(ch if ch.isalnum() else "_" for ch in what)[:40].strip("_")
        write_png(self.rec / f"{self.rec_n:03d}_{((self.state or {}).get('tidy') or {}).get('state', '')}_{tag}.png",
                  m.width, m.height, bytes(m.data))

    def send(self, **req):
        # Dec 6: a request published before arm_node's subscription matched was lost (the pick never started)
        self.wait(lambda: self.pub.get_subscription_count() > 0, 5.0, "arm_node on /arm/request")
        self.pub.publish(String(data=json.dumps(req)))

    def wait(self, until, timeout: float, what: str):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if until():
                return True
        if what:
            print(f"  no {what} in {timeout:.0f} s")
        return False

    def ready(self) -> bool:
        if not self.wait(lambda: self.state is not None, 10.0, "/arm/state (is the bench running with --pen?)"):
            return False
        self.seen_ev = max([e["n"] for e in self.state.get("events", [])] or [0])   # old events stay quiet
        if not self.state.get("connected"):
            print("  the arm isn't connected (tcp_bridge.py, the 12 V, the bench's log)")
            return False
        fb = self.state.get("fixed_base")
        if fb is None:
            print("  arm_node isn't in fixed-base mode: start the bench with --pen (arm_pen.cmd), or it will try to "
                  "drive a base that isn't there")
            return False
        band = fb.get("reach_x")
        if band:
            print(f"  reach: a 3 cm cube on the centreline from x {band[0]:.2f} to {band[1]:.2f} m (base_link); the "
                  "camera's floor starts near x 0.31")
        return True

    def find(self, color=None, shape="any", rng=0.8, save=True) -> dict | None:
        rid = f"pen{int(time.time() * 1000) % 10 ** 9}"
        self.image = None
        self.send(verb="find", id=rid, color=color, shape=shape, max_range=rng)
        if not self.wait(lambda: (self.state or {}).get("found", {}) and self.state["found"].get("id") == rid, 15.0,
                         "find answer"):
            return None
        f = self.found = self.state["found"]
        if f.get("error"):
            print(f"  find: {f['error']}")
            return f
        for c in f["candidates"]:
            col, sh = c["color"], c["shape"]
            print(f"  {c['id']:>3}  {(col.get('name') or '?'):<7} {sh['class']}{'' if sh['sure'] else '?':<1} "
                  f"{c['size_mm'][0]:>3} x {c['size_mm'][1]:>3} x {c['size_mm'][2]:>3} mm  at ({c['x']:.3f}, "
                  f"{c['y']:+.3f})  {c['range_m']:.2f} m  score {c['score']:.2f}  {c['pixels']} px")
        if not f["candidates"]:
            print("  nothing on the floor" + (f" ({len(f['image_only'])} colour blobs without depth)"
                                              if f.get("image_only") else ""))
        if save and self.wait(lambda: self.image is not None, 3.0, "find image"):
            OUT.mkdir(parents=True, exist_ok=True)
            p = OUT / f"find_{time.strftime('%Y%m%d_%H%M%S')}.png"
            m = self.image
            write_png(p, m.width, m.height, bytes(m.data))
            print(f"  picture: {p}")
        return f

    def pick(self, oid: int, timeout: float = 120.0, hold: bool = False) -> dict:
        """hold (Dec 8): keep it, held where the lift ended over its spot (keep, carry here): nothing swings to the
        bin. A stop while holding bins it, so with hold a timeout only holds the arm where it is."""
        t0 = time.monotonic()
        where = next(((c["x"], c["y"]) for c in (self.found or {}).get("candidates", []) if c["id"] == oid), None)
        self.record(True)
        rec = self.rec
        try:
            extra = dict(keep=True, carry="here") if hold else {}
            self.send(verb="tidy", only=int(oid), max_objects=1, radius=2.0, **extra)
            self.wait(lambda: (self.state or {}).get("tidy_on"), 5.0, "task start")
            done = self.wait(lambda: not (self.state or {}).get("tidy_on"), timeout, "end of the pick")
            if not done:
                self.send(verb="hold" if hold else "stop")
        finally:
            self.record(False)
        tk = (self.state or {}).get("tidy") or {}
        r = dict(outcome=tk.get("outcome") or tk.get("reason") or ("timeout" if not done else "?"),
                 stages=tk.get("stages", {}), seconds=round(time.monotonic() - t0, 1), still_there=None)
        print(f"  pick {oid}: {r['outcome']} {r['stages']} in {r['seconds']} s; frames: {rec}")
        if tk.get("grasp"):                                # Dec 10: the grasp planner's choice (grasp.describe)
            r["grasp"] = tk["grasp"]
            print(f"  grasp: {tk['grasp']}")
        if where is not None:
            r["still_there"] = self.still_there(*where)
            print(f"  check: {'MISSED: still on the plate' if r['still_there'] else 'gone from the plate'} "
                  f"(the camera, within {STILL_R * 100:.0f} cm of ({where[0]:.3f}, {where[1]:+.3f}))")
        return r

    def place(self, x: float, y: float, z: float = 0.0, timeout: float = 150.0) -> dict:
        """Put the held object down at (x, y) base_link, in front, its bottom at height z (0: the floor; another
        object's top) (Dec 8): over the spot from where the arm stands, down, open, up to the high pose. Never the bin."""
        self.record(True)
        rec = self.rec
        try:
            self.send(verb="place", x=float(x), y=float(y), z=float(z), frame="base")
            self.wait(lambda: (self.state or {}).get("tidy_on"), 8.0, "place start")
            done = self.wait(lambda: not (self.state or {}).get("tidy_on"), timeout, "end of the place")
            if not done:
                self.send(verb="hold")
        finally:
            self.record(False)
        tk = (self.state or {}).get("tidy") or {}
        r = dict(outcome=tk.get("outcome") or tk.get("reason") or ("timeout" if not done else "?"),
                 held=tk.get("held"))
        print(f"  place at ({x:.3f}, {y:+.3f}, z {z:.3f}): {r['outcome']}; frames: {rec}")
        return r

    def put_on(self, oid: int, onto: int, rng: float = 0.8) -> dict:
        """Dec 8: pick object oid (held over its spot, no bin) and put it down on top of object onto (its find's
        place and height)."""
        f = self.find(None, "any", rng, save=True)
        cands = {c["id"]: c for c in (f or {}).get("candidates") or []}
        if oid not in cands or onto not in cands:
            print(f"  ids {oid} and {onto} must both be in the find ({sorted(cands)})")
            return dict(outcome="not_found")
        b = cands[onto]
        top = b["size_mm"][2] / 1000.0
        print(f"  onto object {onto}: ({b['x']:.3f}, {b['y']:+.3f}), top {1000 * top:.0f} mm")
        r = self.pick(int(oid), hold=True)
        if r["outcome"] != "held":
            print("  the pick didn't end holding it: stopping here")
            return r
        return self.place(b["x"], b["y"], top)

    def juggle(self, spots: list[tuple[float, float]], rng: float = 0.8) -> list[dict]:
        """Dec 8: the held object down at each spot in turn, found again and picked up (held over its spot, no bin)."""
        log = []
        for i, (x, y) in enumerate(spots, 1):
            print(f"\n  round {i}/{len(spots)}: down at ({x:.3f}, {y:+.3f})")
            held = ((self.state or {}).get("tidy") or {}).get("held")
            if not held:
                print("  nothing held: stopping")
                break
            p = self.place(x, y)
            row = dict(spot=[x, y], place=p["outcome"])
            log.append(row)
            if p["outcome"] != "placed":
                print("  the place didn't end placed: stopping here")
                break
            self.wait(lambda: False, 1.5, "")                 # the arm out of view, the depth settles
            f = self.find(None, "any", rng, save=True)
            cands = (f or {}).get("candidates") or []
            if not cands:
                print("  the camera doesn't find it: stopping")
                break
            c = min(cands, key=lambda c: math.hypot(c["x"] - x, c["y"] - y))
            row["found"] = [c["x"], c["y"]]
            row["off_mm"] = round(1000 * math.hypot(c["x"] - x, c["y"] - y), 1)
            print(f"  found it {row['off_mm']:.0f} mm from where it was put: id {c['id']} at ({c['x']:.3f}, "
                  f"{c['y']:+.3f})")
            r = self.pick(int(c["id"]), hold=True)
            row.update(pick=r["outcome"], stages=r["stages"], seconds=r["seconds"])
            if r["outcome"] != "held":
                print("  the pick didn't end holding it: stopping here")
                break
        print("\n  round  spot              place   found off   pick")
        for i, r in enumerate(log, 1):
            print(f"  {i:>5}  ({r['spot'][0]:.3f}, {r['spot'][1]:+.3f})  {r['place']:<7} "
                  f"{(str(r.get('off_mm', '-')) + ' mm'):<10} {r.get('pick', '-')} {r.get('seconds', '')}")
        return log

    # -- the jaw's own numbers (Dec 6): open / close cycles, its position and current from the servo ------------------
    def jaw_cycles(self, open_deg: float, close_deg: float, cycles: int, torques: list[int], hold: float) -> Path:
        """Only the jaw moves (goto joints: the other five null). Each torque limit (arm_driver grip_torque, 0.1 %),
        `cycles` times: open, wait, close past where the fingers meet (they stall on each other), wait. /arm/servo's
        jaw at 50 Hz to a CSV: t, torque, phase, goal, position, velocity, current, duty."""
        from omni_interfaces.msg import ArmServoState
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / f"jaw_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        f = path.open("w")
        f.write("t,torque,phase,goal,pos,vel,current,duty\n")
        tag = {"torque": 0, "phase": ""}
        t0 = time.monotonic()

        def on_servo(m):
            if len(m.position_raw) < 6:
                return
            cur = m.current[5] if len(m.current) >= 6 else float("nan")
            f.write(f"{time.monotonic() - t0:.3f},{tag['torque']},{tag['phase']},{m.goal[5]:.4f},{m.position_raw[5]:.4f},"
                    f"{m.velocity[5]:.4f},{cur:.4f},{m.duty[5]:.4f}\n")
        from rcl_interfaces.srv import GetParameters
        sub = self.create_subscription(ArmServoState, "/arm/servo", on_servo, 50)
        cli = self.create_client(SetParameters, "/arm_driver/set_parameters")
        get = self.create_client(GetParameters, "/arm_driver/get_parameters")
        cli.wait_for_service(timeout_sec=5.0)
        get.wait_for_service(timeout_sec=5.0)
        fut = get.call_async(GetParameters.Request(names=["grip_torque"]))
        self.wait(lambda: fut.done(), 3.0, "grip_torque read")
        was = fut.result().values[0].integer_value if fut.done() and fut.result().values else 500

        def set_torque(tq: int):
            req = SetParameters.Request()
            req.parameters = [Parameter(name="grip_torque", value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=int(tq)))]
            ft = cli.call_async(req)
            self.wait(lambda: ft.done(), 3.0, "grip_torque set")

        def jaw(deg: float, phase: str, wait: float):
            tag["phase"] = phase
            self.send(verb="goto", joints=[None] * 5 + [deg], speed=0.3)
            self.wait(lambda: False, wait, "")
        try:
            for tq in torques:
                set_torque(tq)
                tag["torque"] = tq
                print(f"  grip_torque {tq}")
                for k in range(cycles):
                    jaw(open_deg, "open", hold)
                    jaw(close_deg, "close", hold)
        finally:
            set_torque(was)                                   # the driver's own again
            self.destroy_subscription(sub)
            f.close()
        print(f"  grip_torque back to {was}")
        return path

    def jaw_test(self, wait_s: float, n: int = 1) -> list:
        """The grip detector live (omni_arm.jaw_grip with <state>/jaw_cal.json): open the jaw, wait_s for a hand to put
        something between the fingers (or nothing), close to -10 deg, report contact. n times."""
        import math
        from omni_interfaces.msg import ArmServoState
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_arm"))
        from omni_arm.jaw_grip import JawCal, JawGrip
        cal = JawCal.load(STATE / "jaw_cal.json")
        if cal is None:
            print(f"  no {STATE / 'jaw_cal.json'}: run arm-pen jaw first")
            return []
        g = JawGrip(cal)
        live = {"on": False, "q": None, "a": None}

        def on_servo(m):
            if len(m.current) >= 6:
                live["q"], live["a"] = m.position_raw[5], m.current[5]
                if live["on"]:
                    g.update(m.position_raw[5], m.current[5])
        sub = self.create_subscription(ArmServoState, "/arm/servo", on_servo, 50)
        out = []
        try:
            for k in range(n):
                self.send(verb="goto", joints=[None] * 5 + [60.0], speed=0.3)
                print(f"  {k + 1}/{n}: jaw open: {wait_s:.0f} s to put something between the fingers (or not)")
                self.wait(lambda: False, wait_s, "")
                g.reset()
                live["on"] = True
                self.send(verb="goto", joints=[None] * 5 + [-10.0], speed=0.3)
                self.wait(lambda: False, 2.5, "")
                live["on"] = False
                q, a = live["q"], live["a"]
                hold = g.holding(q, a) if q is not None else False
                r = dict(contact=g.contact(), contact_deg=None if g.contact_q is None else round(math.degrees(g.contact_q), 1),
                         jaw_deg=None if q is None else round(math.degrees(q), 1),
                         mA=None if a is None else round(1000 * a), holding=hold)
                print(f"  {'SOMETHING IN THE GRIPPER' if r['contact'] or hold else 'empty'}: contact at "
                      f"{r['contact_deg']} deg, now jaw {r['jaw_deg']} deg, {r['mA']} mA (closed {math.degrees(cal.closed):.1f} "
                      f"deg, threshold {1000 * cal.threshold_a:.0f} mA)")
                out.append(r)
            self.send(verb="goto", joints=[None] * 5 + [60.0], speed=0.3)   # let go of it
        finally:
            self.destroy_subscription(sub)
        return out

    # -- the other joints' load model, unattended (Dec 6): holds and sweeps, then the driver's contact detector -------
    def load_cal(self, quick: bool, timeout: float = 1200.0, attended: bool = False, resume: bool = False) -> dict | None:
        """arm_node's cal_load, free (omni_calib arm_load.plan free): the arm alone at holds and constant-speed sweeps
        inside PEN_BOX (the stand's clamp is behind the arm), the fit, and a passed fit applied to the driver
        (<state>/arm_load_model.json: its strain detector and reflex then use it). attended: the whole procedure in
        the same box (two weights, the ruler's heights, a luggage-scale pull): each prompt here, your answer typed."""
        if (self.state or {}).get("cal"):
            print("  a calibration runs already: attaching to it", flush=True)
        else:
            self.send(verb="cal_load", free=not attended, quick=quick, box=PEN_BOX, **({"resume": "last"} if resume else {}))
        # the plan takes a while: the weighted poses come from ~2000 IK tries (1-2 min on the PC)
        if not self.wait(lambda: (self.state or {}).get("cal"), 240.0, "calibration start"):
            return None
        last, asked = None, None
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end and (self.state or {}).get("cal"):
            rclpy.spin_once(self, timeout_sec=0.2)
            c = (self.state or {}).get("cal") or {}
            p = c.get("prompt")
            if p and (c.get("step"), p.get("key")) != asked:
                asked = (c.get("step"), p.get("key"))
                unit = p.get("unit")
                print(f"\n  >> {p['text']}", flush=True)
                while True:
                    a = input(f"     {'enter ' + unit if unit else 'Enter to continue'} (c: cancel): ").strip()
                    if a.lower() == "c":
                        self.send(verb="cal_cancel")
                        break
                    if unit:
                        try:
                            float(a)
                        except ValueError:
                            print("     a number, please")
                            continue
                    self.send(verb="cal_input", value=float(a) if unit else True)
                    break
                continue
            if c and (c.get("step"), c.get("phase")) != last and c.get("phase") in ("start", "sweep"):
                last = (c.get("step"), c.get("phase"))
                print(f"  step {c['step']}/{c['steps']} {c.get('op')} ({c.get('records')} records)", flush=True)
        if (self.state or {}).get("cal"):
            self.send(verb="cal_cancel")
            print("  timed out: cancelled")
            return None
        r = (self.state or {}).get("cal_last")
        print(f"  {json.dumps(r, indent=1)}")
        return r

    def contact(self, moves: bool, seconds: float) -> dict:
        """The driver's contact detector on /arm/servo (its load model: <state>/arm_load_model.json). moves: a tour of
        CONTACT_TOUR (no one touching): each joint's peak filtered outside torque against its threshold (still or
        moving), and any strained cycle (a false contact). Otherwise a live watch for `seconds`: push or hold the arm
        and each joint that goes strained is printed with its torque."""
        from omni_interfaces.msg import ArmServoState
        thr = [[0.45, 0.9] for _ in range(5)]
        try:
            js = json.loads((STATE / "arm_load_model.json").read_text())
            thr = [[j["thr"], j["thr_move"]] for j in js["joints"].values()][:5]
            print(f"  load model: {js.get('source')}{', current model' if js.get('use_current') else ''}")
        except (OSError, ValueError, KeyError):
            print("  no arm_load_model.json: the nominal model's thresholds")
        peak = [[0.0, 0.0] for _ in range(5)]           # |filtered| still, moving
        hits = [0] * 5
        was = [False] * 5
        n = [0]

        def on_servo(m):
            if len(m.filtered) < 5:
                return
            n[0] += 1
            for j in range(5):
                mv = abs(m.goal_velocity[j]) > 0.02
                peak[j][mv] = max(peak[j][mv], abs(m.filtered[j]))
                s = bool(m.strained[j])
                if s:
                    hits[j] += 1
                if s and not was[j]:
                    print(f"    CONTACT joint {j + 1}: outside {m.external[j]:+.2f} N m (filtered {m.filtered[j]:+.2f}, "
                          f"{'moving' if mv else 'still'}), tool force {[round(v, 1) for v in m.tool_force]} N",
                          flush=True)
                was[j] = s
        sub = self.create_subscription(ArmServoState, "/arm/servo", on_servo, 50)
        try:
            if moves:
                for k, q in enumerate(CONTACT_TOUR + [CONTACT_TOUR[0]]):
                    print(f"  move {k + 1}: {q}", flush=True)
                    self.send(verb="goto", joints=q + [None], speed=0.5)   # the load cal's sweep (the tidy's speed before Dec 8)
                    self.wait(lambda: False, 4.0, "")
            else:
                print(f"  watching {seconds:.0f} s: push the arm", flush=True)
                self.wait(lambda: False, seconds, "")
        finally:
            self.destroy_subscription(sub)
        names = ["pan", "lift", "elbow", "flex", "roll"]
        for j in range(5):
            print(f"  {names[j]:<6} peak still {peak[j][0]:.3f} / thr {thr[j][0]:.3f}   moving {peak[j][1]:.3f} / "
                  f"thr_move {thr[j][1]:.3f}   strained cycles {hits[j]}")
        return dict(peak=peak, thr=thr, hits=hits, cycles=n[0])

    # -- the arm against the D435 with the tag cube (Dec 6; tagcal.py, omni_calib item 9) -------------------------------
    def servo_watch(self):
        """Subscribe /arm/servo; returns (live dict, subscription): live["raw"] position_raw, ["vel"], ["goal"]."""
        from omni_interfaces.msg import ArmServoState
        live = {"raw": None, "vel": None, "goal": None, "hist": []}

        def on(m):
            if len(m.position_raw) >= 6:
                live["raw"], live["vel"], live["goal"] = list(m.position_raw), list(m.velocity), list(m.goal)
                live["hist"].append((time.monotonic(), list(m.position_raw)))
                if len(live["hist"]) > 100:
                    del live["hist"][:50]
        return live, self.create_subscription(ArmServoState, "/arm/servo", on, 50)

    def set_grip_torque(self, tq: int | None) -> int | None:
        """arm_driver's grip_torque (0.1 %): set it, return what it was (None: unchanged / unknown)."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import GetParameters, SetParameters
        get = self.create_client(GetParameters, "/arm_driver/get_parameters")
        cli = self.create_client(SetParameters, "/arm_driver/set_parameters")
        if not (get.wait_for_service(timeout_sec=5.0) and cli.wait_for_service(timeout_sec=5.0)):
            print("  arm_driver's parameters: no service")
            return None
        fut = get.call_async(GetParameters.Request(names=["grip_torque"]))
        self.wait(lambda: fut.done(), 3.0, "grip_torque read")
        was = fut.result().values[0].integer_value if fut.done() and fut.result().values else None
        if tq is not None:
            req = SetParameters.Request()
            req.parameters = [Parameter(name="grip_torque", value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=int(tq)))]
            ft = cli.call_async(req)
            self.wait(lambda: ft.done(), 3.0, "grip_torque set")
        return was

    def _pen_kin(self):
        """omni_arm's kinematics of the pen config as it is now (reread when it changes)."""
        p = Path(__file__).resolve().parent / "robot_arm_pen.json"
        m = p.stat().st_mtime
        if getattr(self, "_kin_m", None) != m:
            sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_arm"))
            from omni_arm.kinematics import ArmConfig, ArmKinematics
            self._kin, self._kin_m = ArmKinematics(ArmConfig(p)), m
        return self._kin

    def servo_rad(self, q_true):
        """What the servos are sent for true joint angles (rad, 5): the config's joint correction undone, as arm_brain
        does (omni_arm to_servo; the same angles without one). Dec 8."""
        import numpy as np
        return list(self._pen_kin().to_servo(np.r_[np.asarray(q_true, float)[:5], 0.0])[:5])

    def true_rad(self, q_servo):
        import numpy as np
        return list(self._pen_kin().to_true(np.r_[np.asarray(q_servo, float)[:5], 0.0])[:5])

    def goto_settled(self, live, q_deg, jaw_deg=None, speed=0.3, timeout=12.0, settle=0.5) -> bool:
        """goto (deg; jaw None = keep) and wait until the goal holds there and the joints are still: every |velocity|
        under 0.02 rad/s and position_raw within 0.05 deg over `settle` s. False: the goal never got there (refused)
        or the arm never settled."""
        import math
        self.send(verb="goto", joints=[float(v) for v in q_deg] + [jaw_deg], speed=speed)
        want = self.servo_rad([math.radians(v) for v in q_deg])   # /arm/servo's goal: servo angles (Dec 8)
        t_end = time.monotonic() + timeout
        t_goal = None
        while time.monotonic() < t_end:
            rclpy.spin_once(self, timeout_sec=0.05)
            g = live["goal"]
            if g is None:
                continue
            if t_goal is None and max(abs(a - b) for a, b in zip(g[:5], want)) < math.radians(0.3):
                t_goal = time.monotonic()
            if t_goal is None:
                continue
            h = [p for t, p in live["hist"] if t > time.monotonic() - settle]
            if time.monotonic() - t_goal > settle and len(h) >= 5 and live["vel"] is not None and \
                    max(abs(v) for v in live["vel"][:5]) < 0.02 and \
                    max(max(p[j] for p in h) - min(p[j] for p in h) for j in range(5)) < math.radians(0.05):
                return True
        return False

    def snapshot(self, frames: int = 3, port: int = 5773) -> tuple[dict | None, list]:
        """The D435's raw colour from d435_bridge.py's snapshot port: (info, [h x w x 3 bytes]) or (None, [])."""
        import socket
        try:
            s = socket.create_connection(("127.0.0.1", port), timeout=5.0)
        except OSError as e:
            print(f"  no D435 snapshot port {port} ({e}): restart the D435 bridge (arm_pen.cmd) to get it")
            return None, []
        try:
            s.settimeout(10.0)
            s.sendall((json.dumps({"frames": frames, "timeout": 5.0}) + "\n").encode())
            buf = b""
            while not buf.endswith(b"\n"):
                ch = s.recv(1)
                if not ch:
                    break
                buf += ch
            info = json.loads(buf or b"{}")
            if info.get("error"):
                print(f"  snapshot: {info['error']}")
                return None, []
            n = int(info["shape"][0]) * int(info["shape"][1]) * 3
            out = []
            for _ in range(int(info["n"])):
                b = bytearray()
                while len(b) < n:
                    c = s.recv(min(1 << 20, n - len(b)))
                    if not c:
                        raise OSError("snapshot cut short")
                    b.extend(c)
                out.append(bytes(b))
            return info, out
        finally:
            s.close()

    def tagcheck(self, roll_deg: float | None = None) -> dict | None:
        """Before tagcal: the tags the D435 sees now against where the pen's config (the drawing) puts them at the
        joints the encoders read. Big misses mean the camera or the arm sit elsewhere than the config says, and
        tagcal's planned poses (made from the config) may not show the cube. roll_deg: turn only the wrist roll there
        first (the rest held)."""
        import math
        import numpy as np
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_calib"))
        import tagcal as tc
        from omni_calib import arm_calib as ac
        from omni_calib import detect
        from omni_calib.geometry import inv
        from omni_calib.targets import tag_corners
        live, sub = self.servo_watch()
        try:
            if not self.wait(lambda: live["raw"] is not None, 5.0, "/arm/servo"):
                return None
            if roll_deg is not None:
                q_go = [math.degrees(v) for v in self.true_rad((live["goal"] or live["raw"])[:5])]
                if isinstance(roll_deg, str):                  # "a,b,c,d,e" deg, "_" keeps that joint
                    for j, v in enumerate(roll_deg.split(",")[:5]):
                        if v.strip() not in ("", "_"):
                            q_go[j] = float(v)
                else:
                    q_go[4] = roll_deg
                if not self.goto_settled(live, q_go, speed=0.2, timeout=15.0, settle=0.5):
                    print(f"  the roll to {roll_deg} deg was refused or never settled")
                    return None
                self.wait(lambda: False, 0.4, "")
            info, ims = self.snapshot(1)
            if info is None:
                return None
            q = np.array(live["raw"][:5])
        finally:
            self.destroy_subscription(sub)
        raw = tc.with_factory_colour(json.loads((Path(__file__).resolve().parent / "robot_arm_pen.json").read_text()),
                                     info)
        cam = tc.camera_from_info(info)
        block0, tags = tc.load_cube()
        T0 = ac.frame_pose(raw, "d435_color_optical_frame")
        M = inv(T0) @ ac.ArmChain(raw["arm"]["chain"]).fk(q) @ block0
        rgb = np.frombuffer(ims[0], np.uint8).reshape(info["shape"])
        gray = (0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]).astype(np.uint8)
        seen = {int(i): c for i, c, m in detect.apriltags(gray, "tag36h11") if int(i) in tags}
        print(f"  joints (encoders) {np.degrees(q).round(1).tolist()} deg")
        out = {}
        for i, (Tt, s) in tags.items():
            Mt = M @ Tt
            P = tag_corners(s) @ Mt[:3, :3].T + Mt[:3, 3]
            uv = cam.project(P)
            facing = float(Mt[:3, 2] @ (-Mt[:3, 3] / np.linalg.norm(Mt[:3, 3])))
            pred = uv.mean(0) if np.all(np.isfinite(uv)) else None
            line = f"  tag {i}: predicted " + (f"({pred[0]:.0f}, {pred[1]:.0f}) px, range {np.linalg.norm(Mt[:3, 3]):.3f}"
                                               f" m, facing {math.degrees(math.acos(max(-1, min(1, facing)))):.0f} deg"
                                               if pred is not None else "behind the camera")
            if i in seen:
                c = np.asarray(seen[i], float)
                line += f"; seen at ({c.mean(0)[0]:.0f}, {c.mean(0)[1]:.0f})"
                if pred is not None:
                    e = float(np.linalg.norm(c.mean(0) - pred))
                    line += f": {e:.0f} px off"
                    out[i] = e
            else:
                line += "; not seen"
            print(line)
        if not out:
            print("  no tag both seen and predicted: the camera or the arm isn't where the config says")
        else:
            print(f"  worst miss {max(out.values()):.0f} px (the drawing is ~2-3 cm off: tens of px are normal at "
                  f"this range; hundreds mean the mount differs from the config)")
        rec = dict(miss_px=out, seen=sorted(seen), q_deg=np.degrees(q).tolist(), q_rad=q.tolist(),
                   corners={str(i): np.asarray(c, float).tolist() for i, c in seen.items()}, colour=info)
        OUT.mkdir(parents=True, exist_ok=True)
        p = OUT / f"tagcheck_{time.strftime('%Y%m%d_%H%M%S')}.json"
        p.write_text(json.dumps(rec, indent=1))
        write_png(OUT / f"{p.stem}.png", info["shape"][1], info["shape"][0], ims[0])
        print(f"  {p}")
        return rec

    def tagcal(self, n: int, cube_kg: float, solve_after: bool = True, still_s: float = 0.4, frames: int = 3,
               early: bool = False, seed: int = 0, prefix: str = "tagcal", low: bool = False) -> Path | None:
        """tagcal.py's poses with the tag cube clamped by the jaw: each approached from 4 deg below on every joint,
        settled (the encoders), still_s more (the links and the cube: the encoders sit before the gearbox and don't see
        a wobble), position_raw before and after, `frames` raw colour frames (the tags found at once, one PNG kept), to
        ~/omni_data/pen/tagcal_<stamp>/; then tagcal.solve. early: also a 3-frame burst 0.4 s after the encoders
        settled, kept as "tags_early" (the vibration test: early against late corners). low (Dec 8): a third of the
        poses at the floor grasps and below the old floor (tagcal.low_config swapped in for the run, then put back)."""
        import math
        import shutil
        import numpy as np
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_calib"))
        import tagcal as tc
        from omni_calib import detect
        info, _ = self.snapshot(1)
        if info is None:
            return None
        print(f"  colour {info['w']}x{info['h']} fx {info['fx']:.1f}, {info['model']} {info['coeffs']}", flush=True)
        cfg_path = Path(__file__).resolve().parent / "robot_arm_pen.json"
        raw = json.loads(cfg_path.read_text())
        d = OUT / f"{prefix}_{time.strftime('%Y%m%d_%H%M%S')}"
        d.mkdir(parents=True, exist_ok=True)
        shutil.copy(cfg_path, d / "config.json")
        shutil.copy(tc.CUBE, d / "tag_cube_geometry.json")
        orig = cfg_path.read_text()
        raw_plan = tc.low_config(raw) if low else raw
        print("  planning" + (" (low: the floor at %.2f m)" % tc.LOW_FLOOR_Z if low else "") + " ...", flush=True)
        poses, st = tc.plan(tc.with_factory_colour(raw_plan, info), tc.camera_from_info(info), n, seed=seed,
                            **(dict(floor_z=tc.LOW_FLOOR_Z, low_n=n // 3) if low else {}))
        print(f"  plan: {st}", flush=True)
        armed = [low]

        def put_back():                                        # first, and at any exit: no ROS needed for it
            if armed[0] and cfg_path.read_text() != orig:
                cfg_path.write_text(orig)
                print("  the pen's own config back (robot_arm_pen.json)", flush=True)
            armed[0] = False                                   # once: at exit it once undid the install after it
        if low:
            import atexit
            atexit.register(put_back)
            cfg_path.write_text(json.dumps(raw_plan, indent=2) + "\n")
            if not self.restart_stack("the low run's floor"):
                cfg_path.write_text(orig)
                self.restart_stack("the pen's own floor back")
                return None
        (d / "session.json").write_text(json.dumps(dict(colour=info, cube_kg=cube_kg, poses=poses, plan=st,
                                                        box=tc.TAGCAL_BOX, started=time.strftime("%Y-%m-%d %H:%M:%S"),
                                                        approach_deg=tc.APPROACH_DEG), indent=1))
        ids = {int(i) for i in json.loads(tc.CUBE.read_text())["tags"]}
        live, sub = self.servo_watch()
        was_tq = self.set_grip_torque(300)
        high = [math.degrees(v) for v in raw["poses"]["high"][:5]]
        ok_n = 0
        try:
            # the jaw closes on the cube (goal past where it meets it); closed on nothing means no cube
            self.send(verb="goto", joints=[None] * 5 + [tc.JAW_CLOSE_DEG], speed=0.3)
            self.wait(lambda: False, 2.5, "")
            jaw = math.degrees(live["raw"][5]) if live["raw"] else None
            print(f"  jaw closed at {jaw:.1f} deg", flush=True)
            if jaw is None or jaw < 0.0:
                print("  the jaw closed on nothing (the cube meets it at ~+2 deg): put the cube on, then rerun")
                return None
            for k, q in enumerate(poses):
                pre = [v - tc.APPROACH_DEG for v in q]
                ev0 = self.seen_ev
                if not self.goto_settled(live, pre, speed=0.3, settle=0.2):
                    strained = any("strained" in str(e.get("text", e)) for e in (self.state or {}).get("events", [])
                                   if e.get("n", 0) > ev0)
                    print(f"  pose {k}: the approach was refused or never settled"
                          f"{' (strained: remembered in ' + tc.AVOID.name + ')' if strained else ''}: skipped", flush=True)
                    if strained:
                        av = tc.avoid_list()
                        av.append([round(float(v), 1) for v in q])
                        tc.AVOID.write_text(json.dumps(av, indent=1) + chr(10))
                    continue
                if not self.goto_settled(live, q, speed=0.15, settle=0.6):
                    print(f"  pose {k}: refused or never settled: skipped", flush=True)
                    continue
                t_settled = time.monotonic()

                def burst(ims_, info_):
                    out_ = {}
                    for im in ims_:
                        rgb = np.frombuffer(im, np.uint8).reshape(info_["shape"])
                        gray = (0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]).astype(np.uint8)
                        for i, c, m in detect.apriltags(gray, "tag36h11"):
                            if i in ids:
                                out_.setdefault(str(i), []).append(dict(corners=c.tolist(), margin=m))
                    return out_
                tags_early, t_early = None, None
                if early:
                    self.wait(lambda: False, 0.4, "")
                    t_early = time.monotonic() - t_settled
                    info_e, ims_e = self.snapshot(3)
                    tags_early = burst(ims_e, info_e) if ims_e else {}
                self.wait(lambda: False, max(0.0, still_s - (time.monotonic() - t_settled)), "")
                t_late = time.monotonic() - t_settled
                h0 = [p for t, p in live["hist"][-15:]]
                info_k, ims = self.snapshot(frames)
                h1 = [p for t, p in live["hist"][-15:]]
                if not ims:
                    print(f"  pose {k}: no frames", flush=True)
                    continue
                q0, q1 = np.mean(h0, 0), np.mean(h1, 0)
                tags_k = burst(ims, info_k)
                name = f"pose_{k:03d}"
                write_png(d / f"{name}.png", info_k["shape"][1], info_k["shape"][0], ims[0])
                # Dec 8: the depth of the same still pose (the cube's faces): tagcal_depth.py checks the depth
                # against the colour's tags on the same cube at the same moment, no arm model in between
                depth, Kd = self.depth_frames(t_settled)
                if depth is not None:
                    np.savez_compressed(d / f"{name}_depth.npz", depth=depth.astype(np.float32), K=np.array(Kd))
                rec = dict(q_cmd_deg=q, q_raw=((q0 + q1) / 2).tolist(), q_raw_before=q0.tolist(),
                           q_raw_after=q1.tolist(), moved_deg=float(np.degrees(np.abs(q1 - q0)[:5]).max()),
                           frames=[f"{name}.png"], n_frames=len(ims), tags=tags_k, t=time.time(),
                           t_after_settle_s=t_late, tags_early=tags_early, t_early_s=t_early,
                           depth=f"{name}_depth.npz" if depth is not None else None)
                (d / f"{name}.json").write_text(json.dumps(rec))
                ok_n += 1
                seen = ", ".join(f"{i} x{len(v)}" for i, v in tags_k.items()) or "none"
                print(f"  pose {k + 1}/{len(poses)}: tags {seen}; moved {rec['moved_deg']:.3f} deg", flush=True)
        finally:
            put_back()                                         # Dec 8: an interrupt once left the low copy in place
            try:
                self.goto_settled(live, high, speed=0.3, timeout=15.0)
                if was_tq is not None:
                    self.set_grip_torque(was_tq)
                self.destroy_subscription(sub)
                if low:
                    self.restart_stack("the pen's own floor back")
            except Exception as e:                             # ROS already shut down (Ctrl-C)
                print(f"  cleanup cut short ({type(e).__name__}): restart the robot step if the floor was low",
                      flush=True)
        print(f"  {ok_n} poses recorded in {d}; the arm at its high pose, the jaw still on the cube", flush=True)
        if solve_after and ok_n >= 15:
            self.tagcal_install(d, cube_kg)
        return d

    def tagcal_install(self, d: Path, cube_kg: float | None = None, force: bool = False) -> bool:
        """tagcal.solve on a session; a pass (or force) installs it (Dec 8: Fernando, use the latest values): the
        session's robot_arm_pen_cal.json becomes robot_arm_pen.json (the old one kept in the session as
        before_robot_arm_pen.json; the floor stays the session's) and the stack restarts on it."""
        import shutil
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import tagcal as tc
        r = tc.solve(d, write=force, cube_kg=cube_kg)
        if not (r["passed"] or force):
            print("  not installed: not passed (arm-pen calinstall DIR --apply installs it anyway)")
            return False
        pen = Path(__file__).resolve().parent / "robot_arm_pen.json"
        if not (d / "before_robot_arm_pen.json").exists():           # a reinstall keeps the first one
            shutil.copy(pen, d / "before_robot_arm_pen.json")
        shutil.copy(d / "robot_arm_pen_cal.json", pen)
        print(f"  installed: {pen} (the old one: {d / 'before_robot_arm_pen.json'})", flush=True)
        if not self.restart_stack("the new calibration"):
            print("  the stack didn't report the arm back within the restart's wait: check the console (8090)")
        return True

    # -- the gripper as the depth sees it (Dec 7): the depth camera's pose from the hand in its own frames -----------------
    # the tool poses (x, y, z m, pitch, roll deg) over the plate, the fingertips 3 cm or more above it. The camera sees
    # nothing above its own height (30 deg down, a 29 deg half field), so only the fingers' lower part is in view: the
    # rolls and pitches give it different faces to fit. gripcal keeps those with enough of the hand in view, beyond the
    # D435's near limit, and the hand 8 cm or more from the camera
    GRIPCAL_TOOL = [(x, y, z, p, r) for p, r, zs in ((90, 0, (0.045, 0.065)), (90, 35, (0.05,)), (90, -35, (0.05,)),
                                                      (60, 0, (0.05,)))
                    for x in (0.37, 0.40, 0.43) for y in (-0.06, 0.0, 0.06) for z in zs]
    NEAR_M = 0.11             # m: the D435's depth begins about here (nearer: no depth, so no model either)
    # PEN_BOX with the lift free forward to 70 deg (over the plate, where picks go; the clamp is behind the arm)
    GRIPCAL_BOX = [[-35, 35], [-45, 70], [-70, 85], [-85, 85], [-90, 90]]

    def depth_frames(self, after: float, n: int = 3, timeout: float = 5.0):
        """n depth frames (m, H x W) that arrived after `after` (monotonic), their per-pixel median (0 where any
        frame had none), and K (fx, fy, cx, cy)."""
        import numpy as np
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo
        got, info = [], {}

        def on(m):
            if time.monotonic() > after and len(got) < n:
                got.append(np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).astype(float) / 1000.0)
        s1 = self.create_subscription(Image, "/d435/depth/image_rect_raw", on, qos_profile_sensor_data)
        s2 = self.create_subscription(CameraInfo, "/d435/depth/camera_info", lambda m: info.__setitem__("k", m.k),
                                      qos_profile_sensor_data)
        try:
            if not self.wait(lambda: len(got) >= n and "k" in info, timeout, "depth frames"):
                return None, None
        finally:
            self.destroy_subscription(s1)
            self.destroy_subscription(s2)
        D = np.stack(got)
        z = np.median(D, 0)
        z[np.any(D <= 0, 0)] = 0.0
        k = info["k"]
        return z, (k[0], k[4], k[2], k[5])

    def gripcal(self, apply: bool, jaw_deg: float = 25.0, speed: float = 0.3, cube: bool = False) -> dict | None:
        """cube: the tag cube on the fixed finger, clamped by the jaw, is what the depth fits; without it (the usual
        run), the hand's own parts: the D435 sees the white fingers.
        The hand at GRIPCAL_TOOL's tool poses (planned, checked, inside PEN_BOX), at each 3 depth frames and the
        joints (/arm/joint_states: the true angles arm_node plans with); then omni_arm.grip_fit: the depth camera's pose
        that puts the hand it sees on the arm's model. Saved to ~/omni_data/pen/gripcal_<stamp>/ (each pose's depth and
        joints: grip_fit can be rerun on them). apply: the corrected camera into robot_arm_pen.json and
        robot_arm_cal.json (the old ones kept beside them), then the stack restarted."""
        import math
        import shutil
        import numpy as np
        from sensor_msgs.msg import JointState
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_arm"))
        from omni_arm import grip_fit as gf
        from omni_arm.kinematics import ArmConfig, ArmKinematics
        from omni_arm.pick import TidyTask
        here = Path(__file__).resolve().parent
        cfg_path = here / "robot_arm_pen.json"
        kin = ArmKinematics(ArmConfig(cfg_path))
        T_cam = TidyTask(kin).T_base_cam
        mesh = gf.load_mesh(here.parents[1] / "ros" / "src" / "omni_console" / "web" / "models" / "so101.json")
        if cube:
            sys.path.insert(0, str(here))
            import tagcal as tc
            block0, _ = tc.load_cube()                     # the design's (tagcal moved it 0.2 mm, 0.4 deg: Dec 7)
            box = gf.cube_points()

            def model(q):
                return gf.to_base(box, kin.fk(q)["arm_gripper"] @ block0)
        else:
            def model(q):
                return gf.model_points(mesh, kin.fk(q))
        d = OUT / f"gripcal_{time.strftime('%Y%m%d_%H%M%S')}"
        d.mkdir(parents=True, exist_ok=True)
        shutil.copy(cfg_path, d / "config.json")
        js = {"q": None}
        sub_js = self.create_subscription(JointState, "/arm/joint_states", lambda m: js.__setitem__(
            "q", dict(zip(m.name, m.position))), 10)
        live, sub = self.servo_watch()
        qs = []
        seed = np.r_[np.zeros(5), math.radians(jaw_deg)]
        cam = kin.cfg.cameras[0]
        th = math.tan(math.radians(cam["fovy_deg"]) / 2)
        tw = th * cam["width"] / cam["height"]
        Ti = np.linalg.inv(T_cam)
        for x, y, z, p, r in self.GRIPCAL_TOOL:
            q = kin.ik_pose([x, y, z], math.radians(p), math.radians(r), seed=seed)
            if q is None:
                continue
            q = np.asarray(q, float)
            q[5] = math.radians(jaw_deg)
            deg = np.degrees(q[:5])
            if not (kin.clear(q)[0] and all(lo <= v <= hi for v, (lo, hi) in zip(deg, self.GRIPCAL_BOX))):
                continue
            H = gf.to_base(gf.model_points(mesh, kin.fk(q)), Ti)          # the hand in the camera's frame
            V = gf.to_base(gf.visible(model(q), T_cam), Ti)
            seen = (V[:, 2] > 0.13) & (np.abs(V[:, 0] / V[:, 2]) < 0.95 * tw) & (np.abs(V[:, 1] / V[:, 2]) < 0.95 * th)
            if seen.sum() >= (150 if cube else 1500) and np.linalg.norm(H, axis=1).min() > 0.08:
                qs.append(((x, y, z, p, r), deg.tolist()))
        print(f"  {len(qs)} of {len(self.GRIPCAL_TOOL)} poses reachable, clear and inside the box; "
              + ("the tag cube" if cube else f"the jaw open {jaw_deg:.0f} deg"), flush=True)
        samples, rows = [], []
        high = [math.degrees(v) for v in kin.cfg.raw["poses"]["high"][:5]]
        was_tq = None
        if cube:                                           # the jaw clamps the cube (tagcal's), or there is none
            was_tq = self.set_grip_torque(300)
            self.send(verb="goto", joints=[None] * 5 + [tc.JAW_CLOSE_DEG], speed=0.3)
            self.wait(lambda: False, 2.5, "")
            jaw = math.degrees(live["raw"][5]) if live["raw"] else None
            if jaw is None or jaw < 0.0:
                print(f"  the jaw closed at {jaw} deg: no cube in it (it meets the cube at ~+2 deg). Put it on, rerun")
                if was_tq is not None:
                    self.set_grip_torque(was_tq)
                self.destroy_subscription(sub)
                self.destroy_subscription(sub_js)
                return None
            jaw_deg = None                                 # keep it clamped
        try:
            for k, (tool, deg) in enumerate(qs):
                if not self.goto_settled(live, deg, jaw_deg=jaw_deg, speed=speed, timeout=15.0, settle=0.5):
                    print(f"  pose {k + 1}: refused or never settled: skipped", flush=True)
                    continue
                t0 = time.monotonic() + 0.3
                self.wait(lambda: False, 0.3, "")
                depth, K = self.depth_frames(t0)
                self.wait(lambda: js["q"] is not None, 2.0, "/arm/joint_states")
                if depth is None or js["q"] is None:
                    print(f"  pose {k + 1}: no depth or joints: skipped", flush=True)
                    continue
                q = np.array([js["q"].get(n, 0.0) for n in kin.cfg.joints])
                M = model(q)
                P = gf.depth_points(depth, K)
                np.savez_compressed(d / f"pose_{k:02d}.npz", depth=depth.astype(np.float32), K=np.array(K), q=q,
                                    tool=np.array(tool))
                view = (K, depth.shape[1], depth.shape[0], self.NEAR_M)
                one = gf.fit([(P, M)], T_cam, rotation=False, view=view)
                seen = one["poses"][0]["seen_mm"] if one.get("ok") else None
                rows.append(dict(pose=k, tool=tool, q_deg=np.degrees(q).round(2).tolist(), seen_mm=seen,
                                 n=one["poses"][0]["n"] if one.get("ok") else 0))
                samples.append((P, M))
                print(f"  pose {k + 1}/{len(qs)} tool ({tool[0]:.2f}, {tool[1]:+.2f}, {tool[2]:.3f}) pitch {tool[3]} "
                      f"roll {tool[4]}: "
                      + (f"the hand seen {seen} mm from the model ({one['poses'][0]['n']} points)" if seen else
                         f"hand not seen ({one.get('why')})"), flush=True)
        finally:
            self.goto_settled(live, high, speed=speed, timeout=15.0)
            if was_tq is not None:
                self.set_grip_torque(was_tq)
            self.destroy_subscription(sub)
            self.destroy_subscription(sub_js)
        if len(samples) < 4:
            print(f"  only {len(samples)} poses: no fit")
            return None
        res = gf.fit(samples, T_cam, rotation=True, view=view)
        tr = gf.fit(samples, T_cam, rotation=False, view=view)
        seen = np.array([r["seen_mm"] for r in rows if r["seen_mm"]])
        print(f"  each pose alone, the hand seen from the model (mm, base_link x y z): mean {seen.mean(0).round(1).tolist()}"
              f", spread (sd) {seen.std(0).round(1).tolist()}")
        print(f"  shift only: {gf.describe(tr)}")
        print(f"  shift and turn: {gf.describe(res)}")
        out = dict(rows=rows, fit=res, fit_shift=tr, T_base_cam=T_cam.tolist(), applied=False)
        if apply and res.get("ok") and res["after_mm"] is not None and res["after_mm"] < 3.0:
            note = f"gripcal {d.name}: the hand in the depth"
            for name in ("robot_arm_pen.json", "robot_arm_cal.json"):
                p = here / name
                if p.exists():
                    shutil.copy(p, d / f"before_{name}")
                    p.write_text(json.dumps(gf.apply_camera(json.loads(p.read_text()), res["D_base"], note=note),
                                            indent=1) + "\n")
                    print(f"  {name}: the camera moved (the old one: {d / ('before_' + name)})")
            out["applied"] = True
            self.restart_stack("the corrected camera")
        elif apply:
            print("  not applied: the fit isn't good enough (after_mm >= 3)")
        (d / "result.json").write_text(json.dumps(out, indent=1))
        print(f"  {d / 'result.json'}")
        return out

    # -- the touch target (Dec 8; cal_target/, target_cal.py): camera and arm on one printed thing ----------------------
    def target_look(self, d: Path, name: str, ids: set) -> dict | None:
        """The arm out of view (its high pose, already there): 3 colour frames (the target's tags, each corner the
        frames' median) and 3 depth frames, saved as <name>.png / <name>_depth.npz. {tags, depth, png}."""
        import numpy as np
        from omni_calib import detect
        t0 = time.monotonic()
        info, ims = self.snapshot(3)
        if not ims:
            return None
        seen = {}
        for im in ims:
            rgb = np.frombuffer(im, np.uint8).reshape(info["shape"])
            gray = (0.299 * rgb[..., 0] + 0.587 * rgb[..., 1] + 0.114 * rgb[..., 2]).astype(np.uint8)
            for i, c, m in detect.apriltags(gray, "tag36h11"):
                if i in ids:
                    seen.setdefault(str(i), []).append(np.asarray(c, float))
        tags = {i: np.median(np.stack(v), 0).tolist() for i, v in seen.items() if len(v) >= 2}
        write_png(d / f"{name}.png", info["shape"][1], info["shape"][0], ims[0])
        depth, K = self.depth_frames(t0)
        if depth is not None:
            np.savez_compressed(d / f"{name}_depth.npz", depth=depth.astype(np.float32), K=np.array(K))
        return dict(tags=tags, depth=f"{name}_depth.npz" if depth is not None else None, png=f"{name}.png",
                    colour=info)

    def target(self, what: str, apply: bool = False) -> int:
        """arm-pen target new | place | solve [--apply]. new: a session (~/omni_data/pen/target_<stamp>/, the pen's
        config and the target's geometry copied). place (in the latest session): the target where it lies now; the arm
        to its high pose, a look; then the torque off (you hold the arm), and for each post you seat the fixed
        fingertip in its socket, hold it still and press Enter (s: skip); Enter again turns the torque back on where it
        is (Hold), the arm goes high and looks again (the target must not have moved: the two looks are compared).
        Three or more places across the floor ahead, turned differently. solve: target_cal.py (the report; --apply
        writes the camera into robot_arm_pen.json and robot_arm_cal.json and restarts the stack)."""
        import math
        import shutil
        import numpy as np
        from sensor_msgs.msg import JointState
        here = Path(__file__).resolve().parent
        sys.path.insert(0, str(here))
        sys.path.insert(0, str(here.parents[1] / "ros" / "src" / "omni_calib"))
        sys.path.insert(0, str(here.parents[1] / "ros" / "src" / "omni_arm"))
        import target_cal as tcal
        if what == "new" or not sorted(OUT.glob("target_*/session.json")):
            d = OUT / f"target_{time.strftime('%Y%m%d_%H%M%S')}"
            d.mkdir(parents=True, exist_ok=True)
            shutil.copy(here / "robot_arm_pen.json", d / "config.json")
            shutil.copy(tcal.GEOM, d / "cal_target_geometry.json")
            info, _ = self.snapshot(1)
            (d / "session.json").write_text(json.dumps(dict(colour=info, started=time.strftime("%Y-%m-%d %H:%M:%S")),
                                                       indent=1))
            print(f"  session {d}")
            if what == "new":
                return 0
        d = sorted(OUT.glob("target_*/session.json"))[-1].parent
        if what == "solve":
            r = tcal.analyse(d)
            print(tcal.report(r))
            if apply and r.get("ok"):
                if r["passed"]:
                    r["applied"] = tcal.apply_camera_files(d, np.array(r["D_base"]), f"target_cal {d.name}")
                    print(f"  applied to {r['applied']} (the old ones in {d})")
                    self.restart_stack("the camera from the touch target")
                else:
                    print("  not applied: not passed")
            (d / "result.json").write_text(json.dumps(r, indent=1, default=float))
            return 0 if r.get("ok") else 1
        # place
        from omni_arm.kinematics import ArmConfig, ArmKinematics
        raw = json.loads((d / "config.json").read_text())
        kin = ArmKinematics(ArmConfig(d / "config.json"))
        tgt = tcal.load_target(d / "cal_target_geometry.json")
        import tagcal as tc
        import tagcal_depth as td
        from omni_calib import arm_calib as ac
        from omni_calib.geometry import inv
        sess = json.loads((d / "session.json").read_text())
        cam = tc.camera_from_info(sess["colour"])
        rawc = tc.with_factory_colour(raw, sess["colour"])
        T_base_col = ac.frame_pose(rawc, "d435_color_optical_frame")
        k = len(list(d.glob("place_*.json")))
        name = f"place_{k}"
        live, sub = self.servo_watch()
        js = {"q": None, "t": 0.0, "hist": []}

        def on_js(m):
            q = dict(zip(m.name, m.position))
            js["q"], js["t"] = q, time.monotonic()
            js["hist"].append((js["t"], [q.get(n, 0.0) for n in kin.cfg.joints]))
            del js["hist"][:-60]
        sub_js = self.create_subscription(JointState, "/arm/joint_states", on_js, 10)
        high = [math.degrees(v) for v in raw["poses"]["high"][:5]]
        limp = False

        def where(look):
            """The target in base_link by the colour's tags (the config's camera), or None."""
            seen = {int(i): np.array(c) for i, c in (look or {}).get("tags", {}).items()}
            if not seen:
                return None, None
            Tc, px = td.cube_in_colour(cam, seen, tgt["tags"])
            return T_base_col @ Tc, px
        try:
            if not self.goto_settled(live, high, jaw_deg=30.0, speed=0.3, timeout=15.0):   # the jaw open: clear
                print("  the arm didn't reach its high pose: nothing recorded")
                return 1
            look = self.target_look(d, name, set(tgt["tags"]))
            Tb, px = where(look)
            if Tb is None:
                print(f"  no target tags in view ({d / (name + '.png')}): move it nearer the middle of the view")
                return 1
            print(f"  the target seen by tags {sorted(look['tags'])} ({px:.2f} px): at x {1000 * Tb[0, 3]:.0f} y "
                  f"{1000 * Tb[1, 3]:.0f} mm, its bottom at z {1000 * Tb[2, 3]:+.1f} mm (the config's camera)")
            touches = {}
            input("  Hold the arm (it goes limp), then Enter: torque off ")
            self.send(verb="relax")
            limp = True
            for s, apex in tgt["sockets"].items():
                pred = Tb[:3, :3] @ apex + Tb[:3, 3]
                ans = input(f"  {s}: seat the fixed fingertip in its socket, fingers about straight down, hold still, "
                            f"Enter (s: skip) ").strip().lower()
                if ans.startswith("s"):
                    continue
                t0 = time.monotonic()
                self.wait(lambda: js["t"] > t0 + 0.6, 3.0, "/arm/joint_states")
                h = np.array([q for t, q in js["hist"] if t > t0])
                if len(h) < 3:
                    print("    no joint states: skipped")
                    continue
                spread = float(np.degrees(h[:, :5].max(0) - h[:, :5].min(0)).max())
                q = np.median(h, 0)
                p = tcal.seat_in_base(kin, q, tgt["S_G"])
                G = kin.fk(q)["arm_gripper"]
                tilt = math.degrees(math.acos(min(1.0, abs(G[2, 2]))))
                touches[s] = dict(q=q.tolist(), spread_deg=round(spread, 3), tilt_deg=round(tilt, 1),
                                  raw=list(live["raw"]) if live["raw"] else None)
                e = (p - pred) * 1000
                print(f"    the arm's seat {np.round(p * 1000, 1).tolist()} mm, the camera's socket "
                      f"{np.round(pred * 1000, 1).tolist()}: arm - camera {e.round(1).tolist()} mm"
                      + (f"; held {spread:.2f} deg still (keep it stiller: redo with r)" if spread > 0.3 else "")
                      + (f"; the fingers {tilt:.0f} deg off vertical" if tilt > 12 else ""))
                if spread > 0.3 or tilt > 12:
                    if input("    keep it? [Enter: yes, r: redo later] ").strip().lower().startswith("r"):
                        touches.pop(s)
            input("  Enter: torque on where the arm is (hold it till then); it then goes to its high pose ")
            self.send(verb="hold")
            limp = False
            self.wait(lambda: False, 0.8, "")
            self.goto_settled(live, high, speed=0.3, timeout=15.0)
            after = self.target_look(d, name + "_after", set(tgt["tags"]))
            Ta, _ = where(after)
            moved = None
            if Ta is not None:
                moved = float(np.linalg.norm((Ta[:3, :3] - Tb[:3, :3]) @ np.array(tgt["sockets"]["P50"])
                                             + Ta[:3, 3] - Tb[:3, 3])) * 1000
                print(f"  the target moved {moved:.1f} mm while touched" + (": redo this place (it must not move)"
                                                                            if moved > 1.0 else ""))
            rec = dict(tags=look["tags"], depth=look["depth"], png=look["png"], touches=touches,
                       after=dict(tags=after["tags"], depth=after["depth"]) if after else None, moved_mm=moved,
                       t=time.time())
            if moved is not None and moved > 1.0:
                rec["touches"] = {}
                rec["why"] = f"the target moved {moved:.1f} mm while touched"
            (d / f"{name}.json").write_text(json.dumps(rec))
            n = sum(len(json.loads(p.read_text()).get("touches", {})) for p in d.glob("place_*.json")
                    if not p.stem.endswith("_after"))
            print(f"  {name}: {len(rec['touches'])} touches kept; the session has {n} ({d}). Move the target "
                  f"(another place, turned) and `target place` again; 3 places or more, then `target solve`")
            return 0
        finally:
            if limp:                                       # interrupted while limp: torque on where it is
                self.send(verb="hold")
            self.destroy_subscription(sub)
            self.destroy_subscription(sub_js)

    # -- the fingertip touched on the plate (Dec 6): predicted against touched height, old model and new ----------------
    def restart_stack(self, why: str, timeout: float = 180.0) -> bool:
        """The bench console's supervisor (8090) restarts its robot step: arm_driver and arm_node reread
        robot_arm_pen.json. Waits for /arm/state with the arm connected again."""
        import urllib.request
        print(f"  restarting the pen's stack ({why}) ...", flush=True)
        req = urllib.request.Request("http://127.0.0.1:8090/api/start", data=json.dumps({"step": "robot"}).encode(),
                                     headers={"Content-Type": "application/json"}, method="POST")
        try:
            urllib.request.urlopen(req, timeout=60).read()
        except OSError as e:
            print(f"  the console's supervisor didn't take it: {e}")
            return False
        self.state = None
        self.wait(lambda: False, 8.0, "")
        ok = self.wait(lambda: (self.state or {}).get("connected") and (self.state or {}).get("fixed_base") is not None,
                       timeout, "the arm back after the restart")
        if not ok:
            return False
        # Dec 8: a handshake before any goto: a hold (the arm holds anyway) until its "holding" event comes back. The
        # new arm_node answers nothing for its first ~40-60 s (its first state works out pick.reach_band, ~0.5 s for
        # each of 100 x: py-spy, Dec 8), and it numbers its events from 1 again: an event is new by (n, t), not by n
        # above the old node's. A new publisher every third try (the old one once never reached the new node)
        def seen():
            return {(e["n"], e.get("t")) for e in (self.state or {}).get("events", [])}
        t_end = time.time() + 120.0
        attempt = 0
        while time.time() < t_end:
            if attempt % 3 == 0:
                self.destroy_publisher(self.pub)
                self.pub = self.create_publisher(String, "/arm/request", 10)
                self.wait(lambda: self.pub.get_subscription_count() > 0, 5.0, "")
            attempt += 1
            old = seen()
            self.pub.publish(String(data=json.dumps({"verb": "hold"})))
            if self.wait(lambda: any((e["n"], e.get("t")) not in old and e.get("text") == "holding" for e in
                                     (self.state or {}).get("events", [])), 5.0, ""):
                break
        else:
            print("  the restarted arm_node doesn't answer this script's requests", flush=True)
            return False
        self.seen_ev = max([e["n"] for e in self.state.get("events", [])] or [0])
        return True

    def depth_plane(self, timeout: float = 5.0):
        """The plate in the D435's depth optical frame from one depth frame (the arm out of view): (n, d) with n.p = d
        for points p on it (n toward the camera's side reversed: pointing up, d > 0 the camera's height), or None."""
        import numpy as np
        from sensor_msgs.msg import CameraInfo
        box = {"img": None, "info": None}
        from rclpy.qos import qos_profile_sensor_data          # best effort, volatile: matches any publisher
        s1 = self.create_subscription(Image, "/d435/depth/image_rect_raw", lambda m: box.__setitem__("img", m),
                                      qos_profile_sensor_data)
        s2 = self.create_subscription(CameraInfo, "/d435/depth/camera_info", lambda m: box.__setitem__("info", m),
                                      qos_profile_sensor_data)
        try:
            if not self.wait(lambda: box["img"] is not None and box["info"] is not None, timeout, "a depth frame"):
                return None
        finally:
            self.destroy_subscription(s1)
            self.destroy_subscription(s2)
        m, k = box["img"], box["info"].k
        z = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).astype(float) / 1000.0
        H, W = z.shape
        v, u = np.mgrid[H // 2:H:2, 0:W:2]
        zz = z[H // 2:H:2, 0:W:2]
        ok = (zz > 0.12) & (zz < 1.0)
        P = np.stack([(u[ok] - k[2]) / k[0] * zz[ok], (v[ok] - k[5]) / k[4] * zz[ok], zz[ok]], 1)
        rng = np.random.default_rng(0)
        best, best_n = None, 0
        for _ in range(400):
            s = P[rng.choice(len(P), 3, replace=False)]
            n = np.cross(s[1] - s[0], s[2] - s[0])
            if np.linalg.norm(n) < 1e-9:
                continue
            n /= np.linalg.norm(n)
            inl = np.abs((P - s[0]) @ n) < 0.003
            if inl.sum() > best_n:
                best, best_n = inl, int(inl.sum())
        Q = P[best]
        c = Q.mean(0)
        n = np.linalg.eigh((Q - c).T @ (Q - c))[1][:, 0]
        if n @ c > 0:
            n = -n                                   # up: away from the plate, toward the camera's side
        return n, float(n @ c), dict(inliers=best_n, of=len(P), rms_mm=float(1000 * np.std((Q - c) @ n)))

    def touch(self, go: bool, n_spots: int, old_cfg: Path | None, step_mm: float = 0.25) -> list:
        """The fixed fingertip (its 4 mm sphere, omni_calib arm_datum.SPHERE) down onto the plate at spots in the
        strip x 0.26-0.40, y +-0.1 (fingers down, the jaw open): from 12 mm over the predicted plate in 1 mm steps to 3
        mm, then step_mm steps, each settled; the touch is the last reading before the encoders stop following the
        goal (the gap between the goal's and the encoders' fingertip heights grows on 3 steps running, 0.6 mm over the
        free-air gap), or the driver's tool force over 3 N (a stop). Then back up. Each spot's fingertip at the touch,
        through each model (the config the stack runs, and old_cfg), against the plate the D435 measures through that
        model's camera: 0 = the model is right. go=False: the plan and the predictions only, nothing moves down.
        The planner's floor keep-out allows no fingertip on the plate, so a go swaps robot_arm_pen.json for a copy with
        the floor 15 mm lower for the run and restarts the stack (and back after)."""
        import math
        import numpy as np
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_arm"))
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_calib"))
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import tagcal as tc
        from omni_arm.kinematics import ArmConfig, ArmKinematics
        from omni_calib import arm_calib as ac
        sphere, sphere_r = np.array([-0.0135, 0.0, -0.100]), 0.004
        here_cfg = Path(__file__).resolve().parent / "robot_arm_pen.json"
        cfg_text = here_cfg.read_text()
        raw_new = json.loads(cfg_text)
        if "TOUCH" in raw_new.get("generated_by", ""):
            print("  robot_arm_pen.json is a touch copy (an earlier run died): rerun arm_pen.cmd first")
            return []
        raw_old = json.loads(old_cfg.read_text()) if old_cfg else None
        kin = ArmKinematics(ArmConfig(tc._tmp_cfg(raw_new)))
        models = {"new": (raw_new, kin)}
        if raw_old is not None:
            models["old"] = (raw_old, ArmKinematics(ArmConfig(tc._tmp_cfg(raw_old))))

        def tip(k, q):                                     # the sphere's lowest point (base_link) at joints q (rad, 6)
            T = k.joint_frames(q)[1]["arm_gripper"]
            return T[:3, :3] @ sphere + T[:3, 3] - [0, 0, sphere_r]
        jaw_open = math.radians(30.0)
        # spots: a grid in the strip, kept when fingers-down IK reaches 12 mm over the plate and the plate itself
        spots = []
        for x in np.linspace(0.27, 0.39, 4):
            for y in (-0.08, 0.0, 0.08):
                qs = []
                for h in (0.012, 0.0):
                    q = kin.ik(np.array([x, y, h + 0.006]))
                    if q is None:
                        break
                    q = np.r_[q[:5], jaw_open]
                    qs.append(q)
                if len(qs) == 2 and kin.clear(qs[0])[0]:
                    spots.append((float(x), float(y), qs[0]))
        spots = spots[:n_spots]
        print(f"  {len(spots)} spots: " + ", ".join(f"({x:.2f}, {y:+.2f})" for x, y, _ in spots), flush=True)
        if not spots:
            return []
        live, sub = self.servo_watch()
        tforce = {"f": None}
        from omni_interfaces.msg import ArmServoState
        sub2 = self.create_subscription(ArmServoState, "/arm/servo",
                                        lambda m: tforce.__setitem__("f", list(m.tool_force)), 10)
        high = [math.degrees(v) for v in raw_new["poses"]["high"][:5]]
        rows = []
        swapped = False
        try:
            self.goto_settled(live, high, 30.0, speed=0.3, timeout=15.0)
            plane = self.depth_plane()
            if plane is None:
                print("  no depth frame: the plate can't be measured")
                return []
            n_c, d_c, pst = plane
            print(f"  the plate (depth): {pst['inliers']} of {pst['of']} points, {pst['rms_mm']:.2f} mm rms", flush=True)
            planes = {}
            for name, (raw, k) in models.items():
                Tbd = ac.frame_pose(raw, "d435_depth_optical_frame")
                n_b = Tbd[:3, :3] @ n_c
                p0 = Tbd[:3, :3] @ (n_c * d_c) + Tbd[:3, 3]          # a point on the plate, base_link
                planes[name] = (n_b, float(n_b @ p0))
                print(f"  the plate through the {name} model's camera: z {1000 * planes[name][1] / n_b[2]:+.1f} mm at "
                      f"x=y=0, tilt {math.degrees(math.acos(min(1.0, abs(n_b[2])))):.2f} deg", flush=True)
            if not go:
                n_b, dd = planes["new"]
                for x, y, q in spots:
                    zp = (dd - n_b[0] * x - n_b[1] * y) / n_b[2]
                    print(f"  ({x:.2f}, {y:+.2f}): start {np.degrees(q[:5]).round(1).tolist()}, the plate at z "
                          f"{1000 * zp:+.1f} mm (new model)")
                print("  dry run: nothing touched (--go to touch)")
                return []
            touch_cfg = json.loads(cfg_text)
            for k_ in touch_cfg["keep_out"]:
                if k_["kind"] == "floor":
                    k_["z"] = -0.015
            touch_cfg["generated_by"] = "TOUCH copy (pen.py touch: the floor keep-out 15 mm under the plate); " + \
                touch_cfg.get("generated_by", "")
            here_cfg.write_text(json.dumps(touch_cfg, indent=2) + "\n")
            swapped = True
            if not self.restart_stack("the touch's floor"):
                return []
            live["hist"].clear()
            for si, (x, y, q_start) in enumerate(spots):
                if not self.goto_settled(live, list(np.degrees(q_start[:5])), 30.0, speed=0.3, timeout=15.0):
                    print(f"  spot {si + 1}: can't get over it: skipped", flush=True)
                    continue
                hs = list(np.arange(0.011, 0.003 - 1e-9, -0.001)) + \
                    list(np.arange(0.003 - step_mm / 1000, -0.010 - 1e-9, -step_mm / 1000))
                gaps, recs, touched, why = [], [], None, ""
                for h in hs:
                    q = kin.ik(np.array([x, y, h + 0.006]), seed=q_start)
                    if q is None:
                        why = "IK"
                        break
                    q = np.r_[q[:5], jaw_open]
                    fine = h < 0.003
                    self.goto_settled(live, list(np.degrees(q[:5])), None, speed=0.05, timeout=4.0,
                                      settle=0.35 if fine else 0.15)
                    qe = np.r_[np.array(live["raw"][:5]), jaw_open]
                    z_goal = tip(kin, q)[2]
                    z_enc = tip(kin, qe)[2]
                    gap = z_enc - z_goal                         # > 0: the encoders' fingertip above the goal's
                    f = tforce["f"] or [0, 0, 0]
                    recs.append(dict(h=h, q_goal=q.tolist(), q_enc=qe.tolist(), gap=gap, force=f))
                    if fine:
                        gaps.append(gap)
                        base = min(gaps[:4]) if len(gaps) >= 4 else None
                        if base is not None and len(gaps) >= 7 and all(
                                gaps[-j] > gaps[-j - 1] + 0.4 * step_mm / 1000 for j in (1, 2, 3)) and \
                                gaps[-1] > base + 0.0006:
                            touched = recs[-4]
                            why = "the encoders stopped"
                            break
                    if abs(f[2]) > 3.0 or np.linalg.norm(f) > 4.0:
                        touched = recs[-2] if len(recs) > 1 else recs[-1]
                        why = f"tool force {np.round(f, 1).tolist()} N"
                        break
                self.goto_settled(live, list(np.degrees(q_start[:5])), None, speed=0.1, timeout=10.0)
                if touched is None:
                    print(f"  spot {si + 1} ({x:.2f}, {y:+.2f}): no touch down to 10 mm under the plate ({why})",
                          flush=True)
                    rows.append(dict(x=x, y=y, touched=False, why=why))
                    continue
                qe = np.array(touched["q_enc"])
                row = dict(x=x, y=y, touched=True, why=why, h_goal_mm=1000 * touched["h"], q_enc=qe.tolist(),
                           force_at_stop=recs[-1]["force"], overrun_mm=1000 * (touched["h"] - recs[-1]["h"]))
                for name, (raw, k) in models.items():
                    n_b, dd = planes[name]
                    row[f"{name}_mm"] = 1000 * float(n_b @ tip(k, qe) - dd)   # the fingertip over the plate: 0 = right
                rows.append(row)
                print(f"  spot {si + 1} ({x:.2f}, {y:+.2f}): touched ({why}); the fingertip over the plate: " +
                      ", ".join(f"{nm} {row[f'{nm}_mm']:+.1f} mm" for nm in models) +
                      f"; stop force {np.round(row['force_at_stop'], 1).tolist()} N", flush=True)
        finally:
            if swapped:
                here_cfg.write_text(cfg_text)
                self.restart_stack("back to the pen's config")
            self.destroy_subscription(sub)
            self.destroy_subscription(sub2)
        OUT.mkdir(parents=True, exist_ok=True)
        p = OUT / f"touch_{time.strftime('%Y%m%d_%H%M%S')}.json"
        p.write_text(json.dumps(dict(rows=rows, models=list(models), old_cfg=str(old_cfg) if old_cfg else None),
                                indent=1))
        t = [r for r in rows if r.get("touched")]
        for nm in models:
            if t:
                e = np.array([r[f"{nm}_mm"] for r in t])
                print(f"  {nm}: the fingertip over the plate at the touches: mean {e.mean():+.2f} mm, rms "
                      f"{np.sqrt((e ** 2).mean()):.2f}, max |.| {np.abs(e).max():.2f} ({len(t)} spots)")
        print(f"  {p}")
        return rows

    def still_there(self, x: float, y: float) -> bool:
        """The camera's truth after a pick (the arm at its rest, out of view): anything left where the object was."""
        self.wait(lambda: False, 1.0, "")                     # the arm settles at its rest
        f = self.find(None, "any", 0.8, save=True) or {}
        return any((c["x"] - x) ** 2 + (c["y"] - y) ** 2 < STILL_R ** 2 for c in f.get("candidates", []))


# the load calibration's joint box on the pen (deg): pan, lift, elbow, wrist flex, roll. The stand's clamp is behind
# the arm (it blocks the stow swing): lift no further back than -45 (the high pose's -12.5), pan +-35
PEN_BOX = [[-35, 35], [-45, 35], [-70, 85], [-85, 85], [-90, 90]]
# contact --moves: poses inside PEN_BOX (deg: pan, lift, elbow, wrist flex, roll; the jaw stays), the high pose first
CONTACT_TOUR = [[0.0, -12.5, -72.7, -11.9, 0.0], [0.0, 10.0, 40.0, 30.0, 0.0], [25.0, -10.0, 60.0, -20.0, 40.0],
                [-25.0, 20.0, 20.0, 45.0, -40.0], [0.0, -30.0, 0.0, 0.0, 0.0]]
JAW_TORQUE = 300              # the jaw cal's grip torque: its threshold holds at 300 and 500 (not at 200: stall 114 mA)
STATE = Path(os.path.expanduser(os.environ.get("OMNI_STATE_DIR", "~/.omni_armbench")))


def save_jaw_cal(csv_path: Path):
    """omni_arm.jaw_grip.fit on the cycles' rows at JAW_TORQUE -> <state>/jaw_cal.json (arm_node reads it at start:
    hardware.launch.py) and a copy beside this script (the bench arm's record)."""
    import math
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros" / "src" / "omni_arm"))
    from omni_arm.jaw_grip import fit
    rows = list(csv.DictReader(csv_path.open()))
    cal = fit(rows, JAW_TORQUE, note=f"pen.py jaw {csv_path.name}")
    for p in (STATE / "jaw_cal.json", Path(__file__).resolve().parent / "jaw_cal.json"):
        p.parent.mkdir(parents=True, exist_ok=True)
        cal.save(p)
    print(f"  jaw cal: closed {math.degrees(cal.closed):.2f} deg, opened {math.degrees(cal.opened):.1f} deg, free "
          f"{1000 * cal.free_a:.0f} mA, stall {1000 * cal.stall_a:.0f} mA at grip_torque {cal.torque}: contact over "
          f"{1000 * cal.threshold_a:.0f} mA short of closed by {math.degrees(cal.margin):.0f} deg -> {STATE / 'jaw_cal.json'}")


def best(found: dict, color) -> dict | None:
    cands = [c for c in found.get("candidates", []) if c["status"] == "new"]
    if color:
        cands = [c for c in cands if c["score"] >= 0.5]
    return max(cands, key=lambda c: c["score"], default=None) if color else \
        min(cands, key=lambda c: c["range_m"], default=None)


def trials(pen: Pen, n: int, color, shape, rng):
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"trials_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    cols = ["trial", "time", "object", "color", "shape", "size_mm", "x", "y", "range_m", "score", "outcome",
            "attempted", "grasped", "released", "seconds", "binned_truth", "note"]
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        for k in range(1, n + 1):
            a = input(f"\ntrial {k}/{n}: place the object in the pen, Enter (q: quit) ").strip().lower()
            if a == "q":
                break
            fd = pen.find(color, shape, rng)
            c = best(fd, color) if fd and not fd.get("error") else None
            row = dict(trial=k, time=time.strftime("%H:%M:%S"))
            if c is None:
                row.update(outcome="not_found", note=input("  nothing to pick: note? ").strip())
                w.writerow(row)
                f.flush()
                continue
            row.update(object=c["id"], color=c["color"].get("name"), shape=c["shape"]["class"],
                       size_mm="x".join(str(v) for v in c["size_mm"]), x=c["x"], y=c["y"], range_m=c["range_m"],
                       score=c["score"])
            r = pen.pick(c["id"])
            st = r["stages"]
            truth = input("  is it in the bin? [y/n] ").strip().lower()[:1]
            row.update(outcome=r["outcome"], attempted=st.get("attempted"), grasped=st.get("grasped"),
                       released=st.get("released"), seconds=r["seconds"], binned_truth=truth,
                       note=input("  note (Enter: none)? ").strip())
            w.writerow(row)
            f.flush()
    print(f"\ntrials: {path}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("cmd", choices=["find", "pick", "grab", "jaw", "jawtest", "loadcal", "contact", "tidy", "trials",
                                    "tagcal", "tagcheck", "touch", "gripcal", "target", "calinstall", "cubecheck", "juggle", "puton", "place",
                                    "stop"])
    ap.add_argument("--apply", action="store_true",
                    help="gripcal, target solve: write the corrected camera and restart the stack")
    ap.add_argument("--cube", action="store_true", help="gripcal: fit the tag cube in the jaw instead of the hand")
    ap.add_argument("--still", type=float, default=0.4, help="tagcal: s after the encoders settle before the frames")
    ap.add_argument("--frames", type=int, default=3, help="tagcal: frames per pose")
    ap.add_argument("--early", action="store_true", help="tagcal: also a burst at 0.4 s (the vibration test)")
    ap.add_argument("--low", action="store_true",
                    help="tagcal, cubecheck: a third of the poses at the floor grasps and below (nothing under the reach)")
    ap.add_argument("--go", action="store_true", help="touch: really touch (without it: the plan and the plate only)")
    ap.add_argument("--old-cfg", default=None,
                    help="touch: the model to compare (default: the last tagcal session's config.json, the pen's "
                         "config before it)")
    ap.add_argument("--quick", action="store_true", help="loadcal: 8 holds and one sweep speed (about 4 min)")
    ap.add_argument("--attended", action="store_true",
                    help="loadcal: the whole procedure with you (weights, ruler, luggage scale), ~25 min")
    ap.add_argument("--resume", action="store_true",
                    help="loadcal: reuse the last saved run's free holds and sweeps (~/.omni_armbench/arm_load_runs)")
    ap.add_argument("--moves", action="store_true", help="contact: a tour of moves, no one touching (false contacts)")
    ap.add_argument("arg", nargs="?", help="pick: the object's id; trials: how many; target: new, place or solve")
    ap.add_argument("--hold", action="store_true", help="pick: keep it, held over its spot after the lift (no bin)")
    ap.add_argument("--color", default=None)
    ap.add_argument("--shape", default="any")
    ap.add_argument("--range", type=float, default=0.8, help="m: farther candidates are dropped (default 0.8)")
    ap.add_argument("--cube-kg", type=float, default=0.040, help="tagcal: the tag cube's mass (kitchen scale)")
    a = ap.parse_args()
    rclpy.init()
    pen = Pen()
    try:
        if a.cmd == "stop":
            pen.wait(lambda: False, 0.5, "")                  # discovery
            pen.send(verb="stop")
            print("  stop sent: the arm stows")
            return 0
        if not pen.ready():
            return 1
        if a.cmd == "find":
            pen.find(a.color, a.shape, a.range)
        elif a.cmd == "pick":
            if a.arg is None:
                print("pick ID (from find)")
                return 2
            pen.find(None, "any", a.range, save=False)        # where it is (its id stays): the check after the pick
            pen.pick(int(a.arg), hold=a.hold)
        elif a.cmd == "place":                                # Dec 10: put the held thing down at X,Y[,Z] (base_link)
            v = [float(s) for s in str(a.arg).split(",")]
            pen.place(v[0], v[1], v[2] if len(v) > 2 else 0.0)
        elif a.cmd == "puton":                                # Dec 8: pick A, put it on B (ids from find: A,B)
            oid, onto = (int(v) for v in str(a.arg).split(","))
            pen.put_on(oid, onto, a.range)
        elif a.cmd == "juggle":                               # Dec 8: put it down here and there, pick it up again
            pen.juggle(JUGGLE_SPOTS[:int(a.arg or len(JUGGLE_SPOTS))], a.range)
        elif a.cmd == "jaw":                                  # the jaw's open / close cycles to a CSV (jaw_cal.py)
            p = pen.jaw_cycles(60.0, -10.0, int(a.arg or 3), [500, 300, 200], 2.5)
            print(f"  jaw cycles: {p}")
            save_jaw_cal(p)
        elif a.cmd == "jawtest":                              # the grip detector live: arm-pen jawtest [seconds]
            pen.jaw_test(float(a.arg or 8), n=1)
        elif a.cmd == "loadcal":                              # the joints' load model: arm-pen loadcal [--quick]
            r = pen.load_cal(a.quick, 3600.0 if a.attended else 1200.0, a.attended, a.resume)
            return 0 if r and r.get("passed") else 1
        elif a.cmd == "tagcal":                               # arm-pen tagcal [poses] [--cube-kg 0.04]
            d = pen.tagcal(int(a.arg or 90), a.cube_kg, still_s=a.still, frames=a.frames, early=a.early, low=a.low)
            return 0 if d else 1
        elif a.cmd == "cubecheck":                            # arm-pen cubecheck [poses]: fresh poses, three ways
            d = pen.tagcal(int(a.arg or 12), a.cube_kg, solve_after=False, seed=int(time.time()) % 100000 + 1,
                           prefix="cubecheck", low=a.low)
            if d is None:
                return 1
            import tagcal as tc
            r = tc.check(d)
            return 0 if r.get("passed") else 1
        elif a.cmd == "calinstall":                           # arm-pen calinstall [DIR] [--apply]: solve, a pass installs
            s = sorted(OUT.glob("tagcal_*/session.json"))
            d = Path(a.arg).expanduser() if a.arg else (s[-1].parent if s else None)
            return 0 if d and pen.tagcal_install(d, force=a.apply) else 1
        elif a.cmd == "tagcheck":                             # arm-pen tagcheck: the config vs the tags seen now
            return 0 if pen.tagcheck((a.arg if "," in a.arg else float(a.arg)) if a.arg else None) else 1
        elif a.cmd == "touch":                              # arm-pen touch [spots] [--go] [--old-cfg FILE]
            old = Path(a.old_cfg) if a.old_cfg else None
            if old is None:
                s = sorted(OUT.glob("tagcal_*/config.json"))
                old = s[-1] if s else None
            print(f"  the old model: {old or 'none'}")
            rows = pen.touch(a.go, int(a.arg or 12), old)
            return 0 if rows or not a.go else 1
        elif a.cmd == "gripcal":                              # arm-pen gripcal [--apply]: the depth camera from the hand
            r = pen.gripcal(a.apply, cube=a.cube)
            return 0 if r else 1
        elif a.cmd == "target":                               # arm-pen target new | place | solve [--apply]
            return pen.target(a.arg or "place", a.apply)
        elif a.cmd == "contact":                              # arm-pen contact --moves | arm-pen contact [seconds]
            pen.contact(a.moves, float(a.arg or 30))
        elif a.cmd == "grab":                               # find, the best candidate, pick, the camera's check
            f = pen.find(a.color, a.shape, a.range)
            c = best(f, a.color) if f and not f.get("error") else None
            if c is None:
                print("  nothing to grab")
                return 1
            pen.pick(c["id"])
        elif a.cmd == "tidy":
            pen.send(verb="tidy", max_objects=20, radius=2.0)
            pen.wait(lambda: (pen.state or {}).get("tidy_on"), 5.0, "task start")
            pen.wait(lambda: not (pen.state or {}).get("tidy_on"), 900.0, "end of the tidy")
            tk = (pen.state or {}).get("tidy") or {}
            print(f"  tidy: {tk.get('picked')} picked, {tk.get('failed')} failed ({tk.get('reason')})")
        else:
            trials(pen, int(a.arg or 10), a.color, a.shape, a.range)
        return 0
    except KeyboardInterrupt:
        if getattr(a, "hold", False) or a.cmd in ("juggle", "puton", "place"):  # a stop while holding goes to the bin: hold instead
            pen.send(verb="hold")
            print("\n  interrupted: the arm holds where it is")
            return 130
        pen.send(verb="stop")
        print("\n  stopped: the arm stows")
        return 130
    finally:
        pen.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
