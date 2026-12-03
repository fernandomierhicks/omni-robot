"""How fast can the robot navigate and map before its pose breaks? A driver and logger for the console's Go To and
Explore against a running arm step (WSL, the ROS environment sourced), on the sim's ground truth.

  python3 nav_speed.py goto    --out DIR [--legs "hall east,back room,..."] [--speed fast] [--set goto.turn=120 ...] [--param n:k=v]
  python3 nav_speed.py explore --out DIR [--speed medium] [--set explore.no_drops=true ...] [--minutes 20] [--truth-map course]
  python3 nav_speed.py report  DIR...

--teleport IDX=x,y,yaw (world m, deg; repeatable): before Go To leg IDX (0 = before the first goal) the sim moves the
robot there at rest through its control port (OMNI_CONTROL_PORT; SimCore.kidnap), a kidnap the robot isn't told of;
--teleport-wait s of sim time follow it. --door IDX=name:open[,name:open] (repeatable): before leg IDX the home's doors
swing to those openings (0 shut .. 1 open; _ for a space), a door changed behind the robot's back. The log's "loc" column is /localization/health's level when something
publishes it.

Robustness (Nov 28; the sim's live world, sim_people.py, through the control port): --people N people walk round the
house the whole run; --events headon,cross,stand,drop,drop_low,block (cycled) puts one encounter on Nav2's current
/plan per Go To leg (--event-delay s of sim time after the goal, once the robot drives with >= 3.5 m of route left) or
every --event-every s of sim time in Explore: a person walking head-on down the route, crossing it 2.2 m ahead, walking
onto it and standing 8 s, a tall thing (box, bag, basket, stool) or a shoe (under the lidar) set down on it 1.6-2.6 m
ahead, or a big box blocking it 2.5 m ahead, taken away again after 25 s. Each leg (and the Explore) records the sim's
truth: people's closest approach to the robot's body, contacts and whose fault (the robot driving into them), the
robot touching the dropped things and how far they were pushed.

Logs at 20 Hz of sim time (DIR/log.csv): the true pose in the map frame (the sim's /ground_truth/odom through
/sim/origin: every course map's frame is the robot's start), the robot's own map -> base_link and odom -> base_link
looked up at the truth's stamp, every speed limiter on the way to the wheels: MPPI's output (cmd_vel_nav), the
smoother's (cmd_vel_shape), the collision monitor's (/cmd_vel), the height map's /speed_limit and its reason, the lidar
guard's state, and the true speed. DIR/summary.json: per goal (Go To) the time, peak and mean true speed, the arrival
error (true pose to the goal) and the pose error (the robot's map pose to the truth) along the way; for Explore the
map's coverage of the drawn map (--truth-map) and the pose error.

The places are the course's (ros/maps/course.places.json, the map frame; --places home for the home's). Settings (--set) go through the console's
set verb, parameters (--param node:name=value) straight to the node (a study's override, not kept).

The console saves its settings in its state folder ($OMNI_STATE_DIR): a run inherits whatever the run before set there.
Start each run with a fresh state folder, or --set every setting it depends on (Nov 27: "normal" runs after a Fast one
were Fast). Navigation drives as Fast mode did since Dec 1, capped by the speed mode: --speed slow | medium | fast (the
console's speed verb; the sim starts at medium, kid:=true slow).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
MAPS = REPO / "ros" / "maps"
TF_DELAY = 0.4          # s: a row's pose lookups wait this long for the robot's TF


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def pct(xs, p):
    if not xs:
        return float("nan")
    s = sorted(xs)
    return s[min(len(s) - 1, int(round(p / 100 * (len(s) - 1))))]


def run(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.time import Time
    from rclpy.duration import Duration
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
    from nav2_msgs.msg import SpeedLimit
    from std_msgs.msg import String
    from rcl_interfaces.srv import SetParameters
    from omni_interfaces.srv import ConsoleCommand
    import tf2_ros

    rclpy.init()
    node = Node("nav_speed", parameter_overrides=[Parameter("use_sim_time", value=True)])
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    buf = tf2_ros.Buffer(cache_time=Duration(seconds=30))
    tf2_ros.TransformListener(buf, node)
    st = dict(origin=None, status=None, cmd={}, limit=0.0, why="", guard="", map=None, last_t=-1.0, rows=[],
              cross=(float("nan"), ""), loc="", plan=None)

    def on_origin(m):
        st["origin"] = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))

    def tw(name):
        def f(m):
            st["cmd"][name] = (m.linear.x, m.linear.y, m.angular.z)
        return f

    def on_limit(m):
        st["limit"] = m.speed_limit if not m.percentage else -m.speed_limit

    def on_floor(m):
        try:
            st["why"] = json.loads(m.data).get("why", "")
        except ValueError:
            pass

    def on_guard(m):
        try:
            g = json.loads(m.data)
            st["guard"] = f"{g.get('status', '')}:{g.get('limit', '')}"
        except ValueError:
            pass

    def on_cross(m):                                    # heading_node's square crossing: the heading, the sources
        try:
            c = json.loads(m.data)
            w = c.get("want")
            st["cross"] = (float("nan") if w is None else float(w), "".join(e[5][0] for e in c.get("edges", [])))
        except (ValueError, IndexError, TypeError):
            pass

    def on_status(m):
        try:
            st["status"] = json.loads(m.data)
        except ValueError:
            pass

    def on_loc(m):                                      # /localization/health: its level (ok / degraded / lost)
        try:
            st["loc"] = str(json.loads(m.data).get("level", ""))
        except (ValueError, AttributeError):
            pass

    def on_map(m):
        st["map"] = m

    def on_plan(m):                                     # Nav2's global plan (the map frame), for the robustness events
        st["plan"] = ([(p.pose.position.x, p.pose.position.y) for p in m.poses], time.time())

    def on_truth(m):
        if st["origin"] is None:
            return
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if t - st["last_t"] < 0.05:
            return
        ox, oy, oyaw = st["origin"]
        wx, wy, wyaw = m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        tx, ty = c * (wx - ox) - s * (wy - oy), s * (wx - ox) + c * (wy - oy)
        tyaw = wrap(wyaw - oyaw)
        v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        row = dict(t=t, tx=tx, ty=ty, tyaw=tyaw, v=v, w=m.twist.twist.angular.z)
        for k in ("m", "o"):
            row[k + "x"] = row[k + "y"] = row[k + "yaw"] = float("nan")
        # the robot's poses at this stamp, looked up once its TF has caught up (the EKF and slam_toolbox lag the
        # truth): rows TF_DELAY old are filled now, once
        for old in reversed(st["rows"]):
            if old.get("filled") or t - old["t"] < TF_DELAY:
                if old.get("filled"):
                    break
                continue
            old["filled"] = True
            for frame, k in (("map", "m"), ("odom", "o")):
                try:
                    T = buf.lookup_transform(frame, "base_link",
                                             Time(seconds=old["t"], clock_type=node.get_clock().clock_type))
                    old[k + "x"], old[k + "y"] = T.transform.translation.x, T.transform.translation.y
                    old[k + "yaw"] = yaw_of(T.transform.rotation)
                except Exception:
                    pass
        for name in ("nav", "shape", "out"):
            vx, vy, wz = st["cmd"].get(name, (0.0, 0.0, 0.0))
            row["c_" + name] = math.hypot(vx, vy)
        row["limit"], row["why"], row["guard"] = st["limit"], st["why"], st["guard"]
        row["cross_want"], row["cross_src"] = st["cross"]
        stt = st["status"] or {}
        row["mission"], row["task"] = stt.get("mission", ""), str(stt.get("task", ""))[:80]
        row["loc"] = st["loc"]
        st["rows"].append(row)
        st["last_t"] = t

    node.create_subscription(PoseStamped, "/sim/origin", on_origin, latched)
    node.create_subscription(Odometry, "/ground_truth/odom", on_truth, 50)
    node.create_subscription(Twist, "/cmd_vel_nav", tw("nav"), 10)
    node.create_subscription(Twist, "/cmd_vel_shape", tw("shape"), 10)
    node.create_subscription(Twist, "/cmd_vel", tw("out"), 10)
    node.create_subscription(SpeedLimit, "/speed_limit", on_limit, 10)
    node.create_subscription(String, "/floor_obstacles/state", on_floor, 5)
    node.create_subscription(String, "/drive_guard/state", on_guard, 5)
    node.create_subscription(String, "/console/status", on_status, 5)
    node.create_subscription(String, "/heading/crossing", on_cross, 5)
    node.create_subscription(String, "/localization/health", on_loc, 5)
    node.create_subscription(OccupancyGrid, "/map", on_map, latched)
    node.create_subscription(NavPath, "/plan", on_plan, 5)
    cli = node.create_client(ConsoleCommand, "/console/command")

    def spin_for(sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def cmd(verb, args=None):
        req = ConsoleCommand.Request(verb=verb, args=json.dumps(args or {}))
        if not cli.wait_for_service(timeout_sec=30):
            raise RuntimeError("no /console/command")
        fut = cli.call_async(req)
        while not fut.done():
            rclpy.spin_once(node, timeout_sec=0.05)
        r = fut.result()
        return r.ok, r.message

    def set_param(target, name, value):
        c = node.create_client(SetParameters, f"/{target}/set_parameters")     # composed Nav2: e.g. local_costmap/local_costmap
        if not c.wait_for_service(timeout_sec=10):
            return f"no /{target}/set_parameters"
        fut = c.call_async(SetParameters.Request(parameters=[Parameter(name, value=value).to_parameter_msg()]))
        t_end = time.time() + 10
        while not fut.done() and time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        return [r.successful for r in fut.result().results] if fut.done() else "no answer"

    def sim_now():
        return node.get_clock().now().nanoseconds * 1e-9

    print("waiting for the stack (status, origin, truth) ...", flush=True)
    t0 = time.time()
    while (st["status"] is None or st["origin"] is None or not st["rows"]) and time.time() - t0 < 600:
        spin_for(0.5)
    if st["status"] is None:
        sys.exit("no console status")
    # the robot needs to be localized and Nav2 up: the console's caps say so
    while time.time() - t0 < 900:
        s = st["status"]
        if s.get("caps", {}).get("nav", True) and s.get("robot_mode") in ("TELEOP", "IDLE", None):
            break
        spin_for(1.0)
    if a.speed:
        print("speed", a.speed, cmd("speed", {"mode": a.speed}), flush=True)
    for kv in a.set:
        k, v = kv.split("=", 1)
        try:
            val = json.loads(v)
        except ValueError:
            val = v
        print("set", k, val, cmd("set", {"key": k, "value": val}), flush=True)
    for kv in a.param:
        tgt, rest = kv.split(":", 1)
        k, v = rest.split("=", 1)
        val = json.loads(v)
        print("param", tgt, k, val, set_param(tgt, k, val), flush=True)
    spin_for(1.0)

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    events = []

    def note(what):
        events.append(dict(t=sim_now(), what=what))
        print(f"[{sim_now():8.1f}] {what}", flush=True)

    teleports = {}
    for kv in a.teleport:
        i, xyz = kv.split("=", 1)
        teleports[int(i)] = [float(v) for v in xyz.split(",")]

    door_sets = {}
    for kv in a.door:
        i, spec = kv.split("=", 1)
        door_sets.setdefault(int(i), {}).update({k: float(v) for k, v in (p.split(":") for p in spec.split(","))})

    def control(req):
        import socket
        port = int(os.environ.get("OMNI_CONTROL_PORT", 9873))
        with socket.create_connection(("127.0.0.1", port), timeout=5.0) as s:
            s.sendall((json.dumps(req) + "\n").encode())
            return s.makefile().readline()

    def teleport(x, y, yaw):
        rep = control(dict(teleport=[x, y, yaw]))
        ts = sim_now()
        note(f"teleport ({x:.2f}, {y:.2f}, {yaw:.0f}) world: {rep.strip()}")
        events[-1].update(teleport=[x, y, yaw], t0=ts)
        t_end = sim_now() + a.teleport_wait
        while sim_now() < t_end:
            spin_for(0.1)

    # -- robustness: people and things in the robot's way (the sim's control port, sim_people.py) ---------------------
    kinds = [k.strip() for k in a.events.split(",") if k.strip()]
    ev_state = dict(n=0, undrop=[])                    # undrop: [(sim t, obstacle index)] for "block"
    rng_ev = __import__("random").Random(a.seed)

    def ctl(req):
        try:
            return json.loads(control(req))
        except (OSError, ValueError) as e:
            return dict(ok=False, message=f"control port: {e}")

    def route_world():
        """Nav2's current plan from the robot onward, in the world frame, <= 10 m at 0.2 m; None if stale."""
        if st["plan"] is None or st["origin"] is None or not st["rows"]:
            return None
        pts, tw = st["plan"]
        if time.time() - tw > 4.0 or len(pts) < 3:
            return None
        r = st["rows"][-1]
        k0 = min(range(len(pts)), key=lambda i: (pts[i][0] - r["tx"]) ** 2 + (pts[i][1] - r["ty"]) ** 2)
        if math.hypot(pts[k0][0] - r["tx"], pts[k0][1] - r["ty"]) > 0.6:
            return None                                 # a plan for somewhere else
        ox, oy, oyaw = st["origin"]
        c, s = math.cos(oyaw), math.sin(oyaw)
        out, run, last = [], 0.0, None
        for x, y in [(r["tx"], r["ty"])] + pts[k0 + 1:]:
            if last is not None:
                step = math.hypot(x - last[0], y - last[1])
                if step < 0.2 and run + step < 10.0:
                    continue
                run += step
            out.append([round(ox + c * x - s * y, 3), round(oy + s * x + c * y, 3)])
            last = (x, y)
            if run >= 10.0:
                break
        return out, run

    def fire_event():
        """The next kind on the current route: True when it went out (or was refused for good), False to try later."""
        if not kinds:
            return True
        rw = route_world()
        if rw is None or st["rows"][-1]["v"] < 0.15:
            return False
        route, length = rw
        kind = kinds[ev_state["n"] % len(kinds)]
        if length < 3.5:
            return False
        if kind in ("headon", "cross", "stand"):
            rep = ctl(dict(person_event=dict(kind=kind, plan=route)))
        elif kind in ("drop", "drop_low"):
            obj = "shoe" if kind == "drop_low" else rng_ev.choice(["box_big", "box_small", "bag", "basket", "stool"])
            rep = ctl(dict(drop=dict(plan=route, ahead=round(rng_ev.uniform(1.6, 2.6), 2), kind=obj)))
        elif kind == "block":
            rep = ctl(dict(drop=dict(plan=route, ahead=2.5, kind="box_big")))
            if rep.get("ok"):
                ev_state["undrop"].append((sim_now() + 25.0, rep["obj"]))
        else:
            raise SystemExit(f"--events: no kind {kind!r}")
        if not rep.get("ok") and ev_state.get("refused", 0) < 4:      # no room here: try again a little farther on
            ev_state["refused"] = ev_state.get("refused", 0) + 1
            return False
        ev_state["n"] += 1
        ev_state["refused"] = 0
        note(f"event {kind}: {json.dumps(rep)[:200]}")
        events[-1].update(event=kind, ok=bool(rep.get("ok")), rep=rep)
        return True

    def event_upkeep():
        for t_u, k in list(ev_state["undrop"]):
            if sim_now() >= t_u:
                ev_state["undrop"].remove((t_u, k))
                note(f"block taken away: {ctl(dict(undrop=k)).get('message')}")

    def truth(reset=True):
        rep = ctl(dict(stats=dict(reset=reset)))
        rep.pop("persons", None)
        return rep

    if a.people or kinds:
        if a.people:
            note(f"people: {ctl(dict(people=a.people)).get('message')}")
        truth()                                         # the counts start here
        # the sim's first people / truth request builds its walk grid (~5 s wall, the sim loop paused): the MCU link
        # times out meanwhile; let it come back before the first goal (else preflight refuses it)
        t_end = sim_now() + 6.0
        while sim_now() < t_end:
            spin_for(0.2)

    if a.mode == "goto":
        places = json.loads((MAPS / f"{a.places}.places.json").read_text())["places"]
        legs = [p.strip() for p in a.legs.split(",") if p.strip()]
        for lap in range(a.laps):
            for k, name in enumerate(legs):
                if lap == 0 and k in door_sets:
                    rep = control(dict(doors=door_sets[k]))
                    note(f"doors {door_sets[k]}: {rep.strip()}")
                    events[-1].update(doors=door_sets[k])
                if lap == 0 and k in teleports:
                    teleport(*teleports[k])
                x, y, yaw = places[name]
                ok, msg = cmd("goto", dict(x=x, y=y, yaw=yaw, name=name))
                ts = sim_now()
                note(f"goto {name}: {ok} {msg}")
                spin_for(2.0)
                tw0 = time.time()
                todo = a.events_per_leg if kinds else 0
                next_ev = ts + a.event_delay
                while time.time() - tw0 < a.leg_timeout:
                    spin_for(0.3)
                    event_upkeep()
                    s = st["status"] or {}
                    if s.get("mission") != "GOTO":
                        break
                    if todo and sim_now() >= next_ev:
                        if fire_event():
                            todo -= 1
                            next_ev = sim_now() + 6.0
                        else:
                            next_ev = sim_now() + 1.0
                te = sim_now()
                s = st["status"] or {}
                r = st["rows"][-1]
                note(f"  end {name}: mission {s.get('mission')} task '{s.get('task')}' "
                     f"{te - ts:.1f} s, true err {math.hypot(r['tx'] - x, r['ty'] - y):.3f} m")
                events[-1].update(leg=name, t0=ts, t1=te, goal=[x, y, yaw],
                                  task=str(s.get("task")) if ok else f"refused: {msg}",
                                  stuck=s.get("stuck"), lost=s.get("lost"))
                if a.people or kinds:
                    events[-1]["truth"] = truth()
                spin_for(a.dwell)
    else:
        ok, msg = cmd("explore", {"new_map": True})
        note(f"explore: {ok} {msg}")
        tw0 = time.time()
        seen = False
        next_ev = sim_now() + a.event_every
        while time.time() - tw0 < a.minutes * 60:
            spin_for(1.0)
            event_upkeep()
            if kinds and sim_now() >= next_ev:
                next_ev = sim_now() + (a.event_every if fire_event() else 2.0)
            s = st["status"] or {}
            if s.get("mission") == "EXPLORE":
                seen = True
            elif seen:
                break
            if int(time.time() - tw0) % 30 == 0:
                info = (s.get("explore") or {}).get("info", {})
                r = st["rows"][-20]
                err = math.hypot(r["mx"] - r["tx"], r["my"] - r["ty"])
                print(f"  {time.time() - tw0:5.0f} s wall, sim {sim_now():.0f}: {s.get('task')} known "
                      f"{info.get('known_m2')} m2, pose err {err:.2f} m", flush=True)
        s = st["status"] or {}
        note(f"explore ended: mission {s.get('mission')} task '{s.get('task')}'")
        if a.people or kinds:
            events[-1]["truth"] = truth()
        if s.get("mission") == "EXPLORE":
            cmd("stop")
        spin_for(3.0)
        m = st["map"]
        if m is not None:
            import numpy as np
            np.save(out / "map.npy", np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width))
            (out / "map_info.json").write_text(json.dumps(dict(res=m.info.resolution, ox=m.info.origin.position.x,
                                                              oy=m.info.origin.position.y, w=m.info.width,
                                                              h=m.info.height)))
    keys = list(st["rows"][0].keys())
    with open(out / "log.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(st["rows"])
    (out / "events.json").write_text(json.dumps(dict(args=vars(a), events=events), indent=1))
    node.destroy_node()
    rclpy.shutdown()
    report([str(out)], a.truth_map)


def coverage(d: Path, truth_map: str) -> dict | None:
    """The explored map against the drawn one: the share of the drawn free floor it marks free, and of its walls
    within 0.10 m of a drawn wall."""
    if not (d / "map.npy").exists():
        return None
    import numpy as np
    info = json.loads((d / "map_info.json").read_text())
    m = np.load(d / "map.npy")
    ty = (MAPS / f"{truth_map}.yaml").read_text().splitlines()
    meta = {l.split(":")[0].strip(): l.split(":", 1)[1].strip() for l in ty if ":" in l}
    res = float(meta["resolution"])
    org = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
    from PIL import Image
    img = np.array(Image.open(MAPS / meta["image"]))[::-1]          # row 0 at the origin
    free = img > 250
    from scipy.ndimage import distance_transform_edt
    iy, ix = np.nonzero(free)
    x, y = org[0] + (ix + 0.5) * res, org[1] + (iy + 0.5) * res
    j = np.floor((x - info["ox"]) / info["res"]).astype(int)
    i = np.floor((y - info["oy"]) / info["res"]).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < info["h"]) & (j < info["w"])
    hit = np.zeros_like(ok)
    hit[ok] = m[i[ok], j[ok]] == 0
    # walls: the share of the explored map's occupied cells within 0.10 m of a drawn wall (a distorted map's walls
    # land off the true ones)
    wall_dist = distance_transform_edt(img >= 50) * res              # m from each drawn cell to the nearest wall
    oi, oj = np.nonzero(m >= 65)
    wx, wy = info["ox"] + (oj + 0.5) * info["res"], info["oy"] + (oi + 0.5) * info["res"]
    ti = np.floor((wy - org[1]) / res).astype(int)
    tj = np.floor((wx - org[0]) / res).astype(int)
    inside = (ti >= 0) & (tj >= 0) & (ti < img.shape[0]) & (tj < img.shape[1])
    near = np.zeros(len(ti), bool)
    near[inside] = wall_dist[ti[inside], tj[inside]] <= 0.10
    return dict(known_floor=round(float(hit.mean()), 3), walls_within_10cm=round(float(near.mean()), 3),
                wall_cells=int(len(near)))


def report(dirs, truth_map="course"):
    for d in map(Path, dirs):
        rows = list(csv.DictReader(open(d / "log.csv")))
        ev = json.loads((d / "events.json").read_text())
        f = lambda r, k: float(r[k])                       # noqa: E731
        good = [r for r in rows if not math.isnan(f(r, "mx"))]
        err = [math.hypot(f(r, "mx") - f(r, "tx"), f(r, "my") - f(r, "ty")) for r in good]
        yerr = [abs(math.degrees(wrap(f(r, "myaw") - f(r, "tyaw")))) for r in good]
        summ = dict(dir=str(d), args=ev["args"], samples=len(rows),
                    pose_err=dict(median=pct(err, 50), p95=pct(err, 95), max=max(err) if err else None),
                    yaw_err_deg=dict(median=pct(yerr, 50), p95=pct(yerr, 95), max=max(yerr) if yerr else None),
                    v_peak=max(f(r, "v") for r in rows))
        # what held the speed: at each moving sample, the lowest stage
        moving = [r for r in rows if f(r, "v") > 0.1]
        why = {}
        for r in moving:
            lim = f(r, "limit")
            k = r["why"] if 0 < lim < 1.95 else "none"
            why[k.split(" ")[0] + (" " + k.split(" ")[1] if len(k.split(" ")) > 1 else "")] = \
                why.get(k.split(" ")[0] + (" " + k.split(" ")[1] if len(k.split(" ")) > 1 else ""), 0) + 1
        summ["speed_limit_reasons"] = {k: round(v / max(1, len(moving)), 3) for k, v in
                                       sorted(why.items(), key=lambda kv: -kv[1])}
        legs = []
        for e in ev["events"]:
            if "leg" not in e:
                continue
            seg = [r for r in rows if e["t0"] <= f(r, "t") <= e["t1"]]
            if not seg:
                continue
            path = sum(math.hypot(f(b, "tx") - f(a, "tx"), f(b, "ty") - f(a, "ty")) for a, b in zip(seg, seg[1:]))
            se = [math.hypot(f(r, "mx") - f(r, "tx"), f(r, "my") - f(r, "ty")) for r in seg
                  if not math.isnan(f(r, "mx"))]
            last = seg[-1]
            gx, gy, gyaw = e["goal"]
            legs.append(dict(leg=e["leg"], time=round(e["t1"] - e["t0"], 1), path=round(path, 2),
                             v_mean=round(path / max(0.1, e["t1"] - e["t0"]), 2),
                             v_peak=round(max(f(r, "v") for r in seg), 2),
                             arrival_true=round(math.hypot(f(last, "tx") - gx, f(last, "ty") - gy), 3),
                             arrival_yaw_deg=round(abs(math.degrees(wrap(f(last, "tyaw") - gyaw))), 1),
                             pose_err_max=round(max(se), 3) if se else None,
                             pose_err_end=round(se[-1], 3) if se else None, task=e.get("task", "")))
        tr = [e["truth"] for e in ev["events"] if isinstance(e.get("truth"), dict) and e["truth"].get("ok", True)]
        if tr:                                         # robustness: the sim's truth about people and dropped things
            pc = [c for t in tr for c in t.get("person_contacts", [])]
            oc = [c for t in tr for c in t.get("obstacle_contacts", [])]
            mins = [t["min_person_clear"] for t in tr if t.get("min_person_clear") is not None]
            moved = [v for t in tr for v in (t.get("drop_moved") or {}).values()]
            fired = [e for e in ev["events"] if "event" in e]
            summ["robust"] = dict(
                events=len(fired), events_ok=sum(1 for e in fired if e.get("ok")),
                by_kind={k: sum(1 for e in fired if e["event"] == k and e.get("ok")) for k in
                         sorted({e["event"] for e in fired})},
                person_contacts=len(pc), person_contacts_robot_fault=sum(1 for c in pc if c.get("robot_fault")),
                person_near_10cm=sum(t.get("person_near", 0) for t in tr),
                min_person_clear=min(mins) if mins else None,
                s_within_30cm=round(sum(t.get("person_s_close", 0.0) for t in tr), 1),
                obstacle_contacts=len(oc), obstacle_contacts_moving=sum(1 for c in oc if c.get("robot_fault")),
                drop_pushed_max=max(moved) if moved else None,
                contacts=[dict(c, what="person") for c in pc] + [dict(c, what="thing") for c in oc],
                near=[n for t in tr for n in t.get("near", [])])
            for l, e in zip(legs, [e for e in ev["events"] if "leg" in e]):
                t = e.get("truth") or {}
                l["robust"] = dict(min_person_clear=t.get("min_person_clear"),
                                   person_contacts=len(t.get("person_contacts", [])),
                                   obstacle_contacts=len(t.get("obstacle_contacts", [])),
                                   events=[x["kind"] for x in t.get("events", [])] + [x["kind"] for x in
                                                                                     t.get("drops", [])])
        if legs:
            summ["legs"] = legs
            summ["total_time"] = round(sum(l["time"] for l in legs), 1)
            summ["arrival_max"] = max(l["arrival_true"] for l in legs)
        cov = coverage(d, truth_map)
        if cov is not None:
            summ["map"] = cov
            ex = [e for e in ev["events"] if e["what"].startswith("explore")]
            if len(ex) >= 2:
                summ["explore_time_sim"] = round(ex[-1]["t"] - ex[0]["t"], 1)
                summ["explore_end"] = ex[-1]["what"]
        (d / "summary.json").write_text(json.dumps(summ, indent=1))
        print(json.dumps({k: v for k, v in summ.items() if k != "args"}, indent=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("goto", "explore", "report"))
    ap.add_argument("dirs", nargs="*")
    ap.add_argument("--out", default="nav_speed_out")
    ap.add_argument("--legs", default="hall east,back room,table,loop north,spiral end,bathroom,ramp room,start")
    ap.add_argument("--laps", type=int, default=1)
    ap.add_argument("--dwell", type=float, default=1.0)
    ap.add_argument("--leg-timeout", type=float, default=180.0, help="s wall")
    ap.add_argument("--minutes", type=float, default=25.0, help="Explore's wall limit")
    ap.add_argument("--speed", choices=("slow", "medium", "fast"), help="the speed mode (default: the step's)")
    ap.add_argument("--set", action="append", default=[], help="console setting key=value")
    ap.add_argument("--param", action="append", default=[], help="node:name=json_value")
    ap.add_argument("--truth-map", default="course")
    ap.add_argument("--places", default="course", help="the places file the legs name (ros/maps/<name>.places.json)")
    ap.add_argument("--teleport", action="append", default=[], help="IDX=x,y,yaw_deg: move the robot (world) before leg IDX")
    ap.add_argument("--teleport-wait", type=float, default=3.0, help="s of sim time after a teleport")
    ap.add_argument("--door", action="append", default=[], help="IDX=name:open[,...]: swing home doors before leg IDX")
    ap.add_argument("--people", type=int, default=0, help="people walking round the house (the sim's live world)")
    ap.add_argument("--events", default="", help="headon,cross,stand,drop,drop_low,block: cycled on Nav2's route")
    ap.add_argument("--events-per-leg", type=int, default=1)
    ap.add_argument("--event-delay", type=float, default=3.0, help="s sim after a goal before its first event")
    ap.add_argument("--event-every", type=float, default=40.0, help="s sim between Explore's events")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    if a.mode == "report":
        report(a.dirs, a.truth_map)
    else:
        run(a)


if __name__ == "__main__":
    main()
