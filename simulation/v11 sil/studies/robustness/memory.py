"""The height map's memory on the full stack (Dec 4, Fernando: "remember it unless it confirms it is no longer there";
one logical lidar + D435 map; Nav2 goes round what only the D435 sees). WSL, the ROS environment sourced, on a stack
started by ../localization/run_stack.sh (the arm step in the home on home_loc) with OMNI_SIM_STUDY='{"d435": "asbuilt"}'
(the D435 where the robot has it, design.md 4.11). memory.sh runs both.

Go To legs between two places, and the sim's live world (sim_world: drop / undrop on the control port) does to the
robot's route what people do to a house:
  1 avoid     A -> B: a shoe (11 cm, under the lidar's 16.3 cm plane: only the D435 sees it) on the route ~3 m ahead
  2 remember  at B the shoe is taken away out of the camera's view: still marked; B -> A plans round the remembered
              mark, then the camera sees the floor there and it clears
  3 react     A -> B: a shoe put down on the route ~2 m ahead of the moving robot
  4 move      at B that shoe moves to another spot on the way back: B -> A, its old spot clears when seen, the new one is
              marked and avoided
  5 fade      at A, wait past fade_time (the run sets it short): the new spot's mark, out of the camera's sight and away
              from walls, fades (a cost Nav2 may cross, not lethal); A -> B passes it: still there, so seen again, an
              obstacle again, avoided
  6 person    B -> A: a person stands on the route 2 m ahead for 8 s, then walks on: their legs' marks clear (the camera
              or the lidar)
Each step's verdict comes from the sim's truth (contacts with dropped things, how far they were pushed), the height
map's classes at the spots (/floor_obstacles/classes, class x 20) and Nav2's plan. OUT gets memory.json (spots, the
class at each spot every 0.5 s sim, the verdicts), log.csv (the robot's truth pose, speed, the speed limit and why) and
classes/NNNN.npz (the class grid every 2 s).

    python3 memory.py OUT [--a "living room"] [--b "dining table"] [--fade 45] [--speed medium]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import socket
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[4]
MAPS = REPO / "ros" / "maps"
NAMES = ("unknown", "floor", "step", "low", "obstacle", "drop", "faded")


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def run(a):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.msg import SpeedLimit
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav_msgs.msg import Path as NavPath
    from omni_interfaces.srv import ConsoleCommand
    from rcl_interfaces.srv import SetParameters
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = Node("memory_study", parameter_overrides=[Parameter("use_sim_time", value=True)])
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    st = dict(origin=None, status=None, cls=None, plan=None, truth=None, limit=0.0, why="", rows=[], t_row=-1.0,
              grid=None, gcm=None)
    out = Path(a.out)
    (out / "classes").mkdir(parents=True, exist_ok=True)

    def on_truth(m):
        if st["origin"] is None:
            return
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        ox, oy, oyaw = st["origin"]
        wx, wy = m.pose.pose.position.x, m.pose.pose.position.y
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        mx, my = c * (wx - ox) - s * (wy - oy), s * (wx - ox) + c * (wy - oy)
        v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        st["truth"] = (t, wx, wy, mx, my, v)
        if t - st["t_row"] >= 0.1:
            st["t_row"] = t
            st["rows"].append(dict(t=round(t, 2), wx=round(wx, 3), wy=round(wy, 3), mx=round(mx, 3), my=round(my, 3),
                                   v=round(v, 3), limit=round(st["limit"], 2), why=st["why"]))

    def on_origin(m):
        st["origin"] = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))

    def on_state(m):
        try:
            st["why"] = json.loads(m.data).get("why", "")
        except ValueError:
            pass

    node.create_subscription(PoseStamped, "/sim/origin", on_origin, latched)
    node.create_subscription(Odometry, "/ground_truth/odom", on_truth, 50)
    node.create_subscription(String, "/console/status", lambda m: st.__setitem__("status", json.loads(m.data)), 5)
    node.create_subscription(OccupancyGrid, "/floor_obstacles/classes", lambda m: st.__setitem__("cls", m), 2)
    node.create_subscription(OccupancyGrid, "/floor_obstacles/grid", lambda m: st.__setitem__("grid", m), latched)
    node.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: st.__setitem__("gcm", m), latched)
    node.create_subscription(NavPath, "/plan", lambda m: st.__setitem__(
        "plan", ([(p.pose.position.x, p.pose.position.y) for p in m.poses], time.time())), 5)
    node.create_subscription(SpeedLimit, "/speed_limit", lambda m: st.__setitem__("limit", m.speed_limit), 10)
    node.create_subscription(String, "/floor_obstacles/state", on_state, 5)
    cli = node.create_client(ConsoleCommand, "/console/command")

    def spin_for(sec):
        t_end = time.time() + sec
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def sim_now():
        return node.get_clock().now().nanoseconds * 1e-9

    def cmd(verb, args=None):
        if not cli.wait_for_service(timeout_sec=30):
            raise RuntimeError("no /console/command")
        fut = cli.call_async(ConsoleCommand.Request(verb=verb, args=json.dumps(args or {})))
        while not fut.done():
            rclpy.spin_once(node, timeout_sec=0.05)
        return fut.result().ok, fut.result().message

    def set_param(target, name, value):
        c = node.create_client(SetParameters, f"/{target}/set_parameters")
        if not c.wait_for_service(timeout_sec=10):
            return f"no /{target}/set_parameters"
        fut = c.call_async(SetParameters.Request(parameters=[Parameter(name, value=value).to_parameter_msg()]))
        t_end = time.time() + 10
        while not fut.done() and time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        return [r.successful for r in fut.result().results] if fut.done() else "no answer"

    def ctl(req):
        port = int(os.environ.get("OMNI_CONTROL_PORT", 9873))
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=10.0) as s:
                s.sendall((json.dumps(req) + "\n").encode())
                return json.loads(s.makefile().readline())
        except (OSError, ValueError) as e:
            return dict(ok=False, message=f"control port: {e}")

    def to_world(x, y):
        ox, oy, oyaw = st["origin"]
        c, s = math.cos(oyaw), math.sin(oyaw)
        return ox + c * x - s * y, oy + s * x + c * y

    def to_map(wx, wy):
        ox, oy, oyaw = st["origin"]
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        return c * (wx - ox) - s * (wy - oy), s * (wx - ox) + c * (wy - oy)

    def route_world(max_age=4.0):
        """Nav2's plan from the robot on (world points every 0.2 m, <= 12 m), or None."""
        if st["plan"] is None or st["truth"] is None:
            return None
        pts, tw = st["plan"]
        if time.time() - tw > max_age or len(pts) < 3:
            return None
        _, _, _, mx, my, _ = st["truth"]
        k0 = min(range(len(pts)), key=lambda i: (pts[i][0] - mx) ** 2 + (pts[i][1] - my) ** 2)
        if math.hypot(pts[k0][0] - mx, pts[k0][1] - my) > 0.6:
            return None
        outp, run_, last = [], 0.0, None
        for x, y in [(mx, my)] + pts[k0 + 1:]:
            if last is not None:
                stp = math.hypot(x - last[0], y - last[1])
                if stp < 0.2:
                    continue
                run_ += stp
            outp.append(list(map(lambda v: round(v, 3), to_world(x, y))))
            last = (x, y)
            if run_ >= 12.0:
                break
        return outp, run_

    spots = {}                                          # name -> dict(world xy, map xy, kind, obj)
    series = []                                         # (t, {name: class})
    verdicts = {}
    events = []

    def note(what, **kw):
        events.append(dict(t=round(sim_now(), 2), what=what, **kw))
        print(f"[{sim_now():8.1f}] {what}", flush=True)

    def cls_at(mx, my, r=0.12):
        """The worst class within r of a map point (obstacle > faded > others), from the newest classes grid."""
        m = st["cls"]
        if m is None:
            return None
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        g = np.frombuffer(bytes(np.array(m.data, np.int8).tobytes()), np.int8).reshape(m.info.height, m.info.width)
        k = int(math.ceil(r / res))
        i, j = int((my - oy) / res), int((mx - ox) / res)
        sub = g[max(0, i - k):i + k + 1, max(0, j - k):j + k + 1].astype(int) // 20
        if not sub.size:
            return None
        for c in (4, 5, 6, 3, 2, 1):
            if np.any(sub == c):
                return NAMES[c]
        return "unknown"

    def grid_at(mx, my, r):
        """The highest value of Nav2's grid (/floor_obstacles/grid: 100 obstacle, 1-99 faded, -1 none) within r."""
        g = st["grid"]
        if g is None:
            return None
        res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
        arr = np.array(g.data, np.int8).reshape(g.info.height, g.info.width)
        k = int(math.ceil(r / res))
        i, j = int((my - oy) / res), int((mx - ox) / res)
        sub = arr[max(0, i - k):i + k + 1, max(0, j - k):j + k + 1]
        return int(sub.max()) if sub.size else None

    def plan_clear(name):
        """The plan's nearest approach (m) to a spot, or None (no fresh plan)."""
        if st["plan"] is None or time.time() - st["plan"][1] > 4.0:
            return None
        mx, my = spots[name]["map"]
        return round(min(math.hypot(x - mx, y - my) for x, y in st["plan"][0]), 3)

    def robot_dist(name):
        if st["truth"] is None:
            return None
        mx, my = spots[name]["map"]
        return round(math.hypot(st["truth"][3] - mx, st["truth"][4] - my), 3)

    k_snap = [0, -1e9]

    def sample():
        t = sim_now()
        if spots and (not series or t - series[-1][0] >= 0.5):
            series.append((round(t, 2), {n: cls_at(*s["map"]) for n, s in spots.items()},
                           {n: robot_dist(n) for n in spots}))
        if st["cls"] is not None and t - k_snap[1] >= 2.0:
            m, gm = st["cls"], st["gcm"]
            extra = {}
            if gm is not None:                          # Nav2's global costmap (its own origin and size)
                extra = dict(gcm=np.array(gm.data, np.int8).reshape(gm.info.height, gm.info.width),
                             gox=gm.info.origin.position.x, goy=gm.info.origin.position.y, gres=gm.info.resolution)
            np.savez_compressed(out / "classes" / f"{k_snap[0]:04d}.npz",
                                grid=np.array(m.data, np.int8).reshape(m.info.height, m.info.width),
                                ox=m.info.origin.position.x, oy=m.info.origin.position.y, res=m.info.resolution, t=t,
                                **extra)
            k_snap[0] += 1
            k_snap[1] = t

    def wait(sec):
        t_end = sim_now() + sec
        while sim_now() < t_end:
            spin_for(0.1)
            sample()

    def put(name, plan, ahead, kind="shoe"):
        rep = ctl(dict(drop=dict(plan=plan, ahead=ahead, kind=kind)))
        if rep.get("ok"):
            spots[name] = dict(world=rep["xy"], map=[round(v, 3) for v in to_map(*rep["xy"])], kind=rep["kind"],
                               obj=rep["obj"], t=round(sim_now(), 2), robot_dist=rep.get("dist"),
                               robot_speed=round(st["truth"][5], 2) if st["truth"] else None)
        note(f"put {name} ({kind}): {json.dumps(rep)[:160]}", spot=name, rep=rep)
        return rep.get("ok", False)

    def take(name):
        rep = ctl(dict(undrop=spots[name]["obj"]))
        spots[name]["gone"] = round(sim_now(), 2)
        note(f"take {name} away: {rep.get('message')}", spot=name)

    def truth_stats(reset=True):
        rep = ctl(dict(stats=dict(reset=reset)))
        rep.pop("persons", None)
        return rep

    places = json.loads((MAPS / f"{a.places}.places.json").read_text())["places"]

    def goto(name, during=None, timeout=180.0):
        """A Go To leg to a place; during(t_since_start) is called while it runs. Returns (ok, s, true error m)."""
        x, y, yaw = places[name]
        ok, msg = cmd("goto", dict(x=x, y=y, yaw=yaw, name=name))
        t0 = sim_now()
        note(f"goto {name}: {ok} {msg}")
        spin_for(1.5)
        tw = time.time()
        while time.time() - tw < timeout:
            spin_for(0.1)
            sample()
            if during is not None:
                during(sim_now() - t0)
            s = st["status"] or {}
            if s.get("mission") != "GOTO" and sim_now() - t0 > 2.0:
                break
        err = math.hypot(st["truth"][3] - x, st["truth"][4] - y) if st["truth"] else float("nan")
        s = st["status"] or {}
        note(f"  end {name}: {s.get('mission')} '{s.get('task')}' {sim_now() - t0:.1f} s, true err {err:.3f} m")
        return ok, sim_now() - t0, err

    print("waiting for the stack ...", flush=True)
    t0w = time.time()
    while (st["status"] is None or st["origin"] is None or st["truth"] is None) and time.time() - t0w < 600:
        spin_for(0.5)
    while time.time() - t0w < 900:
        s = st["status"] or {}
        if s.get("caps", {}).get("nav", True) and s.get("robot_mode") in ("TELEOP", "IDLE", None):
            break
        spin_for(1.0)
    if a.speed:
        print("speed", a.speed, cmd("speed", {"mode": a.speed}), flush=True)
    print("fade_time", a.fade, set_param("height_map", "fade_time", float(a.fade)), flush=True)
    truth_stats()                                       # builds the walk grid (the sim pauses ~5 s)
    wait(6.0)

    def contacts():
        s = truth_stats()
        return dict(touch=s.get("drop_contacts", s.get("objects", {})), moved=s.get("drop_moved", {}), raw=s)

    if a.probe:                                         # legs only, nothing put down: what the house alone leaves
        for k in range(a.probe):
            r = goto(a.b if k % 2 == 0 else a.a)
            verdicts[f"probe_{k}"] = dict(arrived=r[2] < 0.3, err=round(r[2], 3), s=round(r[1], 1))
        (out / "memory.json").write_text(json.dumps(dict(args=vars(a), verdicts=verdicts, events=events), indent=1))
        print(json.dumps(verdicts, indent=1), flush=True)
        node.destroy_node()
        rclpy.shutdown()
        return

    # ---- 0: to A --------------------------------------------------------------------------------------------------
    goto(a.a)
    truth_stats()

    # ---- 1 avoid: a shoe on the route ~3 m ahead -------------------------------------------------------------------
    placed = {"s1": False}

    def drop_s1(dt):
        if placed["s1"]:
            return
        rw = route_world()
        if rw and rw[1] >= 4.0 and st["truth"][5] > 0.3:
            placed["s1"] = put("s1", rw[0], 3.0)
            if placed["s1"]:
                spots["s1"]["plan_clear_at_put"] = plan_clear("s1")

    ok1 = goto(a.b, drop_s1)
    c1 = contacts()
    verdicts["1_avoid"] = dict(arrived=ok1[2] < 0.3, err=round(ok1[2], 3), stats=c1["raw"],
                               class_at_spot=cls_at(*spots["s1"]["map"]) if "s1" in spots else None)
    note(f"1 avoid: {json.dumps(verdicts['1_avoid'])[:300]}")

    # ---- 2 remember, then cleared when seen -----------------------------------------------------------------------
    if "s1" in spots:
        take("s1")
        wait(3.0)
        verdicts["2_remember"] = dict(class_after_taken=cls_at(*spots["s1"]["map"]),
                                      robot_dist=robot_dist("s1"))
        cleared = {"t": None, "dist": None, "plan0": None}

        def watch_s1(dt):
            if cleared["plan0"] is None and dt > 1.0:
                cleared["plan0"] = plan_clear("s1")
            c = cls_at(*spots["s1"]["map"])
            if cleared["t"] is None and c not in ("obstacle", "faded"):
                cleared["t"], cleared["dist"] = round(dt, 2), robot_dist("s1")

        ok2 = goto(a.a, watch_s1)
        verdicts["2_remember"].update(plan_clear_at_start=cleared["plan0"], cleared_after_s=cleared["t"],
                                      cleared_robot_dist=cleared["dist"], arrived=ok2[2] < 0.3,
                                      class_at_end=cls_at(*spots["s1"]["map"]))
        note(f"2 remember: {json.dumps(verdicts['2_remember'])}")
    truth_stats()

    # ---- 3 react: a shoe put down ~2 m ahead of the moving robot ---------------------------------------------------
    placed["s2"] = False
    route3 = {"pts": None}

    def drop_s2(dt):
        rw = route_world()
        if rw and route3["pts"] is None and dt > 1.0:
            route3["pts"] = rw[0]
        if placed["s2"]:
            return
        if rw and rw[1] >= 4.0 and st["truth"][5] > 0.8:
            placed["s2"] = put("s2", rw[0], 2.0)

    ok3 = goto(a.b, drop_s2)
    c3 = contacts()
    verdicts["3_react"] = dict(arrived=ok3[2] < 0.3, stats=c3["raw"],
                               put_at_dist=spots.get("s2", {}).get("robot_dist"),
                               put_at_speed=spots.get("s2", {}).get("robot_speed"),
                               class_at_spot=cls_at(*spots["s2"]["map"]) if "s2" in spots else None)
    note(f"3 react: {json.dumps(verdicts['3_react'])[:300]}")

    # ---- 4 move: the shoe goes to another spot on the way back ------------------------------------------------------
    if "s2" in spots:
        take("s2")
        wait(1.0)
        # the way back: once the leg's plan is there, the shoe goes on it 3-4.5 m ahead (before the robot gets there)
        moved = {"done": False}
        cl_old = {"t": None, "dist": None, "closest": None}

        def move_s2(dt):
            if not moved["done"]:
                rw = route_world(max_age=2.0)
                if rw and rw[1] >= 5.0:
                    pts = rw[0]
                    for ahead in (3.5, 4.0, 3.0, 4.5):
                        if put("s2b", pts, ahead):
                            d_old = math.dist(spots["s2b"]["map"], spots["s2"]["map"])
                            spots["s2b"]["from_old"] = round(d_old, 2)
                            break
                    moved["done"] = True
            c = cls_at(*spots["s2"]["map"])
            dd = robot_dist("s2")
            if dd is not None and (cl_old["closest"] is None or dd < cl_old["closest"]):
                cl_old["closest"] = dd
            if cl_old["t"] is None and c not in ("obstacle", "faded"):
                cl_old["t"], cl_old["dist"] = round(dt, 2), robot_dist("s2")

        ok4 = goto(a.a, move_s2)
        c4 = contacts()
        verdicts["4_move"] = dict(arrived=ok4[2] < 0.3, stats=c4["raw"], old_cleared_after_s=cl_old["t"],
                                  old_cleared_robot_dist=cl_old["dist"], old_class_end=cls_at(*spots["s2"]["map"]),
                                  old_closest_robot_dist=cl_old["closest"],
                                  new_class_end=cls_at(*spots["s2b"]["map"]) if "s2b" in spots else None,
                                  new_from_old=spots.get("s2b", {}).get("from_old"))
        note(f"4 move: {json.dumps(verdicts['4_move'])[:400]}")

    # ---- 5 fade: out of sight past fade_time, then passed again -----------------------------------------------------
    if "s2b" in spots:
        wait(float(a.fade) + 15.0)
        g = st["grid"]
        val = None
        if g is not None:
            res, ox, oy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
            arr = np.array(g.data, np.int8).reshape(g.info.height, g.info.width)
            mx, my = spots["s2b"]["map"]
            i, j = int((my - oy) / res), int((mx - ox) / res)
            sub = arr[i - 3:i + 4, j - 3:j + 4]
            val = int(sub.max()) if sub.size else None
        verdicts["5_fade"] = dict(class_after_wait=cls_at(*spots["s2b"]["map"]), grid_value=val)
        seen_again = {"t": None}

        def watch_fade(dt):
            c = cls_at(*spots["s2b"]["map"])
            if seen_again["t"] is None and c == "obstacle":
                seen_again["t"], seen_again["dist"] = round(dt, 2), robot_dist("s2b")

        truth_stats()
        ok5 = goto(a.b, watch_fade)
        c5 = contacts()
        verdicts["5_fade"].update(arrived=ok5[2] < 0.3, seen_again_after_s=seen_again["t"],
                                  seen_again_dist=seen_again.get("dist"), stats=c5["raw"])
        note(f"5 fade: {json.dumps(verdicts['5_fade'])[:400]}")

    # ---- 6 person: legs on the route, then gone ---------------------------------------------------------------------
    fired = {"done": False, "where": None, "ok": False}

    def person(dt):
        if fired["done"]:
            return
        rw = route_world()
        if rw and rw[1] >= 4.0 and st["truth"][5] > 0.3:
            rep = ctl(dict(person_event=dict(kind="stand", plan=rw[0])))
            fired["done"], fired["ok"] = True, bool(rep.get("ok"))
            note(f"person stands: {json.dumps(rep)[:200]}", rep=rep)
            # the spot: 2 m along the route
            pts, acc = rw[0], 0.0
            for p, q in zip(pts[:-1], pts[1:]):
                acc += math.dist(p, q)
                if acc >= 2.0:
                    fired["where"] = q
                    break

    note(f"people 1: {json.dumps(ctl(dict(people=1)))[:120]}")   # person_event moves one of the house's people
    wait(2.0)
    truth_stats()
    ok6 = goto(a.b if "s2b" in spots and verdicts.get("5_fade", {}).get("arrived") is False else a.a, person)
    wait(12.0)
    if fired["ok"] and fired["where"] is not None:
        spots["person"] = dict(world=fired["where"], map=[round(v, 3) for v in to_map(*fired["where"])], kind="person",
                               obj=None, t=None)
    stats6 = truth_stats()
    ctl(dict(people=0))
    verdicts["6_person"] = dict(arrived=ok6[2] < 0.3, stats=stats6, fired=fired["ok"],
                                class_at_spot_end=cls_at(*spots["person"]["map"], r=0.5) if "person" in spots else None,
                                nav_grid_at_spot_end=grid_at(*spots["person"]["map"], 0.5) if "person" in spots else None)
    note(f"6 person: {json.dumps(verdicts['6_person'])}")

    with open(out / "log.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(st["rows"][0].keys()))
        w.writeheader()
        w.writerows(st["rows"])
    (out / "memory.json").write_text(json.dumps(dict(args=vars(a), spots=spots, verdicts=verdicts, events=events,
                                                     series=series), indent=1))
    print(json.dumps(verdicts, indent=1), flush=True)
    node.destroy_node()
    rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--a", default="living room")
    ap.add_argument("--b", default="dining table")
    ap.add_argument("--places", default="home_loc")
    ap.add_argument("--fade", type=float, default=45.0, help="s: height_map fade_time for the run (robot.yaml 300)")
    ap.add_argument("--probe", type=int, default=0, help="N legs B, A, B ... with nothing put down (diagnosis)")
    ap.add_argument("--speed", choices=("slow", "medium", "fast"))
    run(ap.parse_args())


if __name__ == "__main__":
    sys.exit(main())
