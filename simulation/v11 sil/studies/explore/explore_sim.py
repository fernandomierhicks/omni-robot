"""Offline Explore: omni_console.explore.frontier_goal on a map revealed by a ray-cast lidar over the drawn home map
(ros/maps/home.pgm, the map frame), the robot walking the shortest passable path at a constant speed. The mission's
loop as in missions._explore_tick: plan when no goal; while driving, every 2 s re-plan once the goal's surroundings are
seen (still_open), switch if the new goal is > 0.3 m away; reached within 0.3 m -> reached list; no path -> blacklist;
the second pass. Compares goal-picking rules quickly; not a substitute for the sim.
python explore_sim.py [--v 1.3] [--overhead 1.0] [--set NAME=VALUE ...] [--plot out.png]"""
import argparse, json, math, os, sys, time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.sparse.csgraph import dijkstra

ROOT = Path(__file__).resolve().parents[4]                    # the repo (this is simulation/v11 sil/studies/explore)
RUNS = Path(os.environ.get("OMNI_EXPLORE_RUNS", "C:/Users/ferna/explore_runs"))   # the sim runs, outside Dropbox
sys.path.insert(0, str(ROOT / "ros/src/omni_console"))
import omni_console.explore as ex  # noqa: E402
from matplotlib.path import Path as MPath  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--v", type=float, default=1.3, help="m/s average driving speed")
ap.add_argument("--overhead", type=float, default=1.0, help="s per new goal (plan, turn, accelerate)")
ap.add_argument("--range", type=float, default=12.0)
ap.add_argument("--set", action="append", default=[], help="explore module constant or ExploreParams field")
ap.add_argument("--start", default="0,0")
ap.add_argument("--seed", type=int, default=-1, help=">= 0: start jittered 0.3 m, 20% of rays dropped, speed varied")
ap.add_argument("--plot", default="")
ap.add_argument("--quiet", action="store_true")
ap.add_argument("--no-settle", action="store_true", help="ROOM_COMMIT without driving the room's last goal to the end")
ap.add_argument("--trace", action="store_true", help="print every goal: rooms, the room's size, leaving")
ap.add_argument("--furniture", default=str(RUNS / "ex7"), help="an Explore run whose SLAM map's occupied cells add furniture ('' none)")
ap.add_argument("--flat", action="store_true", help="every door entry costs DOOR_COST (the rule before Nov 28)")
ap.add_argument("--old-handoff", action="store_true", help="a hand-off counts reached (before Nov 28's passed)")
ap.add_argument("--handoff", type=float, default=1.0, help="m: the mission's hand-off (EXPLORE_HANDOFF; 0 off): within it the "
                "next goal is planned with this one counted reached and sent while the robot rolls on")
a = ap.parse_args()

params = ex.ExploreParams()
for kv in a.set:
    k, v = kv.split("=")
    if hasattr(params, k):
        setattr(params, k, float(v))
    else:
        assert hasattr(ex, k), k
        setattr(ex, k, float(v))

meta = {l.split(":")[0].strip(): l.split(":", 1)[1].strip() for l in (ROOT / "ros/maps/home.yaml").read_text().splitlines()
        if ":" in l}
res = float(meta["resolution"])
org = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
img = np.array(Image.open(ROOT / "ros/maps" / meta["image"]))[::-1]
t_occ = ndimage.binary_dilation(img < 50)                      # 15 cm walls: rays leaked through the drawn 5 cm ones
if a.furniture:
    fi = json.load(open(a.furniture + "/map_info.json"))
    fm = np.load(a.furniture + "/map.npy")
    yy0, xx0 = np.mgrid[0:img.shape[0], 0:img.shape[1]]
    fj = np.floor((org[0] + (xx0 + 0.5) * res - fi["ox"]) / fi["res"]).astype(int)
    fi_ = np.floor((org[1] + (yy0 + 0.5) * res - fi["oy"]) / fi["res"]).astype(int)
    okf = (fi_ >= 0) & (fj >= 0) & (fi_ < fm.shape[0]) & (fj < fm.shape[1])
    fo = np.zeros(img.shape, bool)
    fo[okf] = fm[fi_[okf], fj[okf]] >= 65
    t_occ |= fo & (img > 250) & (ndimage.distance_transform_edt(img >= 50) * res > 0.15)   # off the walls: furniture
t_free = (img > 250) & ~t_occ
if a.flat:
    _wd = ex.walk_dist
    ex.walk_dist = lambda g, nodes, wd, src, home=None: _wd(g, nodes, wd, src, None)
H, W = img.shape
rooms = json.load(open(ROOT / "ros/maps/home.places.json"))["rooms"]
polys = {k: MPath(np.array(v)) for k, v in rooms.items()}
# the den (off limits, doors shut in the runs): its floor walled off
den = [k for k in polys if "den" in k]
yy, xx = np.mgrid[0:H, 0:W]
cx, cy = org[0] + (xx + 0.5) * res, org[1] + (yy + 0.5) * res
pts = np.c_[cx.ravel(), cy.ravel()]
for k in den:
    inside = polys[k].contains_points(pts).reshape(H, W)
    edge = inside & ndimage.binary_dilation(~inside)
    t_occ |= edge
    t_free &= ~inside


def room(p):
    for k, P in polys.items():
        if P.contains_point(p):
            return k
    return None


known = np.full((H, W), -1, np.int8)
NR = 720
ang = np.linspace(-math.pi, math.pi, NR, endpoint=False)
steps = np.arange(0.0, a.range, res * 0.5)


def scan(x, y):
    px = x + np.cos(ang)[:, None] * steps[None, :]
    py = y + np.sin(ang)[:, None] * steps[None, :]
    c = np.floor((px - org[0]) / res).astype(int)
    r = np.floor((py - org[1]) / res).astype(int)
    out = (c < 0) | (r < 0) | (c >= W) | (r >= H)
    c, r = np.clip(c, 0, W - 1), np.clip(r, 0, H - 1)
    hit = t_occ[r, c] | out
    first = np.where(hit.any(1), hit.argmax(1), len(steps))
    for k in range(NR):
        if a.seed >= 0 and rng.random() < 0.2:
            continue
        f = first[k]
        rr, cc = r[k, :f], c[k, :f]
        known[rr, cc] = np.where(known[rr, cc] == 100, 100, 0)
        if f < len(steps) and not out[k, f]:
            known[r[k, f], c[k, f]] = 100


def grid():
    return ex.Grid(known.copy(), res, org[0], org[1])


def path_to(x, y, gx, gy):
    """The shortest path over known free floor 0.25 m from walls (Nav2's robot radius), or None."""
    occ = known >= ex.OCC_MIN
    free = (known >= 0) & (known <= ex.FREE_MAX)
    nodes = free & (ndimage.distance_transform_edt(~occ) * res >= 0.25)
    if not nodes.any():
        return None
    _, nidx = ndimage.distance_transform_edt(~nodes, return_indices=True)
    def snap(px, py):
        r, c = int((py - org[1]) / res), int((px - org[0]) / res)
        return int(nidx[0][r, c]), int(nidx[1][r, c])
    t = snap(gx, gy)
    lab, _ = ndimage.label(nodes, structure=ex.EIGHT)          # start on the goal's component if it's near the robot
    same = lab == lab[t]
    sd, sidx = ndimage.distance_transform_edt(~same, return_indices=True)
    r0, c0 = int((y - org[1]) / res), int((x - org[0]) / res)
    if sd[r0, c0] * res > 1.5:                                 # within 1.5 m: the mission backs out along its trail to
        return None                                           # where Nav2 can plan (BACKOUT_*)
    s = (int(sidx[0][r0, c0]), int(sidx[1][r0, c0]))
    gm, idx = ex._graph(ex.Grid(known, res, org[0], org[1]), nodes, None, None)
    d, pred = dijkstra(gm, directed=True, indices=int(idx[s]), return_predecessors=True)
    ti = int(idx[t])
    if not math.isfinite(d[ti]):
        return None
    rc = np.argwhere(nodes)                                   # node index -> cell (row-major order = np.nonzero order)
    out, k = [], ti
    while k >= 0:
        out.append((org[0] + (rc[k][1] + 0.5) * res, org[1] + (rc[k][0] + 0.5) * res))
        k = pred[k]
    return out[::-1]


def travel_heading():
    """The replay's way of travel: from the trail's point 0.6 m back (missions._travel_heading)."""
    for _, px_, py_ in reversed(trail):
        if math.hypot(x - px_, y - py_) >= 0.6:
            return math.atan2(y - py_, x - px_)
    return None

sx, sy = map(float, a.start.split(","))
rng = np.random.default_rng(max(a.seed, 0))
if a.seed >= 0:
    sx, sy = sx + rng.uniform(-0.3, 0.3), sy + rng.uniform(-0.3, 0.3)
x, y, yaw = sx, sy, 0.0
start = (sx, sy, 0.0)
scan(x, y)
t, dist, plan_s, n_goals = 0.0, 0.0, 0.0, 0
blacklist, reached, second = [], [], False
passed = []
room_xy, done = None, set()                                  # depth-first by room (ROOM_COMMIT)
trail = [(t, x, y)]
goal, path, t_goal, t_check = None, None, 0.0, 0.0
goal_rooms = []
wall0 = time.time()
while t < 1800:
    if (a.handoff > 0 and goal is not None and t - t_goal > 1.0 and t >= t_check
            and math.hypot(goal[0] - x, goal[1] - y) < a.handoff
            and (a.old_handoff or not any(math.hypot(goal[0] - p_[0], goal[1] - p_[1]) < params.reached_r for p_ in passed))):
        t_check = t + 1.0                                     # missions._explore_tick's hand-off
        if a.old_handoff:
            g2, _ = ex.frontier_goal(grid(), (x, y, yaw), start, params, blacklist, reached + [goal[:2]])
        else:
            g2, i2 = ex.frontier_goal(grid(), (x, y, yaw), start, params, blacklist, reached, passed + [goal[:2]],
                                      room_xy=room_xy or start[:2], done=done, heading=travel_heading())
            if i2.get("leaving") and not a.no_settle:         # the room's last goal: driven to the end
                g2 = None
            elif i2.get("leaving"):
                done |= i2.get("room", set())
                room_xy = g2[:2]
        if g2 is not None and math.hypot(g2[0] - goal[0], g2[1] - goal[1]) >= 0.3:
            p2 = path_to(x, y, g2[0], g2[1])
            if p2 is not None:
                (reached if a.old_handoff else passed).append(goal[:2])
                goal, path, t_goal = g2, p2, t
                goal_rooms.append(room(g2[:2]) or "-")
                n_goals += 1
    need = goal is None
    seen = goal is not None and t - t_goal > 2.0 and t >= t_check and not ex.still_open(grid(), goal)
    if need or seen:
        t_check = t + 1.0
        w0 = time.time()
        rk = dict(room_xy=room_xy or start[:2], done=done, heading=travel_heading())
        g, info = ex.frontier_goal(grid(), (x, y, yaw), start, params, blacklist, reached, passed, **rk)
        if g is None and blacklist and not second:
            second, blacklist = True, []
            g, info = ex.frontier_goal(grid(), (x, y, yaw), start, params, (), reached, passed, **rk)
        plan_s += time.time() - w0
        if info.get("room_xy") is not None:
            room_xy = info["room_xy"]
        if g is None:
            if not a.quiet:
                print(f"   t {t:.0f}: nothing left ({info.get('frontiers')} openings counted, {len(blacklist)} skipped)")
            break
        if info.get("leaving") and goal is not None and not a.no_settle:
            g = goal                                          # the room's last goal: driven to the end first
        if goal is None or math.hypot(g[0] - goal[0], g[1] - goal[1]) >= 0.3:
            if info.get("leaving"):
                done |= info.get("room", set())
                room_xy = g[:2]
            if a.trace:
                print(f"   t {t:4.0f} at {room((x, y)) or '-':14s} goal {room(g[:2]) or '-':14s} room {info.get('room_m2')} m2"
                      f"{'  LEAVES' if info.get('leaving') else ''}  openings {info.get('frontiers')}")
            p = path_to(x, y, g[0], g[1])
            if p is None:
                if not a.quiet:
                    print(f"   t {t:.0f}: no path to ({g[0]:.1f}, {g[1]:.1f}) from ({x:.1f}, {y:.1f}): skipped")
                blacklist.append(g[:2])
                goal = None
                continue
            goal, path, t_goal = g, p, t
            goal_rooms.append(room(g[:2]) or "-")
            t += a.overhead
            n_goals += 1
    # drive 1 s along the path
    left = a.v * (rng.uniform(0.7, 1.1) if a.seed >= 0 else 1.0)
    while left > 0 and path:
        nx, ny = path[0]
        dd = math.hypot(nx - x, ny - y)
        if dd <= left:
            x, y, left = nx, ny, left - dd
            dist += dd
            path.pop(0)
        else:
            x += (nx - x) / dd * left
            y += (ny - y) / dd * left
            dist += left
            left = 0
    t += 1.0
    scan(x, y)
    trail.append((t, x, y))
    if goal is not None and (not path or math.hypot(goal[0] - x, goal[1] - y) < 0.3):
        reached.append(goal[:2])
        goal = None
floor = float(((known == 0) & t_free).sum() / t_free.sum())
# room entries
seq = []
for tt, px, py in trail:
    r = room((px, py))
    if r is None:
        continue
    if seq and seq[-1][0] == r:
        seq[-1][2] = tt
    else:
        seq.append([r, tt, tt])
seq = [s for s in seq if s[2] - s[1] >= 1.5]
merged = []
for s in seq:
    if merged and merged[-1][0] == s[0]:
        continue
    merged.append(s)
ent = {}
for s in merged:
    ent[s[0]] = ent.get(s[0], 0) + 1
rev = sum(n - 1 for n in ent.values())
from goals import goal_revisits, reversals  # noqa: E402
grev, gseq = goal_revisits(goal_rooms)
uturns = reversals([(px_, py_) for _, px_, py_ in trail])
print(f"{' '.join(a.set) or 'baseline'}: time {t:.0f} s, path {dist:.0f} m, goals {n_goals}, floor {floor:.3f}, "
      f"revisits {rev}, goal revisits {grev}, U-turns {uturns}, plan {plan_s:.1f} s cpu ({time.time() - wall0:.0f} s wall)")
if not a.quiet:
    print("   order:", " > ".join(s[0] for s in merged))
    print("   goal rooms:", " > ".join(gseq))
if a.plot:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 9))
    ext = [org[0], org[0] + W * res, org[1], org[1] + H * res]
    ax.imshow(np.where(known < 0, 0.5, np.where(known >= 65, 0.0, 1.0)), origin="lower", extent=ext, cmap="gray")
    tr = np.array(trail)
    ax.plot(tr[:, 1], tr[:, 2], "-", color="tab:red", lw=1)
    ax.set_title(f"{' '.join(a.set) or 'baseline'}: {t:.0f} s, {dist:.0f} m")
    fig.savefig(a.plot, dpi=90)
