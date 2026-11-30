"""omni_cpp's racing line (racing_line.hpp: omni::OmniFollower's fastest line through a known map) through
test/core_check.cpp's "line" core. No Python twin: the checks are its distance field and speed law worked by hand,
and the line it finds on small made-up maps.
    & $py -m pytest -q ros/src/omni_cpp/test/test_racing_line.py
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from test_cores import run

RES = 0.05
V, A_ACC, A_BRK, A_LAT, CMIN, SHIFT, GR, GB, BUDGET = 3.5, 2.5, 2.0, 2.5, 0.30, 1.2, 0.24, 0.15, 400.0
CFG = f"cfg {V} {A_ACC} {A_BRK} {A_LAT} {CMIN} {SHIFT} {GR} {GB} {BUDGET}"


def grid_cmd(occ: np.ndarray, ox: float = 0.0, oy: float = 0.0) -> list[str]:
    h, w = occ.shape
    return [f"grid {w} {h} {RES} {ox} {oy}", " ".join("1" if v else "0" for v in occ.ravel())]


def room(w_m: float, h_m: float) -> np.ndarray:
    """A walled box w_m x h_m (the walls one cell thick on the rim)."""
    h, w = int(round(h_m / RES)), int(round(w_m / RES))
    occ = np.zeros((h, w), bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    return occ


def cells(x: float, y: float) -> tuple[int, int]:
    return int(y / RES), int(x / RES)


def l_corridor() -> np.ndarray:
    """A 1.2 m wide L: east along y 0.6-1.8 for 6 m, then north along x 4.8-6.0 to y 6 (a 6 x 6 m box)."""
    n = int(round(6.0 / RES))
    occ = np.ones((n, n), bool)
    y0, y1, x0, x1, xe, yn = (int(round(v / RES)) for v in (0.6, 1.8, 0.05, 4.8, 5.95, 5.95))
    occ[y0:y1, x0:xe] = False                 # the hall
    occ[y0:yn, x1:xe] = False                 # the leg
    return occ


def plan_line(pts) -> str:
    return " ".join(f"{x} {y}" for x, y in pts)


def run_plan(occ, pts, v0=(0.0, 0.0)):
    out = run("line", grid_cmd(occ) + [CFG, f"plan {v0[0]} {v0[1]}", plan_line(pts)])
    t, t_plan, n, moves = (float(v) for v in out[0].split()[:4])
    xy = np.array([float(v) for v in out[1].split()]).reshape(-1, 2)
    vlim = np.array([float(v) for v in out[2].split()])
    v = np.array([float(v) for v in out[3].split()])
    return t, t_plan, int(n), int(moves), xy, vlim, v


def test_the_distance_field_is_the_distance_to_the_nearest_wall_cell():
    occ = room(4.0, 3.0)
    out = run("line", grid_cmd(occ) + ["at 2.0 1.5", "at 0.5 1.5", "at 2.0 0.3", "at -1 -1"])
    # cell centres: the west wall's at x 0.025; a point is its distance less half a cell
    # midway between two walls the bilinear field reads up to half a cell low (the safe way)
    assert float(out[0]) == pytest.approx(1.5 - 0.05, abs=0.03)
    assert float(out[1]) == pytest.approx(0.5 - 0.05, abs=0.01)
    assert float(out[2]) == pytest.approx(0.3 - 0.05, abs=0.01)
    assert float(out[3]) == 0.0                               # off the map: no clearance


def test_free_distance_is_where_the_circle_meets_the_wall_ahead():
    occ = room(6.0, 3.0)
    out = run("line", grid_cmd(occ) + ["free 1.0 1.5 1 0 0.24 10", "free 1.0 1.5 -1 0 0.24 10", "free 3 1.5 0 1 0.24 0.5"])
    assert float(out[0]) == pytest.approx(6.0 - 0.05 - 1.0 - 0.24, abs=0.03)
    assert float(out[1]) == pytest.approx(1.0 - 0.05 - 0.24, abs=0.03)
    assert float(out[2]) == 0.5                               # nothing within max: max


def test_the_guard_law_is_mode_managers():
    out = run("line", [CFG] + [f"gspeed {f}" for f in (0.1, 0.15, 0.5, 1.15, 3.0)])
    a, tau = 2.5, 0.10
    for f, v in zip((0.1, 0.15, 0.5, 1.15, 3.0), out):
        d = f - GB
        want = -a * tau + math.sqrt((a * tau) ** 2 + 2 * a * d) if d > 0 else 0.0
        assert float(v) == pytest.approx(want, abs=1e-9)


def test_a_straight_hall_stays_straight_and_reaches_top_speed():
    occ = room(16.0, 1.6)
    pts = [(0.5 + 0.1 * k, 0.8) for k in range(151)]          # 15 m down the middle
    t, t_plan, n, moves, xy, vlim, v = run_plan(occ, pts)
    assert np.max(np.abs(xy[:, 1] - 0.8)) < 0.02               # nothing to gain off the middle
    assert v.max() > 3.0                                       # the guard lets it run down a long hall
    assert t == pytest.approx(t_plan, rel=0.01)
    # the end: the guard's law brakes it for the wall beyond the goal as well as the goal
    assert v[-1] == 0.0


def test_an_l_corner_takes_a_wider_line_and_is_faster_than_the_plan():
    occ = l_corridor()
    # NavFn-like plan: along the hall's middle to the corner's inside, then up the leg's middle
    pts = [(0.4 + 0.1 * k, 1.2) for k in range(50)] + [(5.4, 1.2 + 0.1 * k) for k in range(1, 43)]
    t, t_plan, n, moves, xy, vlim, v = run_plan(occ, pts)
    assert moves > 0 and t < 0.95 * t_plan
    # every point keeps its clearance
    out = run("line", grid_cmd(occ) + [f"at {x} {y}" for x, y in xy])
    clear = np.array([float(c) for c in out])
    assert clear.min() >= CMIN - 0.02
    # it ends where the plan does
    assert np.allclose(xy[0], pts[0], atol=1e-6) and np.allclose(xy[-1], pts[-1], atol=1e-6)


def test_the_robots_way_now_shapes_the_start():
    occ = room(6.0, 6.0)
    pts = [(1.0 + 0.1 * k, 3.0) for k in range(41)]            # east, 4 m
    _, _, _, _, xy_rest, _, v_rest = run_plan(occ, pts)
    _, _, _, _, xy_n, _, v_n = run_plan(occ, pts, v0=(0.0, 1.5))   # already going north at 1.5 m/s
    assert v_rest[0] == 0.0 and v_n[0] > 0.0
    # going north it bends round: the first part of the line leans north of the straight plan
    assert xy_n[1:10, 1].mean() > 3.0 + 0.01


def test_the_follower_drives_along_the_lines_tangent():
    occ = room(16.0, 1.6)
    pts = [(0.5 + 0.1 * k, 0.8) for k in range(151)]
    out = run("line", grid_cmd(occ) + [CFG, "plan 0 0", plan_line(pts), "follow 0", "step 5.0 0.8 0",
                                       "step 5.0 0.9 0"])
    vx, vy, sp = (float(t) for t in out[4].split())
    assert vy == pytest.approx(0.0, abs=1e-6) and vx == pytest.approx(sp) and sp > 0.5
    vx2, vy2, sp2 = (float(t) for t in out[5].split())
    assert vy2 < 0.0 and vx2 > 0.0                             # 0.1 m off: along, and back onto it
    assert math.hypot(vx2, vy2) == pytest.approx(sp2, rel=1e-9)


def test_the_smooth_profile_limits_how_fast_the_speed_rises():
    """a_acc (Nov 27, the smooth profile): from rest the asked speed rises at most a_acc x period a step."""
    occ = room(16.0, 1.6)
    pts = [(0.5 + 0.1 * k, 0.8) for k in range(151)]
    steps = [f"step {2.0 + 0.0 * k} 0.8 0" for k in range(10)]
    out = run("line", grid_cmd(occ) + [CFG, "plan 0 0", plan_line(pts), "follow 0", "facc 1.0 0.05"] + steps)
    sp = [float(ln.split()[2]) for ln in out[4:]]
    assert sp[0] == pytest.approx(0.05) and all(b - a <= 0.05 + 1e-9 for a, b in zip(sp, sp[1:]))
    assert sp[-1] == pytest.approx(0.5)


def test_the_guards_law_never_plans_a_crawl():
    """guard_floor (Nov 27): a line straight at a wall, ending 0.3 m short of it: the guard's law alone would give
    its last points ~0 (the 0.05 floor: the robot crawled where transient costmap marks were); now never under the
    floor; the profile still brakes to rest at the goal."""
    occ = room(6.0, 3.0)
    pts = [(1.0 + 0.1 * k, 1.5) for k in range(46)]            # to x 5.5: 0.45 m short of the east wall (5.95)
    for floor, lo in ((0.0, 0.0), (0.5, 0.5)):
        out = run("line", grid_cmd(occ) + [f"{CFG} 100 {floor}", "plan 0 0", plan_line(pts)])
        vlim = np.array([float(v) for v in out[2].split()])
        v = np.array([float(x) for x in out[3].split()])
        assert vlim.min() >= lo - 1e-9 and v[-1] == 0.0
        if floor == 0.0:
            assert vlim.min() < 0.5                             # without it: under the floor (a crawl)


def test_a_narrow_door_is_driven_through_its_middle():
    """Nov 27: a 0.6 m doorway (narrower than 2 x clear_min) and a plan 0.12 m off its middle: the line goes through
    the middle (off it, the robot's side was inside the guard's margin of the jamb and it stood 40 s)."""
    occ = room(6.0, 3.0)
    j = int(round(3.0 / RES))
    occ[:, j] = True
    i0, i1 = int(round(1.2 / RES)), int(round(1.8 / RES))      # the door: y 1.2-1.8 (middle 1.5)
    occ[i0:i1, j] = False
    pts = [(1.0 + 0.1 * k, 1.62) for k in range(41)]           # along y 1.62, through the door off its middle
    t, t_plan, n, moves, xy, vlim, v = run_plan(occ, pts)
    at_door = xy[np.argmin(np.abs(xy[:, 0] - 3.025))]
    assert abs(at_door[1] - 1.5) < 0.04


def sane(xy: np.ndarray, ds: float = 0.10) -> tuple[float, float]:
    """The line's largest step (m) and sharpest turn between steps (degrees)."""
    d = np.diff(xy, axis=0)
    step = np.hypot(d[:, 0], d[:, 1])
    a, b = d[:-1], d[1:]
    cos = np.sum(a * b, axis=1) / np.maximum(np.hypot(a[:, 0], a[:, 1]) * np.hypot(b[:, 0], b[:, 1]), 1e-9)
    return float(step.max()), float(np.degrees(np.arccos(np.clip(cos, -1, 1))).max())


def test_a_frontier_goal_against_unknown_space_does_not_hook_the_line():
    """Nov 28 (home Fast Explore ex12): a frontier goal lies against unknown space (an obstacle to the line's grid, but
    never inflated by Nav2), so the plan's last points have 0.03-0.1 m of clearance. Pinned one by one to the
    'middle' of passages they aren't in, they hooked the line back 0.27 m, and further on zig-zagged it 0.6-1.2 m;
    the follower ran a 0.6 m limit cycle on it for 45 s. Here: a room, a 90 degree route north into an alcove
    of unknown (walled) space ending at its edge."""
    occ = room(6.0, 6.0)
    # the unknown: everything north of y 4.5 except a 1.2 m wide strip x 4.0-5.2 reaching to y 4.9, with a ragged edge
    occ[int(4.5 / RES):, :] = True
    occ[int(4.5 / RES):int(4.9 / RES), int(4.0 / RES):int(5.2 / RES)] = False
    for c in range(int(4.0 / RES), int(5.2 / RES), 3):
        occ[int(4.85 / RES), c] = False
        occ[int(4.8 / RES) + (c % 2), c] = True
    pts = [(0.6 + 0.05 * k, 1.5) for k in range(80)] + [(4.6, 1.5 + 0.05 * k) for k in range(1, 67)]
    t, t_plan, n, moves, xy, vlim, v = run_plan(occ, pts, v0=(1.0, 0.0))
    out = run("line", grid_cmd(occ) + [CFG, "plan 1.0 0.0", plan_line(pts)])
    folded = int(float(out[0].split()[4]))
    step, turn = sane(xy)
    assert folded == 0 and step <= 0.25 and turn < 60.0
    assert t <= t_plan + 1e-6


def test_points_beside_a_row_of_posts_are_not_pinned_across_them():
    """A 0.55 m passage (clearance under clear_min: its points are pinned to the middle) beside a row of chair-leg
    posts 0.25 m apart with a wider passage beyond: the gaps between posts keep 0.1 m of clearance, so a search for
    the best clearance out to max_shift found the far passage for some points and not their neighbours (the
    saw-tooth). Pins stay in their own passage now."""
    occ = room(8.0, 3.0)
    yw = int(round(0.95 / RES))                                # a wall along y 0.95: the near passage y 0.95-1.5
    occ[yw, :] = True
    for x in np.arange(0.5, 7.5, 0.25):                        # the posts along y 1.5; the far passage y 1.5-2.15
        occ[int(round(1.5 / RES)), int(round(x / RES))] = True
    occ[int(round(2.15 / RES)):, :] = True
    pts = [(0.6 + 0.05 * k, 1.22) for k in range(137)]
    t, t_plan, n, moves, xy, vlim, v = run_plan(occ, pts)
    step, turn = sane(xy)
    assert step <= 0.15 and turn < 30.0
    assert np.all(xy[1:-1, 1] < 1.5)                           # never across the posts
