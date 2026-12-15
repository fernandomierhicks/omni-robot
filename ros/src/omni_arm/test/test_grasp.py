"""The grasp planner (omni_arm/grasp.py, Dec 9): synthetic close looks (boxes on a floor seen from a camera: their
visible faces, the floor round them, the shadows behind them) against what a grasp on them should be."""

import math
from pathlib import Path

import numpy as np
import pytest

from omni_arm import grasp as gr
from omni_arm.kinematics import DOWN, ArmConfig, ArmKinematics, config_path

PEN = Path(__file__).resolve().parents[4] / "characterization" / "arm" / "robot_arm_pen.json"
CAM = np.array([0.10, 0.0, 0.30])              # the camera over the arm's riser, looking ahead and down
SEED = np.array([0.0, -0.3, 1.3, 1.2, 0.0, -0.17])


@pytest.fixture(scope="module")
def robot():
    return ArmKinematics(ArmConfig(config_path("d435")))


@pytest.fixture(scope="module")
def pen():
    if not PEN.exists():
        pytest.skip("no pen config")
    return ArmKinematics(ArmConfig(PEN))


def _hidden(P, boxes, cam=CAM):
    """Each point's ray to the camera passes through a box (slab test), the point's own box's faces excepted."""
    out = np.zeros(len(P), bool)
    for (x, y, L, W, H, yaw) in boxes:
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, s], [-s, c]])
        p0 = np.c_[(P[:, :2] - (x, y)) @ R.T, P[:, 2]]
        c0 = np.r_[R @ (cam[:2] - (x, y)), cam[2]]
        d = c0 - p0
        lo, hi = np.array([-L / 2, -W / 2, 0.0]), np.array([L / 2, W / 2, H])
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2 = (lo - p0) / d, (hi - p0) / d
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        out |= (tmax > np.maximum(tmin, 1e-3)) & (tmin < 1.0)
    return out


def look(boxes, centre, step=0.002):
    """The close look's points (x, y, height) round centre: the floor and every box's faces the camera sees."""
    a = np.arange(-0.15, 0.15, step)
    X, Y = np.meshgrid(a + centre[0], a + centre[1], indexing="ij")
    parts = [np.c_[X.ravel(), Y.ravel(), np.zeros(X.size)]]
    for (x, y, L, W, H, yaw) in boxes:
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = np.meshgrid(np.arange(-L / 2, L / 2 + 1e-9, step), np.arange(-W / 2, W / 2 + 1e-9, step), indexing="ij")
        top = np.c_[x + c * u.ravel() - s * v.ravel(), y + s * u.ravel() + c * v.ravel(), np.full(u.size, H)]
        sides = []
        for (ax, half, other, ohalf) in ((0, L / 2, 1, W / 2), (1, W / 2, 0, L / 2)):
            for sg in (-1, 1):
                w_, z_ = np.meshgrid(np.arange(-ohalf, ohalf + 1e-9, step), np.arange(0, H, step), indexing="ij")
                loc = np.zeros((w_.size, 2))
                loc[:, ax], loc[:, other] = sg * half, w_.ravel()
                sides.append(np.c_[x + c * loc[:, 0] - s * loc[:, 1], y + s * loc[:, 0] + c * loc[:, 1], z_.ravel()])
        parts += [top] + sides
    P = np.vstack(parts)
    inside = np.zeros(len(P), bool)
    for (x, y, L, W, H, yaw) in boxes:                 # floor under a box
        c, s = math.cos(yaw), math.sin(yaw)
        d = P[:, :2] - (x, y)
        inside |= (np.abs(d @ (c, s)) < L / 2 - 1e-4) & (np.abs(d @ (-s, c)) < W / 2 - 1e-4) & (P[:, 2] < 1e-4)
    P = P[~inside]
    return P[~_hidden(P + np.array([0, 0, 1e-4]) + 1e-4 * (CAM - P) / np.linalg.norm(CAM - P, axis=1)[:, None], boxes)]


def plan(kin, boxes, centre, **kw):
    sc = gr.scene_from_points(look(boxes, centre), centre, CAM[:2])
    assert sc is not None
    return sc, gr.plan(kin, sc, SEED, gr.GraspParams(**kw.pop("params", {})), **kw)


def test_a_cube_is_closed_square_fingers_down(robot):
    sc, gs = plan(robot, [(0.33, 0.0, 0.04, 0.04, 0.04, 0.3)], (0.33, 0.0))
    g = gs[0]
    assert g.top_down and 0.038 < g.width < 0.05 and g.terms["anti"] > 0.95
    turn = abs(math.remainder(g.yaw - 0.3, math.pi / 2))                # across a pair of faces
    assert turn < math.radians(10), math.degrees(g.yaw)
    assert g.line is not None and g.q_hover is not None and robot.clear(g.q)[0]
    # the tool point is the fixed finger's face, side_clear off the cube's side, 6 mm over the tips 5 mm up
    assert g.tool[2] == pytest.approx(0.005 + robot.cfg.pads["fingertip_below_tool"], abs=1e-3)



def test_grip_mid_holds_it_round_its_middle_height(robot):
    """Dec 14, the robot: his hand-placed grasp of a 47 mm rubber band ball (the fixed finger beside it, the tool point
    at its middle height) held first time where the low one (fingertips 5 mm up) lost it three times."""
    box = [(0.33, 0.0, 0.043, 0.043, 0.047, 0.0)]
    _, low = plan(robot, box, (0.33, 0.0))
    _, mid = plan(robot, box, (0.33, 0.0), params=dict(grip_mid=0.5))
    g = mid[0]
    assert low[0].tool[2] == pytest.approx(0.005 + robot.cfg.pads["fingertip_below_tool"], abs=1e-3)
    assert g.top_down and g.tool[2] == pytest.approx(0.5 * 0.047, abs=0.004), g.tool
    # the fixed finger's face side_clear off its side: the closing jaw brings the ball to it
    assert abs(float(np.hypot(g.tool[0] - 0.33, g.tool[1])) - (0.0215 + 0.008)) < 0.006
    flat = [(0.33, 0.0, 0.04, 0.04, 0.015, 0.0)]                       # low things: the fingertips stay 5 mm up
    _, gs = plan(robot, flat, (0.33, 0.0), params=dict(grip_mid=0.5))
    assert gs[0].tool[2] < 0.013

def test_the_hidden_far_side_is_filled_in(robot):
    sc = gr.scene_from_points(look([(0.33, 0.0, 0.04, 0.04, 0.04, 0.0)], (0.33, 0.0)), (0.33, 0.0), CAM[:2])
    ii, jj = np.nonzero(sc.obj)
    X = sc.xy(np.stack([ii, jj], 1))
    assert np.ptp(X[:, 0]) == pytest.approx(0.04, abs=0.006) and np.ptp(X[:, 1]) == pytest.approx(0.04, abs=0.006)
    assert np.linalg.norm(sc.com - (0.33, 0.0)) < 0.004


def test_a_slanted_bar_is_closed_across_its_short_side(robot):
    yaw = 0.9
    sc, gs = plan(robot, [(0.33, 0.02, 0.13, 0.018, 0.018, yaw)], (0.33, 0.02))
    g = gs[0]
    assert g.width < 0.026, g.width
    assert abs(math.remainder(g.yaw - (yaw + math.pi / 2), math.pi)) < math.radians(15), math.degrees(g.yaw)
    assert g.terms["balance"] > 0.6                                     # near its middle, not at an end


def test_an_l_is_held_by_one_of_its_bars(robot):
    boxes = [(0.33, -0.02, 0.08, 0.02, 0.025, 0.0), (0.36, 0.01, 0.02, 0.06, 0.025, 0.0)]
    sc, gs = plan(robot, boxes, (0.34, 0.0))
    assert gs and gs[0].width < 0.026 and gs[0].terms["anti"] > 0.9


def test_a_neighbour_keeps_the_fingers_off_and_the_jaw_less_open(robot):
    # a second cube 18 mm beside it: the fixed finger never goes between them, and when the moving jaw goes that way
    # it opens no wider than the gap allows
    boxes = [(0.33, 0.0, 0.04, 0.04, 0.04, 0.0), (0.33, 0.058, 0.04, 0.04, 0.04, 0.0)]
    sc, gs = plan(robot, boxes, (0.33, 0.0))
    full = gr.gap_at(robot.cfg, robot.cfg.pads["gripper_open"])
    for g in gs:
        assert g.terms["room"] >= 0.002
        fixed = g.centre[:2] - g.o[:2] * (g.width / 2 + 0.008)
        assert not (fixed[1] > 0.02 and fixed[1] < 0.038), fixed     # not in the slot between them
    across = [g for g in gs if abs(g.o[1]) > 0.9]                     # closing across the slot
    assert all(g.gap < full for g in across if g.o[1] > 0)


def test_a_tall_thing_is_held_higher_up(robot):
    sc, gs = plan(robot, [(0.33, 0.0, 0.045, 0.045, 0.07, 0.0)], (0.33, 0.0))
    assert gs[0].tip > 0.015                                           # the palm clear of its top


def test_too_wide_is_not_tried(robot):
    # wider than the jaw takes every way across; its corners pinched across (45 deg contacts) would slip out
    sc, gs = plan(robot, [(0.33, 0.0, 0.09, 0.09, 0.03, 0.0)], (0.33, 0.0))
    assert gs == []


def test_a_tilted_grasp_reaches_past_the_fingers_down_reach(pen):
    sc, gs = plan(pen, [(0.48, 0.05, 0.04, 0.04, 0.04, 0.0)], (0.48, 0.05))
    assert gs and not gs[0].top_down and gs[0].pitch < 89.0
    g = gs[0]
    # the fingers lie in the arm's plane, the opening level across it, the fixed finger on the side it was scored for
    assert abs(g.o[2]) < 1e-9 and abs(g.a @ g.o) < 1e-6
    assert float(pen.opening(g.q) @ g.o) > math.cos(math.radians(3))
    assert np.linalg.norm(pen.tool(g.q)[:3, 3] - g.tool) < 0.003
    # nothing straight down there
    assert not [x for x in gs if x.top_down]


def test_a_missed_grasp_is_not_tried_again_first(robot):
    sc, gs = plan(robot, [(0.33, 0.0, 0.06, 0.03, 0.03, 0.0)], (0.33, 0.0))
    g = gs[0]
    tried = [(g.centre[0], g.centre[1], g.yaw, g.pitch)]
    sc, gs2 = plan(robot, [(0.33, 0.0, 0.06, 0.03, 0.03, 0.0)], (0.33, 0.0), tried=tried)
    h = gs2[0]
    same = (np.linalg.norm(h.centre[:2] - g.centre[:2]) < 0.012 and abs(math.remainder(h.yaw - g.yaw, math.pi))
            < math.radians(25) and h.pitch == g.pitch)
    assert not same


def test_the_reach_bound_never_turns_down_a_reachable_pose(robot, pen):
    rng = np.random.default_rng(3)
    for kin in (robot, pen):
        for _ in range(3000):
            q = rng.uniform(kin.lo, kin.hi)
            T = kin.tool(q)
            assert gr.reachable(kin, T[:3, 3], T[:3, 0]), q
        assert not gr.reachable(kin, [0.75, 0.0, 0.01], DOWN)


def test_ik_grasp_turns_the_roll_to_the_opening(pen):
    """Tilted, the roll turns the opening level across the arm's plane: one side or the other (the fixed finger on the
    far side here needs the roll at +-pi, past its range: None, and the planner takes the other side)."""
    for pitch in (75.0, 60.0, 45.0):
        pr = math.radians(pitch)
        a = np.array([math.cos(pr), 0.0, -math.sin(pr)])
        got = 0
        for side in (1.0, -1.0):
            o = np.array([0.0, side, 0.0])
            q = gr.ik_grasp(pen, [0.45, 0.0, 0.03], a, o, SEED)
            if q is None:
                continue
            got += 1
            assert pen.lo[4] <= q[4] <= pen.hi[4]
            assert float(pen.opening(q) @ o) > math.cos(math.radians(3))
            assert float(pen.tool(q)[:3, 0] @ a) > math.cos(math.radians(2.5))
            assert np.linalg.norm(pen.tool(q)[:3, 3] - (0.45, 0.0, 0.03)) < 0.003
        assert got >= 1, pitch


def test_close_psi_closes_only_left_right_fingers_down(robot):
    """Dec 14, his rule: the jaw closes along the robot's left-right only (base_link y), fingers straight down."""
    _, gs = plan(robot, [(0.34, 0.0, 0.05, 0.035, 0.04, 0.4)], (0.34, 0.0), params=dict(close_psi=math.pi / 2))
    assert gs
    for g in gs:
        assert g.top_down and abs(math.sin(g.yaw)) > 0.999, (g.pitch, math.degrees(g.yaw))
