"""omni_bringup's heading core (heading.py). Run from the repo root, Windows or WSL:
    & $py -m pytest -q ros/src/omni_bringup/test
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_bringup.heading import HeadingConfig, HeadingShaper, wrap     # noqa: E402


def drive(mode: str, course=(1.0, 0.0), seconds=4.0, plan=10.0, shaped=True, lag=0.03, nav_w=0.0, **kw):
    """Nav2 (20 Hz) holds a world course; the shaper republishes at 50 Hz; the firmware, `lag` s later, turns each
    body command into a world velocity with its own yaw every 1 ms. Returns the track [(t, x, y, yaw)]."""
    sh = HeadingShaper(HeadingConfig(mode=mode, lead=lag, **kw))
    x = y = yaw = 0.0
    wz = 0.0
    queue, cmd, track = [], (0.0, 0.0, 0.0), []
    for i in range(int(seconds * 1000)):
        t = i * 1e-3
        if i % 10 == 0:
            sh.on_odom(t, x, y, yaw, wz)
        if i % 1000 == 0:
            sh.on_plan(t, max(0.0, plan - math.hypot(x, y)))
        out = None
        if i % 50 == 0:                                   # Nav2: the course in the body frame at the current yaw
            c, s = math.cos(yaw), math.sin(yaw)
            out = sh.on_cmd(t, c * course[0] + s * course[1], -s * course[0] + c * course[1], nav_w)
            if not shaped:
                out = (c * course[0] + s * course[1], -s * course[0] + c * course[1], out[2])
        elif i % 20 == 0 and shaped:
            out = sh.step(t)
        if out is not None:
            queue.append((t + lag, out))
        while queue and queue[0][0] <= t:
            cmd = queue.pop(0)[1]
        c, s = math.cos(yaw), math.sin(yaw)
        x += (c * cmd[0] - s * cmd[1]) * 1e-3
        y += (s * cmd[0] + c * cmd[1]) * 1e-3
        wz = cmd[2]
        yaw = wrap(yaw + wz * 1e-3)
        track.append((t, x, y, yaw))
    return track


def test_free_passes_nav2_through():
    sh = HeadingShaper(HeadingConfig(mode="agnostic"))
    sh.on_odom(0.0, 0.0, 0.0, 0.3, 0.0)
    assert sh.on_cmd(0.0, 0.5, -0.2, 0.7) == (0.5, -0.2, 0.7)
    assert sh.step(0.01) is None                         # nothing of its own to publish


def test_forward_turns_the_face_to_the_course_and_keeps_it():
    tr = drive("forward", course=(0.0, 1.0))             # travelling +y, starting with the face along +x
    t, x, y, yaw = tr[-1]
    assert abs(math.degrees(wrap(yaw - math.pi / 2))) < 3.0
    assert abs(x) < 0.05 and y > 3.5                     # it kept its course while it turned
    t1 = next(p[0] for p in tr if abs(wrap(p[3] - math.pi / 2)) < math.radians(5))
    assert t1 < 2.0                                      # 90 deg at <= 90 deg/s, ramped


def test_axis_turns_the_nearest_body_axis_onto_the_course():
    """axis (Nov 27): travelling +y with the face along +x, the left side (+90 deg) is already on the course: no turn.
    At 60 deg off it turns 30 deg onto the nearest axis (the left side), not 60 to face it; within 45 + 10 deg it
    keeps the axis it has (no flip-flop at 45); a new drive picks the nearest."""
    tr = drive("axis", course=(0.0, 1.0))
    assert max(abs(p[3]) for p in tr) < math.radians(2.0)            # no turn: it drives sideways
    assert abs(tr[-1][1]) < 0.05 and tr[-1][2] > 3.5
    c = (math.cos(math.radians(60)), math.sin(math.radians(60)))
    t, x, y, yaw = drive("axis", course=c)[-1]
    assert abs(math.degrees(wrap(yaw - math.radians(-30)))) < 3.0     # its left side onto the 60 deg course
    c = (math.cos(math.radians(50)), math.sin(math.radians(50)))
    t, x, y, yaw = drive("axis", course=c)[-1]
    assert abs(math.degrees(wrap(yaw - math.radians(-40)))) < 3.0     # 50 deg: the left side is nearer (40 deg)
    # once it holds an axis, a course 52 deg off it (within 45 + 10) keeps that axis: no flip at 45
    sh = HeadingShaper(HeadingConfig(mode="axis", course_tau=0.0))     # the raw course: a step, not smoothed
    sh.on_odom(0.0, 0.0, 0.0, math.radians(30), 0.0)
    sh.on_cmd(0.0, 1.0, 0.0, 0.0)                                    # travelling along the face (30 deg)
    assert abs(math.degrees(wrap(sh.course(0.0) - math.radians(30)))) < 1e-6
    c52 = math.radians(52)
    sh.on_cmd(0.02, math.cos(c52), math.sin(c52), 0.0)                # the course now 52 deg off the face
    assert abs(math.degrees(wrap(sh.course(0.02) - math.radians(82)))) < 1e-6


def test_forward_faces_a_smoothed_course_not_each_commands():
    """Dec 2: the follower's direction jitters cycle to cycle (its correction from slam_toolbox's pose steps); forward
    faced each command's and wiggled. Nav2's course +-15 deg at random each 50 ms: the face holds within a few deg."""
    import random
    rnd = random.Random(3)

    def jittery(tau):
        sh = HeadingShaper(HeadingConfig(mode="forward", course_tau=tau))
        yaw, out, yaws = 0.0, (0.0, 0.0, 0.0), []
        for i in range(4000):                               # 4 s at 1 ms
            t = i * 1e-3
            if i % 10 == 0:
                sh.on_odom(t, 0.0, 0.0, yaw, out[2])
            if i % 1000 == 0:
                sh.on_plan(t, 10.0)
            if i % 50 == 0:
                a = math.radians(rnd.uniform(-15.0, 15.0))
                out = sh.on_cmd(t, 0.6 * math.cos(a - yaw), 0.6 * math.sin(a - yaw), 0.0)
            elif i % 20 == 0:
                out = sh.step(t) or out
            yaw = wrap(yaw + out[2] * 1e-3)
            if t > 1.0:
                yaws.append(math.degrees(yaw))
        return max(yaws) - min(yaws)

    raw, smooth = jittery(0.0), jittery(0.5)
    assert raw > 8.0                                        # the wiggle as it was
    assert smooth < 0.5 * raw and smooth < 6.0              # 10.8 -> 4.6 deg

    # with the path given (the follower's line along +x), the face holds the path's way whatever the commands do
    sh = HeadingShaper(HeadingConfig(mode="forward"))
    sh.set_path([(0.1 * k, 0.0) for k in range(100)])
    sh.on_odom(0.0, 1.0, 0.03, 0.0, 0.0)                    # 3 cm off the line
    sh.on_cmd(0.0, 0.6 * math.cos(0.4), 0.6 * math.sin(0.4), 0.0)   # the command 23 deg off it
    assert abs(sh.course(0.0)) < 1e-9
    sh.on_odom(0.0, 9.95, 0.0, 0.0, 0.0)                    # at the path's end: the command's way again
    assert sh.path_course() is None
    sh.on_odom(0.0, 5.0, 1.0, 0.0, 0.0)                     # 1 m off it: not the path's
    assert sh.path_course() is None


def test_spinning_spins_and_holds_the_course():
    tr = drive("spinning", seconds=4.0)
    turned = sum(abs(wrap(b[3] - a[3])) for a, b in zip(tr, tr[1:]))
    assert turned > math.radians(120) * 3.0              # ~4 s at 120 deg/s, less the ramp up
    t, x, y, yaw = tr[-1]
    assert abs(y) < 0.05 and x > 3.8                     # still on the straight line
    naive = drive("spinning", shaped=False)             # Nav2's 20 Hz body command held while spinning
    assert abs(naive[-1][2]) > 3 * abs(y)


def test_hands_the_turn_back_near_the_goal():
    sh = HeadingShaper(HeadingConfig(mode="spinning"))
    sh.on_odom(0.0, 0.0, 0.0, 0.0, 0.0)
    sh.on_plan(0.0, 3.0)
    sh.on_cmd(0.0, 0.5, 0.0, 0.1)
    assert sh.target_rate(0.0) == sh.cfg.spin_rate
    sh.on_plan(0.0, 0.3)                                 # under handback[0]: Nav2's own turn rate
    assert sh.target_rate(0.0) == 0.1
    sh.plan = None                                       # no plan: unknown distance, Nav2's rate
    assert sh.target_rate(0.0) == 0.1


def test_forward_turns_onto_the_goal_heading_before_arriving():
    """Nov 27: with the goal's heading from the plan, the face turns from the course to it over the last `settle` of
    the path and the shaper keeps the turn at the goal (Nav2 turned the robot in place at ~0.5 rad/s, 3-5 s a goal)."""
    sh = HeadingShaper(HeadingConfig(mode="forward", turn_max=math.radians(180)))
    x, yaw, t, dt = 0.0, 0.0, 0.0, 0.02
    goal_x, goal_yaw = 3.0, math.pi                       # driving +x to a goal facing back the way it came
    for _ in range(int(6.0 / dt)):
        left = max(0.0, goal_x - x)
        v = min(1.0, 1.2 * left)                          # Nav2 slows for the goal
        sh.on_odom(t, x, 0.0, yaw, sh.w_out)
        sh.on_plan(t, left, goal_yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        out = sh.on_cmd(t, c * v, -s * v, 0.3)            # Nav2 asks for its own slow turn: ignored near the goal
        x += (c * out[0] - s * out[1]) * dt
        yaw = wrap(yaw + out[2] * dt)
        t += dt
        if left < 0.2:
            assert abs(wrap(yaw - goal_yaw)) < math.radians(30)      # on the goal's heading as it comes in
    assert abs(wrap(yaw - goal_yaw)) < math.radians(3) and abs(x - goal_x) < 0.05
    sh.on_plan(t, 0.2, None)                              # no goal heading: Nav2's own rate near the goal, as before
    assert sh.target_rate(t) == 0.3


def _cross(mode, edge, yaw0=0.0, course=(1.0, 0.0), seconds=3.0, **kw):
    """Drive the course (world) at 0.5 m/s with the face starting at yaw0, an edge given; the yaw at the edge."""
    sh = HeadingShaper(HeadingConfig(mode=mode, turn_max=math.radians(180), **kw))
    sh.set_edges([edge])
    x = y = 0.0
    yaw, t, dt, at_edge = yaw0, 0.0, 0.02, None
    for _ in range(int(seconds / dt)):
        sh.on_odom(t, x, y, yaw, sh.w_out)
        sh.on_plan(t, 10.0)                               # a goal far away: the mode's own heading
        c, s = math.cos(yaw), math.sin(yaw)
        out = sh.on_cmd(t, 0.5 * (c * course[0] + s * course[1]), 0.5 * (-s * course[0] + c * course[1]), 0.4)
        x += 0.5 * course[0] * dt
        y += 0.5 * course[1] * dt
        yaw = wrap(yaw + out[2] * dt)
        t += dt
        if at_edge is None and x >= edge[0]:
            at_edge = yaw
    return at_edge


def test_square_crossing_turns_the_body_square_to_the_edge():
    """Nov 27: an edge's normal on a body axis when the robot reaches it, whatever the mode wanted."""
    edge = (1.0, -1.0, 1.0, 1.0, 0.03)                    # a 30 mm step across x = 1 (normal along x)
    yaw = _cross("spinning", edge)                         # spinning would sweep a wheel's axle onto it
    assert min(abs(wrap(yaw - k * math.pi / 2)) for k in range(4)) < math.radians(5)
    yaw = _cross("forward", edge, course=(math.cos(0.6), math.sin(0.6)))   # crossing 34 deg oblique, facing the course
    assert abs(wrap(yaw - 0.0)) < math.radians(5)           # turned to face the edge square (the nearest axis)
    low = (1.0, -1.0, 1.0, 1.0, 0.004)                      # under cross_height: left to the mode
    yaw = _cross("forward", low, course=(math.cos(0.6), math.sin(0.6)))
    assert abs(wrap(yaw - 0.6)) < math.radians(5)
    yaw = _cross("forward", edge, cross=False, course=(math.cos(0.6), math.sin(0.6)))
    assert abs(wrap(yaw - 0.6)) < math.radians(5)


def test_braking_for_the_goal_caps_the_speed_in_every_mode():
    """Nov 27: whatever Nav2 asks, the translation stays under sqrt(2 a (d - margin)), never under goal_v_min."""
    for mode in ("agnostic", "forward", "spinning"):
        sh = HeadingShaper(HeadingConfig(mode=mode))
        sh.on_odom(0.0, 0.0, 0.0, 0.0, 0.0)
        for left, want in ((3.0, 2.0), (0.8, math.sqrt(2 * 1.5 * 0.75)), (0.05, 0.15)):
            sh.on_plan(0.0, left)
            out = sh.on_cmd(0.0, 2.0, 0.0, 0.0)               # Nav2 at 2 m/s straight ahead
            assert abs(math.hypot(out[0], out[1]) - want) < 1e-9, (mode, left)
    sh = HeadingShaper(HeadingConfig(mode="agnostic", goal_brake=0.0))
    sh.on_plan(0.0, 0.1)
    assert sh.on_cmd(0.0, 2.0, 0.0, 0.0) == (2.0, 0.0, 0.0)     # off


def test_forward_leaves_a_slow_robot_to_nav2():
    sh = HeadingShaper(HeadingConfig(mode="forward"))
    sh.on_odom(0.0, 0.0, 0.0, 0.0, 0.0)
    sh.on_plan(0.0, 5.0)
    sh.on_cmd(0.0, 0.0, 0.05, -0.2)                      # creeping sideways
    assert sh.target_rate(0.0) == -0.2


def test_goal_distance_counts_down_between_plans():
    sh = HeadingShaper()
    sh.on_odom(0.0, 0.0, 0.0, 0.0, 0.0)
    sh.on_plan(0.0, 5.0)
    sh.on_odom(0.5, 1.0, 0.0, 0.0, 0.0)
    assert abs(sh.goal_distance(0.5) - 4.0) < 1e-9
    assert sh.goal_distance(4.0) is None                 # stale plan


def test_stops_publishing_when_nav2_stops_and_starts_fresh():
    sh = HeadingShaper(HeadingConfig(mode="spinning"))
    sh.on_odom(0.0, 0.0, 0.0, 0.0, 0.0)
    sh.on_plan(0.0, 5.0)
    sh.on_cmd(0.0, 0.5, 0.0, 0.0)
    for k in range(1, 15):
        sh.step(k * 0.02)
    assert sh.step(0.3) is not None and sh.step(0.31) is None and sh.w_out > 0.9
    sh.on_cmd(5.0, 0.5, 0.0, 0.0)                        # a new drive ramps up from Nav2's rate again
    assert sh.w_out < 0.2
