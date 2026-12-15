"""Tidying up: find small things on the floor, drive to each, pick it up and drop it in the bin (design.md 11). No ROS:
arm_node runs it on the robot, simulation/v11 sil/sil_pick.py in the sim.

TidyTask.step(t, Inputs) -> Outputs every cycle (arm_node: 50 Hz):
  in   the base's pose (odom frame, from the MCU's odometry), the arm's state (brain_core.ArmState), the newest depth frame
       and wrist frame (each with its capture time: a look uses only frames taken after it asked)
  out  the base's body twist (None = stop: the mode manager ramps it down), the arm's goal (6 rad), which frames it
       wants now, arm_out (the base's "arm out" caps), and a status for the console

One object, start to end:
  LOOK       the base stands still; a depth frame -> floor_vision.detect -> FloorMap (odom), and the floor it saw ->
             coverage.Coverage (the region's floor checked, what blocks the base). Nothing there: turn 60 deg and look
             again, a full turn at most while the ring round the base has floor still to check; then
  GO         to the reachable spot whose look round checks the most of the region's unchecked floor per second, through
             floor seen free (coverage.Coverage.plan); a look round there. Done when no reachable look checks more: the
             whole region seen, or what is left hidden or out of reach (status: coverage)
  APPROACH   drive (holonomic, on odometry) until the object sits at the reach's sweet spot, facing it; a closer look
             there (the stereo error shrinks with range) and once more if it moved more than 2 cm. A camera that can't
             see the sweet spot (the nose D435 tilted for the room, design.md 4.11) looks from look_back m short of it,
             then CREEP: the base slides that far in on odometry
  HOVER      the arm from stow (through "ready" if the straight path isn't clear) to the grasp's hover, the jaw open.
             The grasp (Dec 9, PickParams.planner): grasp.plan on the close look's own points round the thing (its
             outline, its height map, its neighbours): the best closing line on its shape, straight down or tilted (a
             farther reach), the jaw all the way open unless a neighbour is in the way, the hover 8 cm over it (tilted:
             back along the fingers). No plan (no close-look points, nothing passes): the box grasp as before, fingers
             down 8 cm over it, turned to close across its short side (a tower's blocks always: square grips)
  REFINE     a wrist frame -> wrist_vision.refine; the hover moves to the refined spot (twice at most)
  DESCEND    the tool in along the fingers (straight down, or the tilted grasp's line) until the fingertips are 5 mm off
             the floor (a tall thing: held higher, the palm clear of its top)
  CLOSE      close against the object; held if the fingers stopped apart (the gap says so), else open, up, and back to
             a fresh look (two retries, then the object is marked failed); a retry plans again with the grasps that
             missed counted down (grasp.plan's tried): a different grasp, not the same one again
  LIFT       straight up 12 cm (the fingers kept as they were), still holding?
  DROP       over the bin (through "ready"), open, back to stow
After the last object: stow, done. stop() stows the arm wherever the task is (with a held object: into the bin first).

start(only=id, fmap=...) picks one object an AI's find chose (ai_robot_architecture.md 5.2): the find's floor map,
so the ids agree; only that object is a candidate, and the task ends when it is in the bin or can't be: outcome
picked | failed | lost (not there on the close look, or dropped from the map) | too_big | not_found (not in the map,
or out of the area), with no turning round to look for others. stages say how far it got: attempted (it went down
for it), grasped (it lifted it held), released (opened over the bin).

Carry and put down (the console's Fetch and Block tower): start(keep=True) keeps the object instead of binning it:
  HELD_LOOK  after LIFT, a wrist frame of the block in the fingers (wrist_vision.held): where it sits across the pads
             and how askew, so it goes down where it should and lined up (none found: centred, square, as before)
  CARRY      then the arm to "ready" still holding (the base is capped as arm-out); the task ends with outcome
             held, the arm holding there
start_place(...) puts the held object down: at a floor point (odom), or "ahead" (the sweet spot where the base is):
  P_APPROACH drive so the spot sits at the sweet spot (for a tower: the close look's spot, then P_CHECK and P_CREEP)
  P_CHECK    a depth look finds the tower again (its place and its top's height); not there: put down on the floor
  P_HOVER    over the spot, the held object's bottom place_dz above where it goes, turned to line up with the top block
             (the block's own faces: the grip's yaw less its measured skew; its centre where HELD_LOOK saw it)
  P_DESCEND  straight down until the object's bottom is place_gap over its place (the grasp's own fingertip offset)
  P_OPEN     open; P_RISE straight up; then stow (outcome placed)
Fixed base (PickParams.fixed_base, Dec 6: the arm on its riser in a play pen, no robot under it): LOOK picks the nearest
candidate a grasp reaches from where it stands and goes straight to CHECK (no TURN, GO, APPROACH or CREEP; no twist is
ever sent); nothing in reach ends the task, naming where the things are and where the arm reaches; a place goes over the
spot from here. REFINE goes down on the depth's spot when no wrist frame comes in wrist_wait (the real arm has none).
start(tower=True) builds a tower of blocks (cube-like things, block_size): the first block it finds is the tower's
base and stays where it is; each other block is picked (kept) and put on top, until max_blocks or none is left in the
region. stop() while holding puts the object in the bin first, as a tidy does.
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from omni_arm import coverage as cv
from omni_arm import floor_vision as fv
from omni_arm import grasp as gp
from omni_arm import motion as mo
from omni_arm.kinematics import DOWN, ArmKinematics, gap_at, q_for_gap
from omni_arm.wrist_vision import WristFrame, box_corners, held as held_block, refine, self_mask

MJ_TO_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])     # MuJoCo camera (looks along -z, y up) -> optical (z fwd, y down)
HELD_GAP = 0.006                                     # m: closed fingers this far apart hold something
# what each step is doing, said when the step begins without words of its own (Dec 7, Fernando: "be more verbose
# about what the arm is doing in a combined task like pick and hold"); {o}: the object's id
SAY = {"LOOK": "looking at the floor (the depth camera)", "CHECK": "checking what the camera sees",
       "HOVER": "over object {o}", "REFINE": "a close look at object {o} from over it",
       "DESCEND": "down round object {o}, the gripper open", "CLOSE": "closing the gripper on object {o}",
       "HELD_LOOK": "checking the grip on object {o}", "TO_BIN": "swinging to the bin with object {o}",
       "RELEASE": "opening over the bin", "P_CHECK": "checking the spot to put object {o} on",
       "P_HOVER": "over the spot with object {o}", "P_DESCEND": "lowering object {o} onto the spot",
       "P_OPEN": "letting go of object {o}", "P_RISE": "up and away from object {o}"}


def wrist_frame(kin: ArmKinematics, t: float, rgb, K, q) -> WristFrame:
    """A wrist image with its camera's pose from the arm's joint angles when it was taken (base_link, optical) and the
    pixels the gripper itself covers."""
    fk = kin.fk(q)
    T = fk["wrist_cam"] @ MJ_TO_OPTICAL
    wc = kin.cfg.wrist_cam
    boxes = [box_corners(fk["arm_gripper"], lo, hi) for lo, hi in wc["self_gripper"]] + \
            [box_corners(fk["arm_jaw"], lo, hi) for lo, hi in wc["self_jaw"]]
    return WristFrame(t, rgb, K, T, self_mask(rgb.shape[:2], K, T, boxes))


def camera_view(kin: ArmKinematics, q) -> dict:
    """Where the wrist camera points now (base_link): elevation and azimuth of its axis (deg, + up / + left), its
    height, and whether its image is upside down (its up axis below the horizon): robot_look turns that one round."""
    T = kin.fk(np.asarray(q, float))["wrist_cam"]                  # a MuJoCo camera: looks along -z, y up
    look, up = -T[:3, 2], T[:3, 1]
    return dict(elevation_deg=round(math.degrees(math.asin(max(-1.0, min(1.0, look[2])))), 1),
                azimuth_deg=round(math.degrees(math.atan2(look[1], look[0])), 1), height_m=round(float(T[2, 3]), 3),
                upside_down=bool(up[2] < -0.3))


@dataclass
class PickParams:
    sweet: tuple = (0.33, 0.0)          # m, base_link: where the base brings an object before the reach
    look_back: float = 0.0              # m: the close look this far short of the sweet spot (then CREEP in)
    view_near: float = 0.32             # m from the centre: nearer than this the depth camera doesn't see the floor
    tol_xy: float = 0.025
    tol_yaw: float = math.radians(4.0)
    v_max: float = 0.30                 # m/s while approaching (the stowed arm allows more; this is near clutter)
    v_slow: float = 0.10                # within 0.3 m of the goal
    w_max: float = 0.8                  # rad/s
    # s without headway toward the approach's spot (3 cm, or 10 deg of the turn): the way is blocked (Dec 5, v13 final:
    # an object by bedroom 3's pocket doorway, the straight drive held at the jamb by the lidar guard, waited 300 s
    # until the console's timeout); that object is given up and the tidy goes on
    approach_stall: float = 8.0
    # looks in a row that together check under 1% more of the region's floor: it is covered as far as it can be (Dec 5,
    # v13 s1: a tower search circled 20+ spots at 37-40% checked until the mission's timeout)
    cover_stall: int = 6
    settle: float = 0.4                 # s still before a look
    # arrived: within 0.03 rad of the goal, or (Dec 6, the real SO-101: shoulder_lift held 0.074 rad short under a
    # ball's weight at P 16 and the task waited for ever) still this long and every joint within sag_tol
    sag_tol: float = 0.12               # rad
    still_s: float = 0.5                # s
    still_rad: float = 0.003            # rad: moving less than this per cycle is still
    jaw_still_s: float = 0.2            # s: the jaw still this long after a close: judge the grip
    close_wait: float = 2.5             # s: ... or this long after the close began
    open_wait: float = 6.0              # s: letting go, the jaw opening judged done this long after it began at most
    let_go: float = 0.4                 # s: opened, this long for the thing to fall before the arm moves
    look_turn: float = math.radians(60)
    hover_dz: float = 0.08              # m: tool over the object's top for the wrist's look
    tip_z: float = 0.005                # m: the fingertips over the floor at the grasp
    tip_z_low: float = 0.002            # m: ... for things under low_top tall (a bottle cap: every mm of pad counts)
    low_top: float = 0.02
    # Dec 14, the robot: three tidy grasps of a 47 mm rubber band ball (fingertips 5 mm over the floor) closed on it
    # and lost it on the way up; his by hand (the Arm page's point: the fixed finger beside it with ~8 mm to spare, the
    # tool point at its middle height, straight down from 10 cm over it) held first time. 0 keeps the low grasp
    grip_mid: float = 0.0               # the tool point (6 mm over the fingertips) at least this fraction of the top up
    # Dec 14, his rules for the robot: the jaw always closes along the robot's left-right (base_link y), fingers
    # straight down, so the closing takes out the uncertainty across; and the object ~6.5 in (0.165 m) ahead of the
    # depth camera, straight in front of it, for the close look and the grasp from the same spot: no creep after the
    # look (driving closer or farther loses its place to the odometry's error)
    close_across: bool = False          # the jaw closes along base_link y only
    standoff: float = 0.0               # m: > 0, the sweet spot is this far ahead of the depth camera (y 0), no look_back
    open_margin: float = 0.03           # m: opened to the object's width + this (open_full off)
    open_full: bool = True              # Dec 8: the jaw opens all the way (gripper_open) to grasp and to let go, not
                                        # just the object's width + open_margin (he asked for it wide each time)
    max_width: float = 0.065            # m: wider than this isn't tried
    side_clear: float = 0.008           # m: the fixed finger this far from the object's side as it comes down
    lift: float = 0.12
    retries: int = 2
    max_objects: int = 20
    area_radius: float = 2.0            # m: only things within this of where the tidy started (odom)
    max_range: float = 1.6              # m from the robot: farther detections wait for a closer look
    # Dec 14, the robot's D435 (424 x 240): a tidy drove to 9 things 1.0-1.5 m off, 9-24 mm wide, and none was there
    # on the close look; the floor's depth there is cm apart and its plane, fitted near the robot, a few mm off. A
    # look's detection is followed only when its top is over H_MIN + far_top * r^2 (r from the camera) and it is
    # far_px pixels wide (r / fx each); the rest wait for a nearer look (the coverage leaves floor past 1.2 m
    # unchecked). 0 = every detection, as before
    far_top: float = 0.0                # m per m^2
    far_px: float = 0.0                 # px
    refine_moves: int = 1
    refine_tol: float = 0.004           # m: the refined spot this close to the hover's: go down
    refine_planned_max: float = 0.008   # m: a planned grasp follows the wrist camera only this far (the close look's
    #                                     depth is ~3 mm; the wrist's box fit put a 40 mm ball's middle 13 mm off and
    #                                     the fixed finger pushed it away, the sim, Dec 9): farther, the depth's spot
    arm_speed: float = mo.SPEED_FRAC
    # carrying and putting down (Fetch, Block tower)
    place_dz: float = 0.04              # m: the held object's bottom this far over its place before going down
    place_gap: float = 0.004            # m: ... and this far over it when the gripper opens (it drops the rest)
    rise: float = 0.07                  # m: straight up after letting go
    line_speed: float = 0.04            # m/s: the tool's peak speed on a straight line (down to a grasp, up, a place's
                                        # descent and rise): the whole line on one smooth profile (Dec 8: a quintic
                                        # per 5 mm waypoint stopped at each, move-stop-move); about the old pace
    release_slide: float = 0.012        # m: the fixed finger slid off the object's side before going up
    block_size: tuple = (0.025, 0.06)   # m: a block for the tower: its top and its short side within this
    block_long: float = 0.10            # m: its long side at most (the depth smears a 40 mm cube's footprint along
                                        #   the view to 1.1-1.85 x its width: color_vision's notes)
    max_blocks: int = 4                 # the tallest tower tried (the fingers-down reach tops out near 0.2 m)
    tower_find: float = 0.08            # m: the tower found again within this of where it was
    tower_keep: float = 0.32            # m: the base's centre keeps this far from the tower (its bumper ~9 cm off)
    regrip_gap: float = 0.009           # m: unseen, a block held this much wider than it is was gripped askew: down,
                                        #   again (square it reads ~5.7 mm wide in the sim: the pads; 10 deg adds ~6)
    regrip_skew: float = math.radians(10)  # rad: seen, a block turned this much in the fingers: down, again
    held_look: bool = True              # carrying (Fetch, the tower): a wrist frame of where it sits in the fingers
    # the arm off the robot (the play pen, Dec 6): the base never moves. A look from where it stands, the nearest thing a
    # grasp reaches from there is picked; nothing in reach ends the task and says where the things are (no turning, no
    # driving, no creep: look_back 0, the close look from where it stands)
    fixed_base: bool = False
    wrist_wait: float = 1.5             # s: no wrist frame by then (the real arm has no wrist camera): grasp on the depth
    # the grasp (Dec 9): planned on the close look's points (grasp.py), else the box grasp; tilted grasps allowed (a
    # farther reach; not for a tower's blocks)
    planner: bool = True
    tilt: bool = True
    plan_width: float = 0.10            # m: with the planner, a footprint box up to this wide is looked at (an L reads
                                        #   wider than it grips across a bar); no grasp on it: skipped as too big


@dataclass
class Inputs:
    pose: tuple                         # (x, y, yaw) odom
    arm: object                         # brain_core.ArmState
    depth: fv.DepthFrame | None = None
    wrist: WristFrame | None = None


@dataclass
class Outputs:
    twist: tuple | None = None          # (vx, vy, wz) body frame
    arm_goal: np.ndarray | None = None
    want_depth: bool = False
    want_wrist: bool = False
    arm_out: bool = False
    status: dict = field(default_factory=dict)


class TidyTask:
    def __init__(self, kin: ArmKinematics, params: PickParams | None = None, log=None, fixed_base: bool = False):
        # the reach's sweet spot, the close look's step back and the camera's nearest floor are the layout's
        # (robot_arm.json "reach"), unless the caller sets its own
        r = kin.cfg.raw.get("reach", {})
        kw = {k: (tuple(r[k]) if k == "sweet" else float(r[k])) for k in ("sweet", "look_back", "view_near") if k in r}
        # the camera's horizontal half field: the look round's turns overlap by >= 10 deg (60 deg for the landscape D435)
        c0 = kin.cfg.cameras[0]
        wide = math.atan(math.tan(math.radians(c0["fovy_deg"]) / 2) * c0["width"] / c0["height"])
        kw["look_turn"] = min(math.radians(60), 2 * wide - math.radians(10))
        self.kin, self.p = kin, params or PickParams(**kw)
        self.p.fixed_base = self.p.fixed_base or fixed_base
        self.cam = kin.cfg.cameras[0]
        self.set_standoff(self.p.standoff)
        if self.p.fixed_base:
            self.p.look_back = 0.0                       # nothing slides in: the close look is from where it stands
        self.log = log or (lambda m: None)
        self.map = fv.FloorMap()
        self.set_speed()
        c = kin.cfg
        self.q_closed, self.q_open_full = c.pads["gripper_closed"], c.pads["gripper_open"]
        self.cam = c.cameras[0]                          # the left camera: the depth image's frame
        self.T_base_cam = np.eye(4)
        self.T_base_cam[:3, :3] = np.array(self.cam["R"])
        self.T_base_cam[:3, 3] = self.cam["pos"]
        self.T_base_cam = self.T_base_cam @ MJ_TO_OPTICAL
        # the bearing a floor thing must be within to count as in view: 38 deg (the landscape D435's 44.6 deg half
        # field less a margin), less for a narrower camera (a D435 on its side: 29 deg half field, 22 deg)
        self.view_half = min(math.radians(38), wide - math.radians(6.6))
        self.poses = self._poses()
        if self.p.fixed_base:
            # the pen (Dec 6): the arm's stand may be clamped where the folded stow swings (pan 90 deg), so the task's
            # rest is the high pose (the tool 0.5 m over the camera, out of its view): start, between tries, the end
            self.poses["stow"] = self.poses["high"].copy()
        self.state, self.t_state = "IDLE", 0.0
        self.motion: mo.Motion | None = None
        self.goal = None
        self.target: fv.Tracked | None = None
        self._appr = None                                 # (left, t, goal): the approach's best headway (approach_stall)
        self.grasp = None                                 # (detection base_link, yaw, tool xyz, q)
        self.history = deque(maxlen=400)                  # (t, pose)
        self.t_req = math.inf
        self.looks = self.turned = 0
        self.tries = self.refines = 0
        self.picked = self.failed = 0
        self.unreached = 0                                # the way there blocked: given up, not counted in max_objects
        self.skipped = 0                                  # too big for the gripper
        self.events: list = []
        self.done_reason = ""
        self.no_path = ""                                 # why the last _go found no checked path
        self.pose_goal = None
        self.stopping = False
        self.fresh = False
        self.recheck = False                              # after a failed grasp: a close look again once stowed
        self.close_looks = 0
        self.checked = None                               # the close look's detection, for the grasp after CREEP
        self.cover: cv.Coverage | None = None             # the region's floor checked (made at the first look)
        self.cover_p = cv.CoverParams()
        self.path: list = []                              # GO's waypoints (odom xy)
        self.at_spot = False                              # GO arrived: a whole look round here
        self.only = None                                  # one object's id (an AI's pick), or None: everything
        self.outcome = ""                                 # how it ended for that object
        self.stages = dict(attempted=False, grasped=False, released=False)
        self.keep = False                                 # keep what it lifts (CARRY) instead of the bin
        self.carry = "ready"                              # where a kept one is held: "ready" or "here" (start())
        self.held = None                                  # dict(id, width, height, gripper yaw) while it holds a thing
        self.place = None                                 # dict(x, y, z (its bottom's height), yaw, tower) to put it
        self.tower = None                                 # dict(id, x, y, top, n, yaw) while building a tower
        self.mode = "tidy"                                # tidy | keep | place | tower
        self.regrips: dict = {}                           # object id -> times put down to grip it square
        self.jaw = None                                   # jaw_grip.JawGrip: the grip from the jaw's own current (else
                                                          # the CAD jaw model's gap, HELD_GAP)
        self.cloud = None                                 # the close look's points round the target (CHECK): dict(pose,
                                                          # P (base_link there; z = height over the floor), cam)
        self._jaw_q, self._jaw_t = None, None             # the jaw while it closes: where, since when
        self._open_t = None                               # letting go: when the jaw got open
        self.tried: list = []                             # the target's grasps that missed: (x, y from its middle as
                                                          # seen then, heading, tilt), odom axes (a nudge moves both)
        self.grasp_info = None                            # the grasp chosen, for the status

    # -- fixed poses -----------------------------------------------------------------------------------------------
    def _poses(self) -> dict:
        k = self.kin
        if getattr(k, "_tidy_poses", None) is None:      # the same for every task on this arm: worked out once
            k._tidy_poses = self._find_poses()
        return {n: q.copy() for n, q in k._tidy_poses.items()}

    def _find_poses(self) -> dict:
        k = self.kin
        given = k.cfg.poses                              # the layout's own (robot_export.ARM_POSES), when it has them
        # stow: folded inside the bumper's edge, clear of the bin and the display, out of the cameras' view (the Oct 24
        # nose layout's: the upper arm up, the forearm folded down in front of it over the nose)
        stow = given["stow"].copy() if "stow" in given else np.array([0.0, -0.06, 1.65, 0.88, 0.0, self.q_closed])
        # high: the forearm raised; the way between stow and the work in front or the bin behind
        high = given["high"].copy() if "high" in given else np.array([0.0, -0.3, 1.3, 1.2, 0.0, self.q_closed])
        stow[5] = high[5] = self.q_closed
        # ready: fingers down 16 cm over the floor ahead (the highest a top-down tool goes here is ~0.2 m)
        ready = k.ik([0.28, 0.0, 0.16], DOWN, yaw=math.pi / 2, seed=np.array([0, -0.56, 0.59, 1.54, 0, 0]))
        ready[5] = self.q_closed
        bx, by, bz = k.cfg.bin["centre"]
        top = bz + k.cfg.bin["size"][2]
        # drop: fingers tipped back over the bin, as near its middle as the arm reaches behind itself (studies/
        # arm_mount.py: ~5 cm behind it, fingers 50-55 deg from down, the display backs the bin)
        drop = None
        if "drop" in given and k.clear(given["drop"], allow_bin=True)[0]:
            drop = given["drop"].copy()
        for dx in (() if drop is not None else (0.0, -0.025, -0.05, -0.06)):     # nearest the bin's middle first
            for dz in (0.08, 0.10, 0.12):
                for tilt in np.radians((45, 50, 55, 40, 60)):
                    a = np.array([-math.sin(tilt), 0.0, -math.cos(tilt)])
                    q = k.ik([bx + dx, by, top + dz], a, seed=np.array([0, -0.58, -1.69, -1.6, 0, 0]))
                    if q is not None and k.clear(q, allow_bin=True)[0]:
                        drop = q
                        break
                if drop is not None:
                    break
            if drop is not None:
                break
        if drop is None:
            raise RuntimeError("no clear drop pose over the bin")
        drop[5] = self.q_closed
        out = dict(stow=stow, high=high, ready=ready, drop=drop)
        # look: the wrist camera straight ahead over the nose, 24 deg up from 0.57 m, its horizon level (the floor
        # camera sees only the floor): an AI's eye for walls, signs and faces (ai_robot_architecture.md). The pan and
        # the roll undo the camera's offset beside the jaw. Found by search over clear poses with checked paths from and
        # to stow (est geometry: the kinematic model's camera mount). The image comes upside down (an upright one needs
        # the wrist roll past its range): camera_view says so and robot_look turns it round.
        look = np.array([-0.3, -0.609, -0.668, 1.102, 0.16, self.q_closed])
        if k.clear(look)[0]:
            out["look"] = look
        if "predrop" in given:                          # folded back low, before the drop (a face over the bin)
            out["predrop"] = given["predrop"].copy()
            out["predrop"][5] = self.q_closed
        return out

    # -- helpers ---------------------------------------------------------------------------------------------------
    def set_speed(self, frac: float | None = None):
        """The joints' speed cap for the task's moves: frac of the servos' no-load speed (the Arm page's slider), or
        PickParams.arm_speed (motion.SPEED_FRAC, 25%: the manual moves' too)."""
        self.speed_frac = float(frac) if frac else self.p.arm_speed
        self.speed = mo.speeds(self.kin, self.speed_frac)

    def _set(self, state: str, t: float, msg: str = ""):
        self.state, self.t_state = state, t
        self.fresh = True                                # the state's entry actions are due
        if not msg and state in SAY:
            o = self.held["id"] if state.startswith("P_") and self.held else self.target.id if self.target else "?"
            msg = SAY[state].format(o=o)
            if self.events and self.events[-1][1:] == (state, msg):
                return                                   # the same step again (a loop): said once
        if msg:
            self.log(f"{state}: {msg}")
            self.events.append((round(t, 2), state, msg))

    def _move(self, t: float, q_now, waypoints, gripper=None):
        wps = [np.asarray(q_now, float)] + [np.asarray(w, float).copy() for w in waypoints]
        if gripper is not None:
            for w in wps[1:]:
                w[5] = gripper
        self.motion = mo.Motion(wps, self.speed, t)

    def _line(self, t: float, q_now, *lines, gripper=None):
        """Straight tool lines (mo.line's waypoints) played smoothly: each line on one quintic along its length
        (mo.timed_line, the driver's LINEAR), at line_speed and the joints' cap; lines one after another stop between
        them (a corner)."""
        times, pts = [t], [np.asarray(q_now, float)]
        for wps in lines:
            wps = [np.asarray(w, float).copy() for w in wps]
            if gripper is not None:
                for w in wps:
                    w[5] = gripper
            tt, qq = mo.timed_line(self.kin, pts[-1], wps, times[-1], self.p.line_speed, self.speed_frac)
            times += tt[1:]
            pts += qq[1:]
        self.motion = mo.Linear(times, pts)

    def _go(self, t: float, q_now, q_goal, gripper=None, allow_bin=False) -> bool:
        via = [self.poses[n] for n in ("high", "ready", "predrop") if n in self.poses]
        q_now = np.asarray(q_now, float)
        path, why = mo.plan_checked(self.kin, q_now, q_goal, via=via, allow_bin=allow_bin)
        if path is None and self.goal is not None and np.max(np.abs(q_now[:5] - self.goal[:5])) < 0.05:
            # from where the arm is commanded (the servos lag it a little): the way out of the bin passes the face
            # closely, and a few mrad of lag can close it
            path, why = mo.plan_checked(self.kin, self.goal, q_goal, via=via, allow_bin=allow_bin)
            q_now = self.goal.copy()
        if path is None:
            self.no_path = why
            return False
        if why:
            self.log(f"{self.state}: {why}")
        self._move(t, q_now, path[1:], gripper)
        return True

    def _open_q(self, width: float) -> float:
        """The gripper's angle to go round an object width wide, or to let it go: all the way open (open_full), else
        its width + open_margin."""
        if self.p.open_full:
            return float(self.q_open_full)
        return q_for_gap(self.kin.cfg, min(gap_at(self.kin.cfg, 1.5), width + self.p.open_margin))

    def _halt(self, t: float, q, why: str):
        """No checked way on: the task ends with the arm held where it is commanded (nothing unchecked plays)."""
        self.motion = None
        self.goal = (self.goal if self.goal is not None else np.asarray(q, float)).copy()
        self.done_reason = why
        self._set("DONE", t, f"{why}: holding here")

    def _pose_at(self, t: float):
        best = None
        for tt, p in self.history:
            if tt <= t + 1e-6:
                best = p
        return best if best is not None else (self.history[-1][1] if self.history else (0.0, 0.0, 0.0))

    def _base_from_odom(self, pose, x, y):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = x - pose[0], y - pose[1]
        return c * dx + s * dy, -s * dx + c * dy

    def arm_out(self, q) -> bool:
        return self.kin.tool_out(q)

    # -- the public side ---------------------------------------------------------------------------------------------
    def start(self, t: float, max_objects: int | None = None, area_radius: float | None = None,
              only: int | None = None, fmap: fv.FloorMap | None = None, keep: bool = False, tower: bool = False,
              max_blocks: int | None = None, carry: str = "ready"):
        """carry (keep): where a kept object is held, "ready" (Fetch) or "here" (the Arm page's Pick and hold, Dec 7:
        where the lift ended, over the spot it came from; nothing swings round)."""
        if self.held is not None:
            raise ValueError("the arm holds something: put it down (start_place) or stop first")
        self.keep, self.tower = keep or tower, None
        self.carry = carry if carry in ("ready", "here") else "ready"
        self.mode = "tower" if tower else "keep" if keep else "tidy"
        self.place = None
        if max_blocks:
            self.p.max_blocks = max_blocks
        if max_objects:
            self.p.max_objects = max_objects
        if area_radius:
            self.p.area_radius = area_radius
        if fmap is not None:
            self.map = fmap
        self.only = only
        for o in self.map.tracked:
            if o.id == only and o.status == "failed":
                o.status = "new"                          # asked again: a fresh try
        self.outcome = ""
        self.stages = dict(attempted=False, grasped=False, released=False)
        self.origin = self.history[-1][1] if self.history else None      # set on the first step otherwise
        self.cover = None                                 # a fresh region round where this tidy starts
        self._shares = []                                 # the checked share at each look planned (cover_stall)
        self.looks = self.turned = 0
        self.stopping = False
        self.done_reason = ""
        rest = "up to the high pose, out of the camera's view" if self.p.fixed_base else "to stow"
        self._set("STOW", t, f"start: arm {rest} ({100 * self.speed_frac:.0f}% speed)")

    def start_place(self, t: float, x: float | None = None, y: float | None = None, z: float = 0.0,
                    ahead: bool = False):
        """Put the held object down: at (x, y) odom with its bottom at height z, or ahead (the sweet spot where the base
        stands now, on the floor)."""
        if self.held is None:
            raise ValueError("nothing held")
        pose = self.history[-1][1] if self.history else (0.0, 0.0, 0.0)
        if ahead or x is None or y is None:
            sx, sy = self.p.sweet
            c, s_ = math.cos(pose[2]), math.sin(pose[2])
            x, y, z = pose[0] + c * sx - s_ * sy, pose[1] + s_ * sx + c * sy, 0.0
        self.mode, self.stopping, self.done_reason, self.outcome = "place", False, "", ""
        self.place = dict(x=float(x), y=float(y), z=float(z), yaw=None, tower=False, ahead=bool(ahead))
        self._begin_place(t, pose)

    def stop(self, t: float):
        """Stow and end; an object already lifted goes into the bin first."""
        self.stopping = True
        self.outcome = self.outcome or "stopped"
        if self.held is not None and self.state in ("DONE", "IDLE", "CARRY", "HELD_LOOK") or self.state.startswith("P_") \
                and self.state not in ("P_OPEN", "P_RISE"):
            q = self.goal if self.goal is not None else np.zeros(6)
            self.place = None
            self._to_bin(t, q)                           # what it holds goes in the bin, as a tidy's would
            return
        if self.state not in ("IDLE", "DONE", "LIFT", "TO_BIN", "RELEASE", "STOW"):
            if self.target is not None and self.target.status == "new":
                self.target.status = "new"                # still on the floor: a later tidy finds it again
            self.target = None
            self._set("STOW", t, "stop: arm to stow")

    def set_standoff(self, standoff: float):
        """standoff > 0: the base brings a thing that far straight ahead of the depth camera (PickParams.standoff), and
        the close look is from there (no look_back, no creep)."""
        self.p.standoff = float(standoff)
        if self.p.standoff > 0:
            self.p.sweet = (round(float(self.cam["pos"][0]) + self.p.standoff, 4), 0.0)
            self.p.look_back = 0.0

    def grasp_pose(self) -> dict | None:
        """The grasp the arm is sent to (base_link, as planned or refined): the tool point (the fixed finger's face, 6 mm
        over its tip), the fingers' direction a, the opening o (fixed finger -> moving one), the hover; for the page."""
        g = self.grasp
        if g is None or self.state not in ("HOVER", "REFINE", "DESCEND", "CLOSE", "LIFT"):
            return None
        r = lambda v: [round(float(x), 4) for x in v]
        return dict(tool=r(g["tool"]), a=r(g.get("a", DOWN)), o=r(g.get("o", (math.cos(g["yaw"]), math.sin(g["yaw"]), 0.0))),
                    hover=r(g["hover"]), yaw=round(math.degrees(float(g["yaw"])), 1), opening=round(float(g["opening"]), 3))

    def status(self) -> dict:
        o = self.target
        return dict(state=self.state, picked=self.picked, failed=self.failed, unreached=self.unreached,
                    skipped=self.skipped,
                    known=len(self.map.candidates()), target=None if o is None else dict(
                        id=o.id, x=round(o.det.x, 3), y=round(o.det.y, 3), size=[round(o.det.length, 3), round(o.det.width, 3)]),
                    tries=self.tries, reason=self.done_reason, only=self.only, outcome=self.outcome,
                    stages=dict(self.stages), coverage=None if self.cover is None else self.cover.coverage(),
                    mode=self.mode, held=None if self.held is None else {k: v for k, v in self.held.items() if k != "rel"},
                    grasp=self.grasp_info, grasp_pose=self.grasp_pose(),
                    tower=None if self.tower is None else dict(n=self.tower["n"], top=round(self.tower["top"], 3),
                                                               x=round(self.tower["x"], 3), y=round(self.tower["y"], 3)))

    def _only_outcome(self) -> str:
        """For an only-pick: how it ended for its object ('' while it is still to do)."""
        o = next((x for x in self.map.tracked if x.id == self.only), None)
        if o is None:
            return "not_found"
        return {"picked": "picked", "failed": "failed", "gone": "lost", "skipped": "too_big"}.get(o.status, "")

    def _end_only(self, t: float, outcome: str):
        self.outcome = outcome
        self.done_reason = outcome
        self._set("DONE", t, f"object {self.only}: {outcome.replace('_', ' ')}")

    # -- the cycle ---------------------------------------------------------------------------------------------------
    def step(self, t: float, inp: Inputs) -> Outputs:
        self.history.append((t, tuple(inp.pose)))
        if getattr(self, "origin", None) is None:
            self.origin = tuple(inp.pose)
        if self.cover is not None:
            self.cover.occupy(inp.pose[0], inp.pose[1])
        out = Outputs()
        q = np.asarray(inp.arm.q, float)
        if self.goal is None:
            self.goal = q.copy()
        h = getattr(self, "_s_" + self.state.lower())
        h(t, inp, out, q)
        if self.motion is not None:
            self.goal = self.motion.sample(t)
        if self.p.fixed_base:
            out.twist = None                             # no base to drive (no state here asks, this makes sure)
        out.arm_goal = self.goal.copy()
        out.arm_out = self.arm_out(self.goal) or self.arm_out(q)
        out.status = self.status()
        return out

    def _moving(self, t) -> bool:
        return self.motion is not None and not self.motion.done(t + 0.0)

    def _arrived(self, t, q, tol=0.03) -> bool:
        """The motion has played and the arm is there (the servos lag their goals a little)."""
        q5 = np.asarray(q[:5], float)
        last = getattr(self, "_still_q", None)
        if last is None or np.max(np.abs(q5 - last)) > self.p.still_rad:
            self._still_q, self._still_t = q5.copy(), t                  # moved: still from now
        if not (self.motion is None or self.motion.done(t)):
            return False
        err = np.max(np.abs(q5 - self.goal[:5]))
        return err < tol or (err < self.p.sag_tol and t - self._still_t >= self.p.still_s)

    # -- states ------------------------------------------------------------------------------------------------------
    def _s_idle(self, t, inp, out, q):
        pass

    def _s_done(self, t, inp, out, q):
        pass

    def _s_stow(self, t, inp, out, q):
        if self.fresh:
            self.fresh = False
            self.motion = None
            if np.max(np.abs(q[:5] - self.poses["stow"][:5])) > 0.03:
                if not self._go(t, q, self.poses["stow"], gripper=self.q_closed):
                    self._halt(t, q, f"no checked way to stow ({self.no_path})")
                    return
            else:
                self.goal = self.poses["stow"].copy()
        if self._arrived(t, q, 0.05):
            self.motion = None
            if self.recheck and self.target is not None and not self.stopping:
                self.recheck = False
                if self.p.look_back > 0:                  # the sweet spot is out of the camera's view: back off
                    self._approach_goal(inp.pose)
                    self._set("APPROACH", t, f"back {100 * self.p.look_back:.0f} cm for a fresh look")
                    return
                self.t_req = t + self.p.settle
                self._set("CHECK", t)
                return
            self.recheck = False
            if self.stopping:
                self._set("DONE", t, self.done_reason or "stopped")
                self.done_reason = self.done_reason or "stopped"
            elif self.only is not None and self._only_outcome():
                self._end_only(t, self._only_outcome())
            elif self.picked + self.failed >= self.p.max_objects:
                self._set("DONE", t, f"{self.picked} picked")
                self.done_reason = "max objects"
            else:
                self._begin_look(t)

    def _begin_look(self, t):
        self.t_req = t + self.p.settle
        self._set("LOOK", t)

    def _s_look(self, t, inp, out, q):
        out.want_depth = t >= self.t_req
        f = inp.depth
        if f is None or f.t < self.t_req:
            return
        pose = self._pose_at(f.t)
        P = fv.points(f)
        P = P[np.hypot(P[:, 0], P[:, 1]) > 0.23]                  # as fv.detect: the robot's own bumper out
        cam_xy = f.T_base_cam[:2, 3]
        all_dets, h, _ = fv.detect_points(P, cam_xy, np.random.default_rng(int(t * 1000) % 2 ** 31))
        fx = f.K[0]

        def solid(d):                                     # far: over the floor's error there, a few pixels wide
            r = math.hypot(d.x - cam_xy[0], d.y - cam_xy[1])
            return d.top >= fv.H_MIN + self.p.far_top * r * r and d.width >= self.p.far_px * r / fx
        dets = [d for d in all_dets if math.hypot(d.x, d.y) < self.p.max_range and solid(d)]
        ox, oy = self.origin[:2]
        if self.cover is None:
            self.cover = cv.Coverage((ox, oy), self.p.area_radius, self.cover_p)
            self.cover.occupy(ox, oy, self.p.view_near + 0.05)     # where it starts: it got there, so it is clear
        self.cover.update(pose, P, h, cam_xy, all_dets)
        self.map.update(t, fv.to_frame(dets, pose), in_view=lambda x, y: self._in_view(pose, x, y))
        self.t_req = math.inf
        cands = [o for o in self.map.candidates() if o.det.width <= self._width_cap()
                 and math.hypot(o.det.x - ox, o.det.y - oy) < self.p.area_radius]
        if self.mode == "tower":
            cands = [o for o in cands if self.is_block(o.det)]
            if self.tower is None and cands:             # the first block is the tower's base: it stays where it is
                px, py = inp.pose[0], inp.pose[1]
                base = min(cands, key=lambda o: math.hypot(o.det.x - px, o.det.y - py))
                base.status = "tower"
                self.tower = dict(id=base.id, x=base.det.x, y=base.det.y, top=base.det.top, n=1, yaw=base.det.yaw,
                                  size=base.det.top)
                self._set("LOOK", t, f"tower: object {base.id} at ({base.det.x:.2f}, {base.det.y:.2f}) is its base")
                cands = [o for o in cands if o is not base]
            if self.tower is not None and self.tower["n"] >= self.p.max_blocks:
                self._set("DONE", t, f"tower: {self.tower['n']} blocks high")
                self.done_reason = self.outcome = "tower done"
                return
        if self.only is not None:
            cands = [o for o in cands if o.id == self.only]
            if not cands:                                 # gone, too big, out of the area: no looking round for it
                o = next((x for x in self.map.tracked if x.id == self.only), None)
                why = self._only_outcome() or ("too_big" if o is not None and (o.det.big or o.det.width >
                                                                              self._width_cap()) else "not_found")
                self._end_only(t, why)
                return
        if self.p.fixed_base:
            self._fixed_choose(t, inp, q, cands)
            return
        if not cands:
            self._next_look(t, inp)
            return
        self.turned = 0
        self.at_spot = False
        px, py = inp.pose[0], inp.pose[1]
        self.target = min(cands, key=lambda o: math.hypot(o.det.x - px, o.det.y - py))
        self.tries = 0
        self.tried, self.cloud = [], None
        self._approach_goal(inp.pose)
        d = self.target.det
        self._set("APPROACH", t, f"object {self.target.id} at ({d.x:.2f}, {d.y:.2f}), {1000 * d.length:.0f} x "
                                 f"{1000 * d.width:.0f} mm, {1000 * d.top:.0f} mm tall, "
                                 f"{math.hypot(d.x - px, d.y - py):.2f} m off")
        self.close_looks = 0

    def _fixed_choose(self, t, inp, q, cands):
        """The base can't move (fixed_base): the nearest candidate a grasp reaches from here, then the close look from
        here (CHECK). None in reach: the task ends and says where they are (base_link) and where the arm reaches."""
        pose = inp.pose
        reach = [o for o in cands if self._reachable(pose, o.det, q)]
        if not reach:
            far = []
            for o in cands:
                bx, by = self._base_from_odom(pose, o.det.x, o.det.y)
                far.append(f"object {o.id} at ({bx:.2f}, {by:.2f})")
            band = self.reach_band()
            where = "" if band is None else f"; it reaches x {band[0]:.2f}-{band[1]:.2f} m ahead on the centreline"
            if self.only is not None:
                o = next((x for x in self.map.tracked if x.id == self.only), None)
                self._end_only(t, self._only_outcome() or ("out_of_reach" if o is not None and o in cands
                                                           else "not_found"))
                return
            msg = (("out of reach: " + ", ".join(far)) if far else "nothing pickable in view") + where
            self.done_reason = "nothing in reach" if far else "nothing in view"
            self._set("DONE", t, f"{msg} ({self.picked} picked, {self.failed} failed)")
            if self.mode == "tower":
                self.outcome = "tower done" if self.tower is not None else "no blocks"
            return
        self.target = min(reach, key=lambda o: math.hypot(*self._base_from_odom(pose, o.det.x, o.det.y)))
        self.tries = 0
        self.tried, self.cloud = [], None
        self.close_looks = 0
        self.t_req = t + self.p.settle
        o = self.target
        self._set("CHECK", t, f"object {o.id} at ({o.det.x:.2f}, {o.det.y:.2f}), {1000 * o.det.length:.0f} x "
                              f"{1000 * o.det.width:.0f} mm, in reach: a close look")

    def _reachable(self, pose, d: fv.Detection, q) -> bool:
        """A grasp of d from where the base stands: a clear hover and a straight way down from it (the hover alone
        reaches ~8 cm farther than the fingers-down descent: 0.445 against 0.36 m on the centreline, Dec 6)."""
        g = self._grasp_for(pose, d, q)
        if g is not None and mo.line(self.kin, g[2], g[1], DOWN, g[3]) is not None:
            return True
        if not self.p.planner:
            return False
        # the planner's grasps on its box (no close look yet): tilted ones reach farther
        bx, by = self._base_from_odom(pose, d.x, d.y)
        P = gp.box_points(bx, by, d.top, d.length, d.width, math.remainder(d.yaw - pose[2], math.pi))
        sc = gp.scene_from_points(P, (bx, by), self.T_base_cam[:2, 3], self._grasp_params(d))
        return sc is not None and bool(gp.plan(self.kin, sc, q, self._grasp_params(d)))

    def reach_band(self, size: float = 0.03, y: float = 0.0):
        """(x min, x max) m ahead (base_link) where a size cube on the floor has a grasp (hover and descent) from the
        stowed arm, at y; None if nowhere. Worked out once per arm (a coarse 5 mm scan; the planner's grasps on, 1 cm
        steps on past the box grasp's end)."""
        key = (round(size, 3), round(y, 3), bool(self.p.planner))
        cache = self.kin.__dict__.setdefault("_reach_bands", {})
        if key not in cache:
            q = self.poses["stow"]
            planner, self.p.planner = self.p.planner, False
            try:                                          # the box grasp's band (a coarse 5 mm scan) ...
                xs = [x for x in np.arange(0.10, 0.60, 0.005)
                      if self._reachable((0.0, 0.0, 0.0), fv.Detection(float(x), y, size, size, size, 0.0, 100), q)]
            finally:
                self.p.planner = planner
            if xs and planner:                            # ... then on out as far as a planned (tilted) grasp goes
                x = max(xs)
                while x < 0.65 and self._reachable((0.0, 0.0, 0.0), fv.Detection(float(x + 0.01), y, size, size, size,
                                                                                    0.0, 100), q):
                    x += 0.01
                xs.append(x)
            cache[key] = None if not xs else (float(min(xs)), float(max(xs)))
        return cache[key]

    def _next_look(self, t, inp):
        """Nothing to pick in view: turn on the spot, GO to the next look spot, or end the search."""
        x, y = inp.pose[0], inp.pose[1]
        near, far = self._look_ring()
        # a whole look round at a spot GO came to (it was planned for it), else while the ring has floor to check
        if self.turned * self.p.look_turn < 2 * math.pi - 1e-6 and (self.at_spot or self.cover.todo_near(x, y, near, far)):
            self.turned += 1
            self.pose_goal = (x, y, math.remainder(inp.pose[2] + self.p.look_turn, 2 * math.pi))
            self._set("TURN", t, f"nothing in view: turn {math.degrees(self.p.look_turn):.0f} deg")
            return
        if self.turned:
            self.cover.end_look(x, y, near, far)
        self.turned = 0
        self.at_spot = False
        plan = self.cover.plan(inp.pose, near, far)
        c = self.cover.coverage()
        self._shares = (getattr(self, "_shares", []) + [c["share"]])[-(self.p.cover_stall + 1):]
        if (plan is not None and len(self._shares) > self.p.cover_stall
                and self._shares[-1] - self._shares[0] < 0.01):
            plan = None                               # looks no longer add floor: what's left can't be seen
            self.log(f"{self.p.cover_stall} looks added {100 * (self._shares[-1] - self._shares[0]):.1f}% "
                     "of the floor: the rest can't be checked from here")
        if plan is not None:
            self.path = list(plan.path)
            self._set("GO", t, f"to look from ({plan.goal[0]:.2f}, {plan.goal[1]:.2f}), {plan.dist:.1f} m: "
                               f"{plan.gain:.2f} m^2 to check there ({100 * c['share']:.0f}% checked)")
            return
        self._set("DONE", t, f"region covered: {100 * c['share']:.0f}% of its floor checked, {c['unchecked']:.2f} m^2 "
                             f"hidden or out of reach ({self.picked} picked, {self.failed} failed)")
        self.done_reason = "region covered"
        if self.mode == "tower":
            self.outcome = "tower done" if self.tower is not None else "no blocks"
        return

    def _look_ring(self) -> tuple:
        """The ring round the base (m from its centre) a look round checks: from the camera's nearest floor out to the
        coverage's check range from the camera."""
        return self.p.view_near, self.cover_p.check_range + math.hypot(*self.T_base_cam[:2, 3])

    def _s_go(self, t, inp, out, q):
        """To the next look's spot, leg by leg, facing the way (the camera sees the floor ahead), through floor the
        coverage saw free when it planned (looks are taken stopped: nothing new is seen on the way)."""
        if not self.path:
            self.at_spot = True
            self._begin_look(t)
            return
        wx, wy = self.path[0]
        d = math.hypot(wx - inp.pose[0], wy - inp.pose[1])
        heading = math.atan2(wy - inp.pose[1], wx - inp.pose[0]) if d > 0.05 else inp.pose[2]
        if self._drive(inp.pose, (wx, wy, heading), out):
            self.path.pop(0)
            self._appr = None
        elif self._stalled(t, inp.pose, (wx, wy, inp.pose[2]), key=("go", wx, wy)):
            # held short of the leg's end (approach_stall): no plan through there again; look round from here
            step = min(0.3, d)
            if self.cover is not None:
                self.cover.mark_stuck(inp.pose[0] + step * math.cos(heading), inp.pose[1] + step * math.sin(heading))
            self.path, self._appr = [], None
            out.twist = (0.0, 0.0, 0.0)
            self.log(f"GO: no headway for {self.p.approach_stall:.0f} s toward ({wx:.2f}, {wy:.2f}): the way is "
                     "blocked, looking from here")

    def _in_view(self, pose, x, y) -> bool:
        bx, by = self._base_from_odom(pose, x, y)
        ang = math.atan2(by - self.cam["pos"][1], bx - self.cam["pos"][0])
        r = math.hypot(bx, by)
        # (the image's lower edge meets the floor along a line across the view: x, not the radius)
        return bx > self.p.view_near and r < 1.4 and abs(ang) < self.view_half

    def _look_spot(self) -> tuple:
        """Where the close look puts the object (base_link): the sweet spot, or look_back short of it."""
        return self.p.sweet[0] + self.p.look_back, self.p.sweet[1]

    def _approach_goal(self, pose):
        o = self.target.det
        heading = math.atan2(o.y - pose[1], o.x - pose[0])
        if math.hypot(o.x - pose[0], o.y - pose[1]) < 0.45 + self.p.look_back:   # close already: keep the heading, slide
            heading = pose[2]
        sx, sy = self._look_spot()
        c, s = math.cos(heading), math.sin(heading)
        self.pose_goal = (o.x - (c * sx - s * sy), o.y - (s * sx + c * sy), heading)

    def _tower_detour(self, pose, goal):
        """While building, the base never drives through the tower (it would knock it over). When the straight way to
        goal passes within tower_keep of it: straight away from it out to a ring tower_keep + 0.12 round it, then round
        the ring in 40 deg chords (a chord never cuts inside the keep), toward the goal's side, until the way is clear.
        The approach to the tower to stack on it is the one way in."""
        tw = self.tower
        if self.mode != "tower" or tw is None or self.state in ("P_APPROACH", "P_CREEP"):
            return goal
        R = self.p.tower_keep
        px, py, gx, gy, cx, cy = pose[0], pose[1], goal[0], goal[1], tw["x"], tw["y"]
        if math.hypot(gx - cx, gy - cy) < R or not self._seg_near(px, py, gx, gy, cx, cy, R):
            return goal
        ring = R + 0.12
        rr = math.hypot(px - cx, py - cy)
        ar = math.atan2(py - cy, px - cx)
        if rr < ring - 0.03:                              # out first, straight away from it
            return cx + ring * math.cos(ar), cy + ring * math.sin(ar), goal[2]
        side = math.remainder(math.atan2(gy - cy, gx - cx) - ar, 2 * math.pi)
        a = ar + math.copysign(math.radians(40), side)
        return cx + ring * math.cos(a), cy + ring * math.sin(a), goal[2]

    @staticmethod
    def _seg_near(px, py, gx, gy, cx, cy, R) -> bool:
        dx, dy = gx - px, gy - py
        L2 = dx * dx + dy * dy
        k = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((cx - px) * dx + (cy - py) * dy) / L2))
        return math.hypot(px + k * dx - cx, py + k * dy - cy) < R

    def _drive(self, pose, goal, out) -> bool:
        """A holonomic P step toward goal (odom); True when there."""
        real = goal
        goal = self._tower_detour(pose, goal)
        if goal is not real:                              # round the tower first: never "there" on the way
            bx, by = self._base_from_odom(pose, goal[0], goal[1])
            d = math.hypot(bx, by)
            v = min(self.p.v_max, 1.2 * d + 0.05)
            out.twist = (bx / d * v, by / d * v, 0.0) if d > 1e-4 else (0.0, 0.0, 0.0)
            return False
        bx, by = self._base_from_odom(pose, goal[0], goal[1])
        e_yaw = math.remainder(goal[2] - pose[2], 2 * math.pi)
        d = math.hypot(bx, by)
        if d < self.p.tol_xy and abs(e_yaw) < self.p.tol_yaw:
            out.twist = None
            return True
        v = min(self.p.v_max, max(self.p.v_slow if d < 0.3 else self.p.v_max, 0.0), 1.2 * d + 0.02)
        vx, vy = (bx / d * v, by / d * v) if d > 1e-4 else (0.0, 0.0)
        if d < self.p.tol_xy:
            vx = vy = 0.0
        w = max(-self.p.w_max, min(self.p.w_max, 2.0 * e_yaw))
        out.twist = (vx, vy, w)
        return False

    def _s_turn(self, t, inp, out, q):
        if self._drive(inp.pose, self.pose_goal, out):
            self._begin_look(t)

    def _stalled(self, t, pose, goal, key=None) -> bool:
        """No headway toward goal (x, y, yaw) for approach_stall s: 3 cm nearer, or 10 deg of the turn, restarts the
        clock; a new goal (key, default the goal) starts it."""
        key = goal if key is None else key
        left = (math.hypot(goal[0] - pose[0], goal[1] - pose[1])
                + 0.03 / math.radians(10.0) * abs(math.remainder(goal[2] - pose[2], 2 * math.pi)))
        best = self._appr if self._appr is not None and self._appr[2] == key else None
        if best is None or left < best[0] - 0.03:
            self._appr = (left, t, key)
            return False
        return t - best[1] > self.p.approach_stall

    def _s_approach(self, t, inp, out, q):
        if not self._drive(inp.pose, self.pose_goal, out):
            if self._stalled(t, inp.pose, self.pose_goal) and self.target is not None:
                o = self.target
                o.status = "failed"
                self.unreached += 1                       # not a try at it: max_objects counts picks and grasps
                out.twist = (0.0, 0.0, 0.0)
                self._appr = None
                self._set("STOW", t, f"object {o.id}: can't get to it (no headway for {self.p.approach_stall:.0f} s: "
                                     "the way is blocked)")
                self.target = None
            return
        self._appr = None
        self.t_req = t + self.p.settle
        self._set("CHECK", t)

    def _s_check(self, t, inp, out, q):
        """The close look from the sweet spot (or look_back short of it): is the object where the far look said?"""
        out.want_depth = t >= self.t_req
        f = inp.depth
        if f is None or f.t < self.t_req:
            return
        self.t_req = math.inf
        pose = self._pose_at(f.t)
        P = fv.points(f)
        P = P[np.hypot(P[:, 0], P[:, 1]) > 0.23]                  # as fv.detect: the robot's own bumper out
        dets_b, h, _ = fv.detect_points(P, f.T_base_cam[:2, 3], np.random.default_rng(7))
        dets = fv.to_frame(dets_b, pose)
        o = self.target
        others = [x for x in self.map.tracked if x is not o and x.status not in ("picked", "gone")]

        def mine(d):                                      # nearer the target than any other known thing (Dec 10, the
            r = math.hypot(d.x - o.det.x, d.y - o.det.y)  # pen: a knocked-over piece's retry took the ball 6 cm away)
            return r < 0.08 and all(math.hypot(d.x - x.det.x, d.y - x.det.y) > r for x in others)
        near = [d for d in dets if mine(d)]
        if not near:
            o.status = "gone"
            self._set("STOW", t, f"object {o.id} not there on the close look")
            self.target = None
            return
        d = min(near, key=lambda d: math.hypot(d.x - o.det.x, d.y - o.det.y))
        moved = math.hypot(d.x - o.det.x, d.y - o.det.y)
        self.map.replace(o, d)
        others = [x for x in dets if x is not d and not x.big]
        if others:                                        # its neighbours, seen closer than the far look could (d
            self.map.update(t, [d] + others)              # first: it holds the target, nearest pairs match first)
        if h is not None:                                 # its points and its neighbours', for the grasp planner
            db = dets_b[dets.index(d)]
            near_pts = np.max(np.abs(P[:, :2] - (db.x, db.y)), axis=1) < 0.2
            Ph = P[near_pts].copy()
            Ph[:, 2] = h[near_pts]
            self.cloud = dict(pose=tuple(pose), P=Ph, cam=f.T_base_cam[:2, 3].copy())
        if d.width > self._width_cap() or d.big:
            o.status = "skipped"
            self.skipped += 1
            self._set("STOW", t, f"object {o.id}: {1000 * d.length:.0f} x {1000 * d.width:.0f} mm, too big for the gripper")
            return
        bx, by = self._base_from_odom(inp.pose, d.x, d.y)
        lx, ly = self._look_spot()
        if (not self.p.fixed_base and (moved > 0.02 or math.hypot(bx - lx, by - ly) > 0.04)
                and self.close_looks < 2):
            self.close_looks += 1
            self._approach_goal(inp.pose)
            self._set("APPROACH", t, f"re-centre on object {o.id} ({100 * moved:.1f} cm off)")
            return
        if self.p.look_back > 0:                          # seen: slide in to the sweet spot, the heading kept
            sx, sy = self.p.sweet
            c, s = math.cos(inp.pose[2]), math.sin(inp.pose[2])
            self.pose_goal = (d.x - (c * sx - s * sy), d.y - (s * sx + c * sy), inp.pose[2])
            self.checked = d
            self._set("CREEP", t, f"in {100 * self.p.look_back:.0f} cm to object {o.id}")
            return
        self._plan_grasp(t, inp, q, d)

    def _s_creep(self, t, inp, out, q):
        if self._drive(inp.pose, self.pose_goal, out):
            self._plan_grasp(t, inp, q, self.checked)

    def _grasp_for(self, pose, d: fv.Detection, q_seed):
        """(tool point at the hover, at the grasp, q at the hover, gripper opening) for detection d (odom)."""
        bx, by = self._base_from_odom(pose, d.x, d.y)
        yaw_b = math.remainder(d.yaw - pose[2], math.pi)
        close_dir = yaw_b + math.pi / 2                       # close across the short side
        dirs = (close_dir, close_dir + math.pi)
        if self.mode == "tower" and self.is_block(d):
            # a tower's block is closed across its faces, whichever pair turns the wrist least: held askew it
            # leans on the fixed finger and topples off the tower when let go (the sim, Nov 7)
            dirs = tuple(yaw_b + k * math.pi / 2 for k in range(4))
        elif d.length - d.width < 0.006:                      # round or square: whichever turns the wrist least
            close_dir = math.atan2(by - self.kin.mount[1], bx - self.kin.mount[0]) + math.pi / 2
            dirs = (close_dir, close_dir + math.pi)
        if self.p.close_across:                               # his rule: always along the robot's left-right
            dirs = (math.pi / 2, -math.pi / 2)
        best = None
        for yaw in dirs:
            o = np.array([math.cos(yaw), math.sin(yaw), 0.0])
            ctr = np.array([bx, by, 0.0])
            tool = ctr - o * (d.width / 2 + self.p.side_clear)
            tool[2] = max((self.p.tip_z_low if d.top < self.p.low_top else self.p.tip_z) +
                          self.kin.cfg.pads["fingertip_below_tool"], self.p.grip_mid * d.top)
            hover = tool + np.array([0, 0, d.top + self.p.hover_dz])
            qh = self.kin.ik(hover, DOWN, yaw=yaw, seed=q_seed, flip_ok=False)
            if qh is None or not self.kin.clear(qh)[0]:
                continue
            if best is None or abs(qh[4]) < abs(best[2][4]):
                best = (hover, tool, qh, yaw)
        return best

    def _width_cap(self) -> float:
        """The widest footprint box tried: the box grasp's max_width, or the planner's plan_width (it finds a narrower
        way across, or says there is none)."""
        return max(self.p.max_width, self.p.plan_width) if self.p.planner else self.p.max_width

    def _grasp_params(self, d=None) -> gp.GraspParams:
        p = self.p
        tower_block = d is not None and self.mode == "tower" and self.is_block(d)
        return gp.GraspParams(side_clear=p.side_clear, open_full=p.open_full, open_margin=p.open_margin,
                              max_width=p.max_width, tip_z=p.tip_z, tip_z_low=p.tip_z_low, low_top=p.low_top,
                              hover_dz=p.hover_dz, grip_mid=p.grip_mid,
                              close_psi=math.pi / 2 if p.close_across else None, tilt_ok=p.tilt and not tower_block and self.mode != "tower")

    def _cloud_now(self, pose):
        """(the close look's points, the camera's x, y) in base_link where the base stands now (it may have crept in
        since), or None."""
        c = self.cloud
        if c is None:
            return None
        (x0, y0, a0), P = c["pose"], c["P"]
        ca, sa = math.cos(a0), math.sin(a0)
        ox, oy = x0 + ca * P[:, 0] - sa * P[:, 1], y0 + sa * P[:, 0] + ca * P[:, 1]
        bx, by = self._base_from_odom(pose, ox, oy)
        cx, cy = c["cam"]
        cam = self._base_from_odom(pose, x0 + ca * cx - sa * cy, y0 + sa * cx + ca * cy)
        return np.stack([bx, by, P[:, 2]], axis=1), np.array(cam)

    def _planned(self, t, pose, d, q):
        """grasp.plan's best grasp on the close look's points, or None (no points, no grasp passes)."""
        got = self._cloud_now(pose)
        if got is None:
            return None
        P, cam = got
        bx, by = self._base_from_odom(pose, d.x, d.y)
        gpar = self._grasp_params(d)
        sc = gp.scene_from_points(P, (bx, by), cam, gpar)
        if sc is None:
            self.log(f"{self.state}: the grasp planner found nothing raised at object {self.target.id}")
            return None
        tried = []
        for dx, dy, hd, pitch in self.tried:             # from where it is seen now (a missed grasp nudges it)
            tx, ty = self._base_from_odom(pose, d.x + dx, d.y + dy)
            tried.append((tx, ty, math.remainder(hd - pose[2], 2 * math.pi), pitch))
        w0 = time.perf_counter()
        gs = gp.plan(self.kin, sc, q, gpar, tried=tried, log=self.log)
        if not gs:
            return None
        g = gs[0]
        # box-like (its cells fill its footprint's box): the wrist camera's box fit may move the grasp (REFINE); an L,
        # a mug's handle: its box's middle isn't the grasp's, so not
        g.terms["boxy"] = bool(sc.obj.sum() * sc.cell ** 2 > 0.8 * max(d.length * d.width, 1e-6))
        self.log(f"grasp: {gp.describe(g)} ({1000 * (time.perf_counter() - w0):.0f} ms, "
                 f"{len(gs)} passed)")
        return g

    def _plan_grasp(self, t, inp, q, d):
        if self.p.planner and not (self.mode == "tower" and self.is_block(d)):
            pg = self._planned(t, inp.pose, d, q)
            if pg is not None:
                if not self._go(t, q, pg.q_hover, gripper=pg.opening):
                    self.log(f"grasp: no clear path to the planned grasp's hover ({self.no_path}): the box grasp")
                else:
                    c, s_ = math.cos(inp.pose[2]), math.sin(inp.pose[2])
                    cx, cy = pg.centre[0], pg.centre[1]
                    self.grasp = dict(det=d, hover=pg.hover, tool=pg.tool, yaw=pg.yaw, q=pg.q_hover, opening=pg.opening,
                                      seen=(d.x, d.y),
                                      a=pg.a, o=pg.o, pitch=pg.pitch, line=pg.line, tip=pg.tip, centre=pg.centre,
                                      planned=True, boxy=pg.terms.get("boxy", False),
                                      width=pg.width, odom=(inp.pose[0] + c * cx - s_ * cy, inp.pose[1] + s_ * cx + c * cy,
                                                            math.remainder(pg.yaw + inp.pose[2], 2 * math.pi), pg.pitch))
                    self.grasp_info = dict(how="planned", pitch=round(pg.pitch), width_mm=round(1000 * pg.width),
                                           jaw_mm=round(1000 * pg.gap), score=round(pg.score, 2), why=gp.describe(pg))
                    self.refines = 0
                    self._set("HOVER", t, f"over object {self.target.id}: {gp.describe(pg)}")
                    return
            else:
                self.log(f"grasp: no planned grasp on object {self.target.id}: the box grasp")
        if d.width > self.p.max_width:                    # wider than the box grasp takes, and no plan on it
            self.target.status = "skipped"
            self.skipped += 1
            self._set("STOW", t, f"object {self.target.id}: {1000 * d.length:.0f} x {1000 * d.width:.0f} mm, no grasp "
                                 "across it fits the gripper")
            return
        g = self._grasp_for(inp.pose, d, q)
        if g is None:
            self.target.status = "failed"
            self.failed += 1
            bx, by = self._base_from_odom(inp.pose, d.x, d.y)
            self._set("STOW", t, f"object {self.target.id}: no grasp within reach (at {bx:.2f}, {by:.2f} from the "
                                 f"robot, {1000 * d.length:.0f} x {1000 * d.width:.0f} mm)")
            return
        hover, tool, qh, yaw = g
        qh[5] = self._open_q(d.width)
        if not self._go(t, q, qh, gripper=qh[5]):
            self.target.status = "failed"
            self.failed += 1
            self._set("STOW", t, f"object {self.target.id}: no clear path to the hover")
            return
        c, s_ = math.cos(inp.pose[2]), math.sin(inp.pose[2])
        self.grasp = dict(det=d, hover=hover, tool=tool, yaw=yaw, q=qh, opening=qh[5], a=DOWN.copy(),
                          o=np.array([math.cos(yaw), math.sin(yaw), 0.0]), pitch=90.0, line=None,
                          tip=float(tool[2] - self.kin.cfg.pads["fingertip_below_tool"]),
                          odom=(d.x, d.y, math.remainder(yaw + inp.pose[2], 2 * math.pi), 90.0))
        self.grasp_info = dict(how="box", pitch=90, width_mm=round(1000 * d.width), score=None,
                               why="fingers straight down across its footprint's short side")
        self.refines = 0
        self._set("HOVER", t, f"over object {self.target.id}")

    def _s_hover(self, t, inp, out, q):
        if self._arrived(t, q):
            self.t_req = t + 0.25
            self._set("REFINE", t)

    def _s_refine(self, t, inp, out, q):
        out.want_wrist = t >= self.t_req
        f = inp.wrist
        if f is None or f.t < self.t_req:
            if t - self.t_req > self.p.wrist_wait and self.t_req != math.inf:
                # no wrist frame (the real SO-101 has no wrist camera: it waited here for ever, Dec 6): the depth's spot
                self.t_req = math.inf
                self.log("REFINE: no wrist frame: grasping on the depth estimate")
                self._descend(t, q)
            return
        self.t_req = math.inf
        g = self.grasp
        pose = self._pose_at(f.t)
        bx, by = self._base_from_odom(pose, g["det"].x, g["det"].y)
        guess = fv.Detection(bx, by, g["det"].top, g["det"].length, g["det"].width,
                             math.remainder(g["det"].yaw - pose[2], math.pi), g["det"].n)
        r = refine(f, guess)
        if r is not None:
            c, s = math.cos(pose[2]), math.sin(pose[2])
            d = fv.Detection(pose[0] + c * r.x - s * r.y, pose[1] + s * r.x + c * r.y, guess.top, r.length,
                             min(r.width, g["det"].width + 0.01), math.remainder(r.yaw + pose[2], math.pi), r.n)
            shift = math.hypot(r.x - bx, r.y - by)
            turn = abs(math.remainder(r.yaw - guess.yaw, math.pi / 2))
            squaring = self.mode == "tower" and self.is_block(d) and turn > math.radians(4)
            if g.get("planned"):
                # a planned grasp: moved by the wrist camera's shift, its closing line and tilt kept; only on a box-like
                # thing (the wrist's fit is a box: an L's box middle moved the grasp off its bar, the sim, Dec 9)
                if shift > self.p.refine_planned_max:
                    self.log(f"REFINE: the wrist camera puts it {1000 * shift:.0f} mm off the close look: "
                             "grasping on the close look")
                elif shift > self.p.refine_tol and self.refines < self.p.refine_moves and g.get("boxy"):
                    self.refines += 1
                    if self._shift_grasp(t, q, r.x - bx, r.y - by):
                        self._set("HOVER", t, f"wrist camera: {1000 * shift:.0f} mm off, moving over it")
                        return
                self._descend(t, q)
                return
            elif (shift > self.p.refine_tol or squaring) and self.refines < self.p.refine_moves:
                self.refines += 1
                gg = self._grasp_for(inp.pose, d, q)
                if gg is not None:
                    hover, tool, qh, yaw = gg
                    qh[5] = g["opening"]
                    self._move(t, q, [qh])
                    self.grasp.update(det=d, hover=hover, tool=tool, yaw=yaw, q=qh, a=DOWN.copy(), pitch=90.0,
                                      o=np.array([math.cos(yaw), math.sin(yaw), 0.0]), line=None,
                                      tip=float(tool[2] - self.kin.cfg.pads["fingertip_below_tool"]))
                    self._set("HOVER", t, f"wrist camera: {1000 * shift:.0f} mm off, moving over it")
                    return
            self.grasp["det"] = d
        else:
            self.log("REFINE: the wrist camera didn't find it: grasping on the stereo estimate")
        self._descend(t, q)

    def _fingers(self, g=None):
        """(approach, yaw) for the grasp's lines: straight down the yaw turns the roll, tilted the roll is kept."""
        g = g or self.grasp
        return (DOWN, g["yaw"]) if g.get("pitch", 90.0) > 89.0 else (np.asarray(g["a"], float), None)

    def _shift_grasp(self, t, q, dx: float, dy: float) -> bool:
        """A planned grasp moved (dx, dy) m (base_link): its hover again (IK), the arm there; False if out of reach."""
        g = self.grasp
        d3 = np.array([dx, dy, 0.0])
        appr, yaw = self._fingers(g)
        hover = np.asarray(g["hover"], float) + d3
        qh = (self.kin.ik(hover, appr, yaw=yaw, seed=self.goal, flip_ok=False) if yaw is not None
              else self.kin.ik(hover, appr, None, seed=self.goal))
        if qh is None or not self.kin.clear(qh)[0]:
            return False
        qh[5] = g["opening"]
        self._move(t, q, [qh])
        g.update(hover=hover, tool=np.asarray(g["tool"], float) + d3, q=qh, line=None)
        if "centre" in g:
            g["centre"] = np.asarray(g["centre"], float) + d3
        return True

    def _descend(self, t, q):
        """In along the fingers to the grasp (REFINE's end, with or without a wrist frame): the planned line, or one
        worked out from where the arm is."""
        g = self.grasp
        appr, yaw = self._fingers(g)
        wps = g.get("line") if self.refines == 0 and g.get("line") else \
            mo.line(self.kin, q if self.refines == 0 else self.goal, g["tool"], appr, yaw)
        if wps is None:
            self._fail(t, q, "no straight way down")
            return
        self._line(t, self.goal, wps, gripper=self.grasp["opening"])
        self.stages["attempted"] = True
        self._set("DESCEND", t)

    def _s_descend(self, t, inp, out, q):
        if self._arrived(t, q, 0.04):
            g = self.goal.copy()
            g[5] = self.q_closed
            self._move(t, self.goal, [g])
            self.motion.t[-1] = t + 0.6                      # close over 0.6 s
            if self.jaw is not None:
                self.jaw.reset()
            self._jaw_q, self._jaw_t = None, None
            self._set("CLOSE", t)

    def _jaw_current(self, inp):
        cur = getattr(inp.arm, "current", None)
        return None if cur is None or len(cur) < 6 else float(cur[5])

    def _held(self, inp, q) -> bool:
        """Something in the fingers. With the jaw's own calibration: the current climbed short of where the jaw
        closes on nothing (or, no current read, the jaw stopped short of it); else the CAD model's gap."""
        if self.jaw is None:
            # the fingers stopped apart (the narrowest thing it picks is ~8 mm; closed on nothing they meet at 3 mm)
            return gap_at(self.kin.cfg, q[5]) > HELD_GAP
        c, cur = self.jaw.cal, self._jaw_current(inp)
        if cur is None:
            return q[5] > c.closed + c.margin
        return self.jaw.contact() or self.jaw.holding(q[5], cur)

    def _s_close(self, t, inp, out, q):
        cur = self._jaw_current(inp)
        if self.jaw is not None and cur is not None:
            self.jaw.update(q[5], cur)
        # judged once the jaw has stopped (still for jaw_still_s), at most close_wait after the close began: read while
        # it still closed (Dec 14, the robot: 1 s in, ~20 deg open) a jaw shutting on nothing counted as holding
        if self._jaw_t is None or abs(q[5] - self._jaw_q) > self.p.still_rad:
            self._jaw_q, self._jaw_t = float(q[5]), t
        waited = t - self.t_state
        if waited < 1.0 or (t - self._jaw_t < self.p.jaw_still_s and waited < self.p.close_wait):
            return
        held = self._held(inp, q)
        up = self.grasp["tool"] + np.array([0, 0, self.p.lift])
        appr, yaw = self._fingers()
        wps = mo.line(self.kin, self.goal, up, appr, yaw, step=0.01)
        if not held:
            self._fail(t, q, f"missed (gripper at {math.degrees(q[5]):.0f} deg)", wps)
            return
        if wps is None:
            self._move(t, self.goal, [self.poses["ready"]], gripper=self.q_closed)
        else:
            self._line(t, self.goal, wps, gripper=self.q_closed)
        how = (f"jaw {math.degrees(q[5]):.0f} deg, {1000 * cur:.0f} mA" if self.jaw is not None and cur is not None
               else f"{1000 * gap_at(self.kin.cfg, q[5]):.0f} mm")
        self._set("LIFT", t, f"holding object {self.target.id} ({how})")

    def _fail(self, t, q, why, wps=None):
        """A grasp that missed (or a dropped object): up, the arm out of the cameras' way (stow), a fresh close look
        (the fingers may have nudged it), then the grasp again from there."""
        self.tries += 1
        o = self.target
        if self.grasp is not None and self.grasp.get("odom") is not None:
            gx, gy, gh, gpitch = self.grasp["odom"]       # the next plan counts this one down: a different grasp
            sx, sy = self.grasp.get("seen", (gx, gy))
            self.tried.append((gx - sx, gy - sy, gh, gpitch))
        if self.tries > self.p.retries:
            o.status = "failed"
            self.failed += 1
            self._set("STOW", t, f"object {o.id}: {why}; giving up after {self.tries} tries")
            self.target = None
            return
        self.recheck = True
        self.close_looks = 0
        self._set("STOW", t, f"object {o.id}: {why}; try {self.tries + 1} after a fresh look")

    def _s_lift(self, t, inp, out, q):
        if not self._arrived(t, q, 0.05):
            return
        dropped = (q[5] <= self.jaw.cal.closed + self.jaw.cal.margin if self.jaw is not None
                   else gap_at(self.kin.cfg, q[5]) <= HELD_GAP)   # the jaw closed all the way: nothing in it
        if dropped:
            self._fail(t, q, "dropped it on the way up")
            return
        self.stages["grasped"] = True
        gap = float(gap_at(self.kin.cfg, q[5]))
        o = self.target
        # zc, yc, skew: where it sits in the fingers (tool frame), until the wrist camera says otherwise: pressed
        # against the fixed finger, centred across the pads, square. Its centre half its own width from that finger:
        # the gap reads wider than what it holds (a 40 mm cube read 45.7 mm in the sim), half of it put a tower's
        # block 3 mm off; a block's side is its height (the depth reads that well)
        width = min(gap, self.grasp["det"].width, o.det.top if self.mode == "tower" else math.inf)
        self.held = dict(id=o.id, width=round(gap, 4), height=round(o.det.top, 4), yaw=self.grasp["yaw"],
                         tip=float(self.grasp.get("tip", self.grasp["tool"][2] - self.kin.cfg.pads["fingertip_below_tool"])),
                         zc=width / 2, yc=0.0, skew=0.0, seen=False, pitch=float(self.grasp.get("pitch", 90.0)))
        if self.held["pitch"] <= 89.0:
            # a tilted grip: where the tool point is from the thing's middle on the floor, in the arm plane's terms (out
            # from the arm, left across it, up), and which side the fixed finger is: a put-down keeps the grip as taken
            g, m = self.grasp, self.kin.mount[:2]
            ctr = np.asarray(g.get("centre", g["tool"]), float)
            u = ctr[:2] - m
            u /= max(float(np.linalg.norm(u)), 1e-9)
            left = np.array([-u[1], u[0]])
            side = 1.0 if float(np.asarray(g["o"])[:2] @ left) >= 0 else -1.0
            dd = np.asarray(g["tool"], float) - np.array([ctr[0], ctr[1], 0.0])
            self.held.update(rel=(float(dd[:2] @ u), -side * width / 2, float(g["tool"][2])), side=side)
        if self.keep and self.p.held_look:
            self.t_req = t + 0.25
            self._set("HELD_LOOK", t)
            return
        self._after_lift(t, inp, q)

    def _s_held_look(self, t, inp, out, q):
        """The block in the fingers through the wrist camera (the arm still, lifted clear of the floor)."""
        out.want_wrist = t >= self.t_req
        f = inp.wrist
        if f is None or f.t < self.t_req:
            if t - self.t_req > 2.0:                      # no wrist frame: carry on as if square
                self.log("HELD_LOOK: no wrist frame")
                self._after_lift(t, inp, q)
            return
        self.t_req = math.inf
        h, g = self.held, self.grasp
        side = min(g["det"].width, h["height"])
        top_x = -(h["height"] - float(g["tool"][2]))      # the top face's height over the tool point, along the fingers
        r = held_block(f, self.kin.tool(q), side, h["width"], top_x)
        if r is None:
            self.log("HELD_LOOK: the wrist camera didn't find the block's edge: placing it as if centred")
        else:
            # its bottom along the fingers from the tool point: where it goes down to (it can ride up as it's gripped)
            h.update(zc=r.zc, yc=r.yc, skew=r.skew, bottom_x=r.top_x + h["height"], seen=True)
            self.log(f"HELD_LOOK: {1000 * r.yc:+.0f} mm across the pads, {math.degrees(r.skew):+.0f} deg in the fingers, "
                     f"{1000 * (top_x - r.top_x):+.0f} mm up")
        self._after_lift(t, inp, q)

    def _after_lift(self, t, inp, q):
        """Lifted and held: a tower's block gripped askew goes down again to be gripped square, a kept one is carried,
        anything else goes to the bin."""
        gap = self.held["width"]
        # a cube's side: its height (the depth reads it well; a footprint seen askew reads wide)
        side = min(self.grasp["det"].width, self.target.det.top)
        # askew: turned in the fingers, as the wrist camera saw it; unseen, the jaws closed wider than the block (a
        # rougher sign: the gap reads a few mm wide even square, 5.7 mm for a 40 mm cube in the sim)
        askew = (abs(self.held["skew"]) > self.p.regrip_skew if self.held["seen"] else
                 gap > side + self.p.regrip_gap)
        if self.mode == "tower" and askew and self.regrips.get(self.target.id, 0) < 1:
            # held askew (the jaws wider than the block): straight back down where it was, then picked again
            o = self.target
            self.regrips[o.id] = self.regrips.get(o.id, 0) + 1
            pose = inp.pose
            c, s_ = math.cos(pose[2]), math.sin(pose[2])
            gy = self.grasp["yaw"]                        # where it was: the tool's spot, the object beside it
            bx = self.grasp["tool"][0] + math.cos(gy) * gap / 2
            by = self.grasp["tool"][1] + math.sin(gy) * gap / 2
            self.place = dict(x=pose[0] + c * bx - s_ * by, y=pose[1] + s_ * bx + c * by, z=0.0, yaw=None,
                              tower=False, ahead=False, regrip=True)
            why = (f"{1000 * gap:.0f} mm for {1000 * side:.0f}" if gap > side + self.p.regrip_gap else
                   f"turned {math.degrees(self.held['skew']):.0f} deg in the fingers")
            self.held.update(zc=gap / 2, yc=0.0, skew=0.0)  # back where it was: the grip as it closed
            self.held.pop("bottom_x", None)
            self._set("P_HOVER", t, f"object {o.id} held askew ({why}): down again to grip it square")
            return
        if self.keep:                                    # Fetch, the tower: carry it instead of the bin
            o = self.target
            o.status = "picked"
            # building, the block is carried up high: at "ready" it hung in the D435's view and hid the tower's top
            # from the look before stacking (it read 43 mm for an 80 mm tower in the sim, and the next block went
            # down into it)
            if self.mode != "tower" and self.carry == "here":
                self._set("CARRY", t, f"holding object {o.id} where it lifted it")
                return
            carry = self.poses["high" if self.mode == "tower" else "ready"].copy()
            carry[5] = self.q_closed
            if not self._go(t, q, carry, gripper=self.q_closed):
                self._halt(t, q, f"no checked way to carry object {o.id} ({self.no_path})")
                return
            self._set("CARRY", t, f"carrying object {o.id}")
            return
        self.held = None                                 # a tidy's: straight to the bin
        drop = self.poses["drop"].copy()
        drop[5] = self.q_closed
        if not self._go(t, q, drop, gripper=self.q_closed, allow_bin=True):
            self._halt(t, q, f"no checked way to the bin with object {self.target.id} ({self.no_path})")
            return
        self._set("TO_BIN", t)

    def _s_to_bin(self, t, inp, out, q):
        if self._arrived(t, q, 0.05):
            g = self.goal.copy()
            g[5] = q_for_gap(self.kin.cfg, 0.07)
            self._move(t, self.goal, [g])
            self._set("RELEASE", t)

    def _jaw_open(self, t, q) -> bool:
        """The jaw's opening move has played and the jaw is there (or stopped: still for jaw_still_s), then let_go s for
        the thing to fall. A fixed wait (0.8 s) ended it early at a slow speed (Dec 14, the robot at 20 %: the open,
        played from the closed goal at -10 deg, hadn't reached the jaw's 28 deg on the object yet, and the stow closed
        it again: the arm carried the object back)"""
        if t - self.t_state < 0.2 or (self.motion is not None and not self.motion.done(t)):
            self._jaw_q, self._jaw_t, self._open_t = None, None, None
            return False
        if self._open_t is None:
            if self._jaw_t is None or abs(q[5] - self._jaw_q) > self.p.still_rad:
                self._jaw_q, self._jaw_t = float(q[5]), t
            there = abs(q[5] - self.goal[5]) < math.radians(5.0)
            if not there and t - self._jaw_t < self.p.jaw_still_s and t - self.t_state < self.p.open_wait:
                return False
            self._open_t = t
        return t - self._open_t >= self.p.let_go

    def _s_release(self, t, inp, out, q):
        if not self._jaw_open(t, q):
            return
        o = self.target
        if o is not None:
            o.status = "picked"
        self.picked += 1
        self.stages["released"] = True
        oid = o.id if o is not None else (self.held or {}).get("id", "?")
        self.held = None
        self._set("STOW", t, f"object {oid} in the bin ({self.picked} so far)")
        self.target = None
        self.motion = None

    # -- carrying and putting down (Fetch, Block tower) ---------------------------------------------------------------
    def is_block(self, d: fv.Detection) -> bool:
        lo, hi = self.p.block_size
        return lo <= d.top <= hi and lo <= d.width <= hi and d.length <= self.p.block_long and not d.big

    def _to_bin(self, t: float, q):
        drop = self.poses["drop"].copy()
        drop[5] = self.q_closed
        if not self._go(t, q, drop, gripper=self.q_closed, allow_bin=True):
            self._halt(t, q, f"no checked way to the bin ({self.no_path})")
            return
        self._set("TO_BIN", t, "what it holds goes in the bin")

    def _s_carry(self, t, inp, out, q):
        if not self._arrived(t, q, 0.05):
            return
        self.motion = None
        if self.mode == "tower" and self.tower is not None:
            tw = self.tower
            self.place = dict(x=tw["x"], y=tw["y"], z=tw["top"], yaw=tw["yaw"], tower=True, ahead=False)
            self._begin_place(t, inp.pose)
            return
        self.outcome = self.done_reason = "held"
        self._set("DONE", t, f"holding object {self.held['id']}")

    def _begin_place(self, t, pose):
        pl = self.place
        if self.p.fixed_base and not pl["ahead"]:         # no base to bring it there: from here, if the arm reaches
            if pl["tower"]:
                self.t_req = t + self.p.settle
                self._set("P_CHECK", t, f"to put object {self.held['id']} on the tower ({self.tower['n']} high)")
            else:
                self._set("P_HOVER", t, f"to put object {self.held['id']} down at ({pl['x']:.2f}, {pl['y']:.2f})")
                self.fresh = True
            return
        if pl["ahead"]:                                   # where it stands: no driving
            self.pose_goal = None
            self._set("P_HOVER", t, "putting it down ahead")
            self.fresh = True
            return
        heading = math.atan2(pl["y"] - pose[1], pl["x"] - pose[0])
        if math.hypot(pl["x"] - pose[0], pl["y"] - pose[1]) < 0.45 + self.p.look_back:
            heading = pose[2]
        sx, sy = (self._look_spot() if pl["tower"] else self.p.sweet)
        c, s_ = math.cos(heading), math.sin(heading)
        self.pose_goal = (pl["x"] - (c * sx - s_ * sy), pl["y"] - (s_ * sx + c * sy), heading)
        self._set("P_APPROACH", t, f"to put object {self.held['id']} down at ({pl['x']:.2f}, {pl['y']:.2f})"
                                    + (f" on the tower ({self.tower['n']} high)" if pl["tower"] else ""))

    def _s_p_approach(self, t, inp, out, q):
        if not self._drive(inp.pose, self.pose_goal, out):
            return
        if self.place["tower"]:
            self.t_req = t + self.p.settle
            self._set("P_CHECK", t)
            return
        self._set("P_HOVER", t)

    def _s_p_check(self, t, inp, out, q):
        """The close look at the tower: where it is and how high (a depth frame from after the base settled)."""
        out.want_depth = t >= self.t_req
        f = inp.depth
        if f is None or f.t < self.t_req:
            return
        self.t_req = math.inf
        pose = self._pose_at(f.t)
        dets = fv.to_frame(fv.detect(f, rng=np.random.default_rng(11)), pose)
        tw, pl = self.tower, self.place
        near = [d for d in dets if math.hypot(d.x - tw["x"], d.y - tw["y"]) < self.p.tower_find]
        if not near:                                      # knocked over, or out of sight: a new base where it was
            self.log(f"P_CHECK: the tower isn't there: object {self.held['id']} starts a new one")
            pl["z"], pl["yaw"] = 0.0, None
            tw.update(n=0, top=0.0)
        else:
            d = min(near, key=lambda d: math.hypot(d.x - tw["x"], d.y - tw["y"]))
            if d.top < tw["top"] - 0.02:                  # lower than it was built: fallen, or the view is blocked
                self.log(f"P_CHECK: the tower reads {1000 * d.top:.0f} mm, built to {1000 * tw['top']:.0f}: "
                         "going by what is seen")
            # the top seen (the highest points) rather than the count: a block not quite flat says so
            tw.update(x=d.x, y=d.y, top=d.top, yaw=d.yaw)
            pl.update(x=d.x, y=d.y, z=tw["top"], yaw=d.yaw)
        if self.p.look_back > 0:                          # seen: slide in to the sweet spot, the heading kept
            sx, sy = self.p.sweet
            c, s_ = math.cos(inp.pose[2]), math.sin(inp.pose[2])
            self.pose_goal = (pl["x"] - (c * sx - s_ * sy), pl["y"] - (s_ * sx + c * sy), inp.pose[2])
            self._set("P_CREEP", t, f"in {100 * self.p.look_back:.0f} cm to the tower (top {1000 * tw['top']:.0f} mm)")
            return
        self._set("P_HOVER", t)

    def _s_p_creep(self, t, inp, out, q):
        if self._drive(inp.pose, self.pose_goal, out):
            self._set("P_HOVER", t)

    def _place_tool(self, pose, z_bottom: float, yaw: float):
        """The tool point that puts the held object's bottom at z_bottom over the place (odom), the fingers turned to
        yaw (base frame). The tool point is the fixed finger's face (_grasp_for brings it side_clear from the object's
        side); closing, the moving jaw pushes the object against it: its centre is half its width from the tool point,
        on the closing line (zc), and yc across the pads (HELD_LOOK; 0 unseen). Fingers down, the tool's z axis is the
        closing line (yaw) and its y axis a quarter turn left of it."""
        pl, h = self.place, self.held
        bx, by = self._base_from_odom(pose, pl["x"], pl["y"])
        o = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        across = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        tool = np.array([bx, by, 0.0]) - o * h.get("zc", h["width"] / 2) - across * h.get("yc", 0.0)
        # the fingertips were h["tip"] over the floor at the grasp, the object's bottom on it (or where HELD_LOOK saw it)
        tool[2] = z_bottom + h.get("bottom_x", h["tip"] + self.kin.cfg.pads["fingertip_below_tool"])
        return tool

    def _place_tilted(self, pose, z_bottom: float):
        """(tool, a, o) that put a thing held by a tilted grip down with its bottom at z_bottom over the place: the grip
        as it was taken (its tilt; the tool point from the thing's middle on the floor: out from the arm, left across
        its plane, up), turned to the arm's plane at the place."""
        pl, h = self.place, self.held
        bx, by = self._base_from_odom(pose, pl["x"], pl["y"])
        u = np.array([bx, by]) - self.kin.mount[:2]
        u /= max(float(np.linalg.norm(u)), 1e-9)
        left = np.array([-u[1], u[0]])
        r_out, r_left, r_up = h["rel"]
        pr = math.radians(h["pitch"])
        a = np.array([math.cos(pr) * u[0], math.cos(pr) * u[1], -math.sin(pr)])
        o = np.array([h["side"] * left[0], h["side"] * left[1], 0.0])
        xy = np.array([bx, by]) + r_out * u + r_left * left
        return np.array([xy[0], xy[1], z_bottom + r_up]), a, o

    def _s_p_hover(self, t, inp, out, q):
        if self.fresh and self.held.get("pitch", 90.0) <= 89.0 and not self.place["tower"]:
            # held by a tilted grip: down as it was taken (the arm's plane at the place)
            self.fresh = False
            tool, a, o = self._place_tilted(inp.pose, self.place["z"] + self.p.place_dz)
            qh = gp.ik_grasp(self.kin, tool, a, o, q)
            if qh is None or not self.kin.clear(qh)[0]:
                self._place_failed(t, q, "no reach over the spot (tilted grip)")
                return
            qh[5] = self.q_closed
            if not self._go(t, q, qh, gripper=self.q_closed):
                self._place_failed(t, q, f"no checked way over the spot ({self.no_path})")
                return
            self.place.update(grip_yaw=math.atan2(o[1], o[0]), a=a, o=o)
            return
        if self.fresh:
            self.fresh = False
            pl, h = self.place, self.held
            pose = inp.pose
            # line the held block up with the one below (a square block: any quarter turn), the least wrist roll; its
            # faces are turned skew from the grip's (HELD_LOOK), so the grip turns that much less
            base_yaw = h["yaw"] if pl["yaw"] is None else math.remainder(pl["yaw"] - pose[2] - h.get("skew", 0.0),
                                                                        2 * math.pi)
            best = None
            for k in range(4):
                yaw = math.remainder(base_yaw + k * math.pi / 2 if pl["yaw"] is not None else h["yaw"] + k * math.pi,
                                     2 * math.pi)                # the fingers' yaw is kept unwrapped (it was 6.2 rad, Nov 9)
                if pl["yaw"] is None and k > 1:
                    break
                tool = self._place_tool(pose, pl["z"] + self.p.place_dz, yaw)
                qh = self.kin.ik(tool, DOWN, yaw=yaw, seed=q, flip_ok=False)
                if qh is None or not self.kin.clear(qh)[0]:
                    continue
                if best is None or abs(qh[4]) < abs(best[1][4]):
                    best = (yaw, qh)
            if best is None:
                tool = self._place_tool(pose, pl["z"] + self.p.place_dz, base_yaw)
                self.events.append((round(t, 2), "P_HOVER", f"no reach: tool {np.round(tool, 3).tolist()}, grip yaw "
                                    f"{math.degrees(base_yaw):.0f} deg, held "
                                    f"{ {k: round(float(h[k]), 3) for k in ('yaw', 'width', 'zc', 'yc', 'tip', 'bottom_x') if k in h} }, "
                                    f"arm {np.round(q, 2).tolist()}"))
                self._place_failed(t, q, "no reach over the spot" + (" (the tower is too high)" if pl["tower"] else ""))
                return
            yaw, qh = best
            qh[5] = self.q_closed
            if not self._go(t, q, qh, gripper=self.q_closed):
                self._place_failed(t, q, f"no checked way over the spot ({self.no_path})")
                return
            self.place["grip_yaw"] = yaw
            return
        if self._arrived(t, q):
            pl = self.place
            if "a" in pl:                                # a tilted grip: down with the fingers as they are
                tool = self._place_tilted(inp.pose, pl["z"] + self.p.place_gap)[0]
                wps = mo.line(self.kin, self.goal, tool, pl["a"], None)
            else:
                tool = self._place_tool(inp.pose, pl["z"] + self.p.place_gap, pl["grip_yaw"])
                wps = mo.line(self.kin, self.goal, tool, DOWN, pl["grip_yaw"])
            if wps is None:
                self._place_failed(t, q, "no straight way down")
                return
            self._line(t, self.goal, wps, gripper=self.q_closed)
            self._set("P_DESCEND", t)

    def _s_p_descend(self, t, inp, out, q):
        if self._arrived(t, q, 0.04):
            g = self.goal.copy()
            g[5] = self._open_q(self.held["width"])
            self._move(t, self.goal, [g])
            self.motion.t[-1] = t + 0.6
            self._set("P_OPEN", t)

    def _s_p_open(self, t, inp, out, q):
        """Opened: only the moving jaw let go; the object still leans on the fixed finger (the tool point), and straight
        up dragged a block off the tower in the sim. So first slide the fixed finger off its side (away from the
        object, release_slide), then up."""
        if not self._jaw_open(t, q):
            return
        yaw = self.place["grip_yaw"]
        appr, ly = (self.place["a"], None) if "a" in self.place else (DOWN, yaw)
        p0 = self.kin.tool(self.goal)[:3, 3]
        side = p0 - self.p.release_slide * np.array([math.cos(yaw), math.sin(yaw), 0.0])
        wps = mo.line(self.kin, self.goal, side, appr, ly, step=0.004)
        up = None
        if wps:
            up = mo.line(self.kin, wps[-1], side + np.array([0.0, 0.0, self.p.rise]), appr, ly, step=0.01)
        if wps and up:
            self._line(t, self.goal, wps, up)                # slide off, stop, then up
        else:
            wps = mo.line(self.kin, self.goal, p0 + np.array([0.0, 0.0, self.p.rise]), appr, ly, step=0.01)
            if wps:
                self._line(t, self.goal, wps)
            else:
                self._move(t, self.goal, [self.poses["ready"]])
        self._set("P_RISE", t)

    def _s_p_rise(self, t, inp, out, q):
        if not self._arrived(t, q, 0.05):
            return
        held, pl = self.held, self.place
        self.held, self.place = None, None
        if pl.get("regrip"):                              # put back to grip it square: a fresh look, then again
            o = self.target
            if o is not None:
                o.status = "new"
            self.target = None
            self._set("STOW", t, f"object {held['id']} down again: a fresh look, then a square grip")
            return
        self.stages["released"] = True
        self.picked += 1
        if self.mode == "tower" and self.tower is not None:
            tw = self.tower
            tw["n"] += 1
            tw["top"] = pl["z"] + held["height"]
            if tw["n"] == 1:                              # it started a new tower: it is the base now
                tw.update(x=pl["x"], y=pl["y"])
            self._set("STOW", t, f"tower: {tw['n']} high (top {1000 * tw['top']:.0f} mm)")
            return
        self.outcome = "placed"
        self.done_reason = "placed"
        self.stopping = True                              # STOW ends the task
        self._set("STOW", t, f"object {held['id']} put down")

    def _place_failed(self, t, q, why: str):
        """It can't put it down there: into the bin instead (it never lets go somewhere it hasn't checked)."""
        self.outcome = self.done_reason = f"place failed: {why}"
        if self.mode == "tower":
            self.mode = "keep"                            # the tower is over
        self.stopping = True
        self.place = None
        self.log(f"P: {why}: into the bin")
        self._to_bin(t, q)
