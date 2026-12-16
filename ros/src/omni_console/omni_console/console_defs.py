"""Definitions shared by the console core's modules (missions.py and its mixins): the missions, verbs, limits,
settings, Reply and the small helpers. ROS-free."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass

VERSION = "0.4.0"                 # the console protocol: the page warns when it differs from the robot's
MISSIONS = ("IDLE", "MANUAL", "GOTO", "EXPLORE", "PATROL", "CATCH", "THROWER", "FOLLOW", "PROGRAM", "CALIBRATE",
            "TIDY", "FETCH", "MESSAGE", "TOWER", "DANCE", "GOALIE", "MOTORS", "OBJECT")
MODE_OF = {"IDLE": "IDLE", "MANUAL": "TELEOP", "GOTO": "TELEOP", "EXPLORE": "TELEOP", "PATROL": "TELEOP",
           "CATCH": "CATCH", "THROWER": "THROWER", "FOLLOW": "TELEOP", "PROGRAM": "TELEOP",
           "CALIBRATE": "TELEOP", "TIDY": "PICK", "FETCH": "PICK", "MESSAGE": "TELEOP", "TOWER": "PICK",
           "DANCE": "TELEOP", "GOALIE": "TELEOP", "MOTORS": "WHEELS", "OBJECT": "PICK"}   # mission -> mode_manager mode
                                    # (FETCH and OBJECT switch; OBJECT: picking a thing a camera named, console_objects)
N_WHEELS = 4                       # the drive motors, in the firmware's order: the kinematics' FL, RL, RR, FR
WHEEL_NAMES = ("front-left", "rear-left", "rear-right", "front-right")   # (cad/v16 base.py NAMES, 45 / 135 / 225 / 315 deg)
WHEEL_SHORT = ("FL", "RL", "RR", "FR")
WHEEL_CAN = (1, 3, 4, 2)           # their CAN ids (fw_params_arm.h DM_IDS; test_wheels checks): reading order on the robot,
                                   # FL 1, FR 2, RL 3, RR 4 (Dec 1)


def wheel_label(i: int) -> str:
    """A wheel (0-based, the firmware's order) as an operator finds it: 'front-left (CAN 1)'."""
    return f"{WHEEL_NAMES[i]} (CAN {WHEEL_CAN[i]})" if 0 <= i < N_WHEELS else f"wheel {i + 1}"
WHEEL_TEST_MAX = 37.2              # rad/s: the motor's own limit, the firmware's motor-test cap (firmware.h WHEEL_TEST_MAX
                                   # = fw_params_arm.h MAX_WHEEL_SPEED: 0.95 x the arm robot's AK40-10 no-load speed at
                                   # 24 V, measured Nov 13: 355 rpm; it was 44.9, its ERPM limit, from the maker's chart)
WHEEL_TEST_ACCEL = 20.0            # rad/s^2: the firmware's default motor-test ramp (firmware.h WHEEL_TEST_ACCEL) ...
WHEEL_TEST_ACCEL_MAX = 2000.0      # ... and the most it takes (protocol 9, CMD a_brake: WHEEL_TEST_ACCEL_MAX)
WHEEL_PROFILE_MAX_S = 60.0         # s: the longest motor-test profile (motors_run)
ARM_POSES = ("stow", "ready", "high", "drop", "look")   # look: the wrist camera ahead, 24 deg up (omni_arm pick.py)
ARM_JOG_MAX = 30.0                 # deg: one jog of one joint (omni_arm's motion.JOG_MAX)
ARM_STALE = 2.0                    # s without /arm/state: the arm node isn't running
SCENE_FRESH = 2.0                  # s: the Arm page's scene (omni_arm /arm/scene) older than this is asked again
NAV_MISSIONS = ("GOTO", "EXPLORE", "PATROL")
JAM_MOVE = 0.5          # m: getting this far from where it was is headway (Nav2's backup recovery moves 0.3 m)
EXPLORE_NEAR = 0.3      # m from a frontier goal for EXPLORE_NEAR_S (robot time): there (the lidar sees all round).
EXPLORE_NEAR_S = 8.0    # Nav2 wants 0.10 m and in a small room MPPI hovered 0.17 m short in the goal's inflation for
                        # 100 s (Nov 25, hm9, bathroom 1). Not at once: a new map's first goals are 0.5-0.7 m off and
                        # cutting them short left slam_toolbox no travel to add a scan: "nothing left" at 2 m² (hm10)
BLOCK_AHEAD, BLOCK_R = 0.7, 0.45   # m: Explore's learned no-go spot, on the plan this far ahead, this big (missions
                        # _block_ahead). Nav2 applies its keepout filter after inflation, so the disc must close a 1 m
                        # corridor by itself (0.15 m left a strip the planner took, hm20); its edge stays 0.25 m from
                        # the robot's centre, off the robot's own cell
HOME_RETRIES, HOME_RETRY_S = 2, 10.0   # Explore's drive back: Nav2 giving up is tried again this often, after this
                        # long (a floor-camera mark may clear; Nov 25, hm12 gave up at once with the map done)
EXPLORE_PASSES, EXPLORE_PASS_WAIT = 3, 15.0   # Explore's skipped openings: tried again this many times when nothing
                        # else is left, the first at once, the later ones this long (robot s) after the last failure
                        # (Nov 28: a person in a doorway failed Fast Explore's goals at once; one pass went home early)
BACKOUT_CLEAR = 0.29    # m from walls (and floor marks) Nav2 can plan from: its robot_radius 0.24 + a cell. Nearer, a
                        # goal's failure is the robot's spot, not the goal's (missions _backout)
BACKOUT_MAX = 2.0       # m of its own trail Explore backs out along, at most
BACKOUT_SPEED = 0.12    # m/s backing out (the drive guard still shapes it)
BACKOUT_S = 30.0        # s (robot time): a back-out ends after this, there or not
BACKOUT_STALL = 0.5     # m: a stall on the way to a frontier backs out at least this far (missions _backout)
BACKOUT_MOVED = 0.2     # m: a back-out that moved the robot this far restarts the jam check's headway
TRAIL_STEP, TRAIL_N = 0.1, 60   # m between the trail's points, points kept (6 m)
# Nov 26 (world:=course): MPPI stalls in tight gaps (a 0.8 m gap leaves the robot's centre ~0.3 m: nearly every sampled
# trajectory clips the inscribed zone, so it asks ~0.02 m/s and sits; the home's 24 in door). After CREEP_AFTER s of no
# headway toward a goal the console follows Nav2's own plan (NavFn keeps it centred) CREEP_LEN m at CREEP_SPEED on the
# manual input, the guard still shaping it, then hands back to MPPI. Once per spot (headway resets it)
CREEP_AFTER = 10.0      # s (robot time) of no headway
CREEP_LEN = 1.5         # m of the plan, from its point nearest the robot
CREEP_SPEED = 0.12      # m/s
CREEP_S = 30.0          # s (robot time): a creep ends after this, there or not
CREEP_LOOK, CREEP_CLEAR = 0.45, 0.20   # m: a creep stops for a floor-camera obstacle (not a lidar wall) this far along
                        # its path and this near it (Nov 28: a creep pushed a shoe 0.63 m; the guard sees only the lidar)
# a creep or a back-out that hasn't moved the robot NO_PROGRESS_M in NO_PROGRESS_S (robot time) ends there (Nov 27: in a
# home Explore one sat 30 s and ended 0.01 m from where it began, held by the guard at a jamb; five such took ~2 min)
NO_PROGRESS_M, NO_PROGRESS_S = 0.03, 4.0
FLOOR_STALE = 2.0       # s without the height map's state (2 Hz): it isn't running
FLOOR_GRACE = 3.0       # s the floor camera may be blind while Explore drives before it stops
FLOOR_WAIT = 45.0       # s Explore waits at the start for the map and the floor camera
DRIVE_MISSIONS = ("MANUAL", "FOLLOW", "PROGRAM", "CALIBRATE")   # the console drives: drive_output()
LAUNCHER_RPMS = (2500.0, 3000.0, 3500.0, 4000.0, 4500.0)        # the launcher calibration's shots (est: the range used)
MANUAL_TIMEOUT = 0.3               # s: the console's stick stops counting (dead man released, tab closed, Wi-Fi gone)
ZERO_TAIL = 0.3                    # s of zero twist after that, then silence (Nav2 / Foxglove / the joystick may drive)
# Explore's goals go to Nav2 with its tree that replans at 1 Hz and has no recoveries (Nov 27): with the default one a
# frontier NavFn couldn't reach (sunk into a wall's inflation as the map grew, or the robot's own spot too near one)
# ran spin, wait 5 s, back up, spin, wait 5 s (~18 s) before the goal failed: 102 s of a 7 min home Explore stood
# still in that. Explore picks another frontier at once instead
EXPLORE_BT = "navigate_w_replanning_time.xml"
# m from a frontier goal: the next goal is picked (as though this one were reached) and sent while the robot still rolls
# toward it, not after it stopped there (Nov 28: a home Fast Explore stopped at each of its ~50 goals for 0.5-1.5 s
# waiting for the next map and plan, ~45 s of a 353 s run, and braked to 0 and accelerated again every few metres)
EXPLORE_HANDOFF = 1.0
MAP_WAIT = 6.0                     # s Explore waits for a fresh /map after a goal ends (slam_toolbox's interval is 2 s)
KID_SPEED = 0.8                    # m/s, the firmware's kid cap (shown, not enforced, here)
FLY_RPM_MAX = 6000.0               # the console's slider; the firmware caps by profile (kid lower)
TILT_RANGE = (-30.0, 40.0)         # deg, the module's travel
MAP_NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")
NEW_MAP = "_new"                   # places / routes made while mapping, before the map has a name
VERBS = ("ping", "schema", "stop", "mission", "goto", "cancel", "set", "place_save", "place_delete", "explore",
         "patrol", "route_save", "route_delete", "thrower", "fire", "slam_new", "slam_save", "slam_load",
         "initial_pose", "follow", "program_save", "program_delete", "program_run", "zone_save", "zone_delete",
         "edge_save", "edge_delete", "slow_save", "slow_delete", "calib", "calib_start", "calib_measure",
         "calib_shot", "calib_fit", "calib_mounts", "calib_mounts_start", "calib_board", "calib_board_clear",
         "calib_priors", "calib_mounts_use",
         "calib_record", "calib_clear", "player_set", "stats", "health", "maint_done", "tidy", "arm", "say", "hear",
         "ai_lease", "move", "find", "pick", "task", "look", "room_save", "room_delete", "tf", "frames",
         "preflight", "tests", "test_record", "activity", "fetch", "message", "tower", "dance", "goalie", "clip",
         "ai_mission", "motors", "motors_run", "express", "speed", "relocalize", "slam_host", "nav_host",
         "vio_reset", "objects_set", "object_act")
CLIP_NAME = re.compile(r"^clip-[0-9]{10,16}\.wav$")   # the supervisor's /api/clip names
AI_VERBS = ("ai_lease", "move", "find", "pick", "task", "look", "tf", "frames", "ai_mission", "object_act")   # the AI client's own
AI_MISSIONS = ("fetch", "message", "tower", "dance", "goalie")    # what ai_mission starts (console_fun.py), as a task
# what a person's command (the page, the voice) takes the robot back from the AI with
HUMAN_VERBS = ("stop", "mission", "goto", "cancel", "explore", "patrol", "thrower", "fire", "follow", "program_run",
               "calib_start", "calib_mounts_start", "calib_board", "tidy", "arm", "slam_new", "slam_load", "fetch", "message", "tower", "dance", "goalie",
               "motors", "motors_run", "object_act")
HUMAN_HOLD = 10.0                  # s after a person takes over that the AI may not start motion
# the firmware's profile limits, fw_params_arm.h ADULT_LIMITS / KID_LIMITS: m/s, yaw rad/s, yaw rad/s^2
FW_LIMITS = {"adult": (3.68, 4.0, 15.0), "kid": (0.8, 2.0, 7.5)}
# the speed mode (Dec 1, Fernando): slow | medium | fast for all driving, held by mode_manager (/speed_mode): the RC's
# switch C while the radio is linked, else the console's choice (the verb "speed"). Each mode's top speed as robot.yaml
# sets it (speed_slow / medium / fast; test_speed_mode checks), shown until mode_manager reports its own. slow is the
# firmware's kid profile. Dec 5 (Fernando): the one global limit for every driver (the AI, nav goals, sticks, RC; no
# separate AI cap), nothing above 2 m/s for now; each mode also a turn rate (turn_slow / medium / fast, rad/s). The AI
# asks for slow / medium / fast per request, never above the mode in force. Dec 14 (Fernando): crawl, a super slow
# mode for testing, the console's only (held whatever the radio's switch says); each mode also an arm speed (arm_*, a
# fraction of the servos' no-load speed) that caps every arm motion
SPEED_MODES = ("crawl", "slow", "medium", "fast")
SPEED_CAPS = {"crawl": 0.3, "slow": 0.8, "medium": 1.4, "fast": 2.0}
SPEED_TURNS = {"crawl": 0.8, "slow": 2.0, "medium": 2.5, "fast": 3.0}
SPEED_ARMS = {"crawl": 0.2, "slow": 0.5, "medium": 0.75, "fast": 1.0}
SPEED_START = "slow"               # mode_manager's start on the robot (robot.yaml speed_mode)
# Fast mode's nav (design.md 5, world:=course Go To tours and Explore, Nov 27; at every speed since Dec 1, Fernando:
# "keep navfast and just cap it with 3 different speed limits"): its speeds, under the speed mode's cap, and the robot
# nodes' parameters it sets (normal = robot.yaml / nav2.yaml's value, fast). test_fast_mode checks the normal column
# against those files
FAST_SPEED = 2.0                   # m/s: Go To and Patrol (the firmware's adult cap)
FAST_EXPLORE = 1.5                 # m/s: Explore (1.0-2.0 mapped the course in ~5.5 min each, 0.5 in 9.7; SLAM held)
FAST_EXPLORE_FREE = 2.0            # m/s: Explore with explore.no_drops (no camera limits; SLAM held to 2 m/s, Nov 27)
FAST_TURN = 180.0                  # deg/s: the face's turn rate (the firmware allows 229)
FAST_PARAMS = {
    "height_map": {"brake": (0.8, 2.5), "latency": (0.0, 0.25), "v_unknown": (0.25, 0.5), "rate": (5.0, 10.0),
                   "publish_rate": (2.0, 10.0)},
    "velocity_smoother": {"max_accel": ([2.0, 2.0, 3.2], [2.5, 2.5, 6.0]),
                          "max_decel": ([-2.0, -2.0, -3.2], [-2.5, -2.5, -6.0])},
    "heading_node": {"yaw_accel": (3.2, 6.0)},
    "controller_server": {"FollowPath.ax_max": (2.0, 2.5), "FollowPath.ax_min": (-2.0, -2.5),
                          "FollowPath.ay_max": (2.0, 2.5), "FollowPath.ay_min": (-2.0, -2.5)},
}
# Fast mode on a full map (Nov 27, Fernando: "once the house has been mapped ... as fast as physically possible, assuming
# the lower-level lidar checks never let it crash"): Go To and Patrol on a saved map (SLAM localizing, its no-go zones
# keeping the robot off drops such as the den) drive at the firmware's physical top. The floor camera's limits for unseen
# floor and low things are off (a suspected drop still slows it), the collision monitor's slowdown off: obstacles are the
# lidar guard's (mode_manager), which stops every drive short of what the lidar sees at any speed. Explore (a map being
# made) keeps the camera's limits
FAST_FULL_SPEED = 3.5              # m/s: Nav2's top speed (the firmware's 3.68 straight ahead scales the wheels at their cap)
# Nav2's controllers (nav2.yaml controller_plugins, picked per goal on /controller_selector): omni_cpp's holonomic path
# follower and its racing line on a full map, at any speed (Fernando, Nov 27: "make this follower the default when
# navigating a fully mapped area"); MPPI where the map is still being made (Explore) (MPPI chose 0.3-1 m/s in rooms and
# doorways whatever its critics; Regulated Pure Pursuit was slower still). The console sets the follower's v_max to
# the goal's speed (mission_node nav_limits), so its line is planned for the speed it drives
CONTROLLER, FAST_FULL_CONTROLLER = "FollowPath", "FastFollow"
# On a full map (Go To / Patrol on a saved map, normal or Fast; Nov 27, Fernando: "assume a fully mapped house"): a
# suspected drop at a floor edge drawn on the map (the family room's ramps) doesn't slow it, and the drawn edge joins the
# floors either side (height_map trust_edges; undrawn drops still slow it), and Nav2's twists sweep the guard's turn fan
# over its latency only (mode_manager guard_world_fan: the controller resends its world-fixed way every cycle, so the
# face turning at a corner isn't a drive into the wall)
FULL_MAP_PARAMS = {
    "mode_manager": {"guard_world_fan": (False, True)},
    "height_map": {"trust_edges": (False, True)},
}
# Fast mode's Explore drives the holonomic follower too (Nov 27, Fernando: "apply this speed and follower to exploring
# and creating a map from scratch"): its racing line on the growing map's global costmap (unknown space an obstacle,
# as NavFn plans), Nav2's twists sweeping the guard's fan over its latency only, and the collision monitor's slowdown
# off as on a full map (obstacles are the lidar guard's): its 1.2 s footprint approach held the follower's commands at
# zero 120 s of a 12.4 min home Explore (frontiers sit by walls and doorways)
FAST_EXPLORE_PARAMS = {
    "mode_manager": {"guard_world_fan": (False, True)},
    "collision_monitor": {"FootprintApproach.enabled": (True, False)},
}
# ... and with explore.no_drops (Fernando: "assume the den doors are closed and therefore the robot can't fall on that
# step"): no limit for floor the camera hasn't seen or low things, at FAST_EXPLORE_FREE. A suspected drop (a ramp seen
# from its top) still slows it: a new map has no drawn edges to trust
NO_DROPS_PARAMS = {
    "height_map": {"floor_limit": (True, False)},
}
FAST_FULL_PARAMS = {             # (mode_manager's speed_cap went with the speed modes: their caps rule, Dec 1)
    "height_map": {"floor_limit": (True, False)},
    "collision_monitor": {"FootprintApproach.enabled": (True, False)},
    "controller_server": {"FollowPath.vx_max": (2.0, FAST_FULL_SPEED), "FollowPath.vx_min": (-2.0, -FAST_FULL_SPEED),
                          "FollowPath.vy_max": (2.0, FAST_FULL_SPEED)},
}
AI_TTL = (1.0, 10.0)               # s: the AI lease's time to live, its range (omni_mcp renews a 3 s lease every 1 s)
AI_IDLE = 1800.0                   # s: a lease holder with no command (renewals aside) this long yields to a new session
AI_TIMEOUT = {"goto": (120.0, 300.0), "pick": (180.0, 180.0), "arm_pose": (30.0, 60.0), "find": (15.0, 15.0),
              "mission": (600.0, 1800.0)}
AI_MOVE_MAX = 300.0                # s: the longest move (its default deadline: 1.5 x the estimate + 10 s)
FIND_SHAPES = ("square", "round", "long", "any")
FIND_STALE = 30.0                  # s: a find older than this can't be picked from (find again)
FAULTS_STOP_AI = ("ESTOP", "FAULT_STOP", "LOW_BATT", "LINK_LOST", "MOTOR_ERR", "MOTOR_SILENT")
NAME = re.compile(r"^[^\x00-\x1f]{1,40}$")
SAY_MAX = 200                      # characters the Say box sends at once
# the Say box's expressions: what the face shows while it says the line (omni_face moments: mood, antic)
EXPRESSIONS = {"auto": (None, None), "happy": ("happy", "smile"), "excited": ("surprised", "wheee"),
               "sad": ("sad", None), "worried": ("worried", None), "sleepy": ("sleepy", "yawn"),
               "love": ("happy", "love"), "silly": ("happy", "giggle"), "wink": (None, "wink"),
               "thinking": ("focused", "think")}
# the feelings the robot can be asked to feel (the say verb's "feel"; omni_face affect.EMOTIONS, kept equal by a test)
FEELINGS = ("neutral", "content", "happy", "excited", "proud", "affection", "relieved", "curious", "surprised",
            "startled", "focused", "effort", "worried", "frustrated", "sad", "tired", "bored")
# the antics the console can ask for (the Face tab's tricks; omni_face moments.ANTICS)
TRICKS = ("sing", "hum", "whistle", "dance", "giggle", "smile", "wink", "love", "yawn", "nap", "sneeze", "hiccup",
          "babble", "look", "dizzy", "sigh", "quip")


# -- features: what the robot offers, for the page's workspaces (the page draws what the robot lists) ----------------
# The page groups features into workspaces: home (the modes: driving by hand and every task), map, payload (the fitted
# payload's: arm or catch), see, test and robot (the menu). needs: caps that must be up (summary()["caps"]: nav, arm,
# catch, collision, sim); a feature that isn't available (a cap down, or a failing preflight check: checks.unavailable,
# the status's "avail") is shown greyed with the reason, or hidden if optional (the parked catch robot, the sim's
# tools). card: a Home card's text (a task anyone can start); start: the verb its card's button sends (None: it opens
# its page instead; open: it sends it and opens the page). moves: it drives the base or the arm by itself (the
# preflight's motion failures refuse it). base: it drives the base, by hand too (missing drive motors refuse it;
# base and moves: the base drives itself, which a silent IMU refuses).
# A feature the page has no page for gets a generic one: its card text, its settings (Setting.tabs) and its start.
# server: it works without the robot's software (the page server's own tools: the supervisor, camera_snap); every
# other page offers to start the software until it answers. The supervisor serves this list too (GET /api/features),
# so the page shows every page before the robot's software runs.
# Dec 5: See is Sensors (the lidar, the IMU, the base's samples and the motors moved in from Test), Test is Check; the
# ids stay (they are the groups' keys)
WORKSPACES = (("home", "Home"), ("map", "Map"), ("payload", "Payload"), ("see", "Sensors"), ("test", "Check"),
              ("robot", "Robot"))


def _feature(id_, label, group, needs=(), optional=False, mission=None, card="", start=None, moves=False, hint="",
             server=False, base=False):
    return dict(id=id_, label=label, group=group, needs=list(needs), optional=optional, mission=mission, card=card,
                start=start, moves=moves, hint=hint, server=server, base=base)


FEATURES = (
    _feature("home", "Overview", "home", server=True),
    _feature("manual", "Drive", "home", mission="MANUAL", base=True,
             card="Drive it yourself: gamepad, keyboard or the pads on the screen.",
             start=dict(verb="mission", args=dict(name="MANUAL"), open=True)),
    _feature("tidy", "Tidy", "home", ("arm",), mission="TIDY", moves=True, base=True,
             card="Picks up small things from the floor and drops them in its bin.", start=dict(verb="tidy")),
    _feature("follow", "Follow", "home", mission="FOLLOW", moves=True, base=True,
             card="Follows the nearest person, or plays tag at a gentle speed.",
             start=dict(verb="follow", args=dict(mode="follow"))),
    _feature("fetch", "Fetch", "home", ("arm",), mission="FETCH", moves=True, base=True,
             card="\"Bring me the red block\": finds it, picks it up and brings it to you."),
    _feature("tower", "Block tower", "home", ("arm",), mission="TOWER", moves=True, base=True,
             card="Stacks the blocks it finds on the floor into a tower.", start=dict(verb="tower")),
    _feature("message", "Messenger", "home", ("nav",), mission="MESSAGE", moves=True, base=True,
             card="Goes room to room until it finds someone, then tells them your message."),
    _feature("dance", "Dance party", "home", mission="DANCE", moves=True, base=True,
             card="Slides, spins and shimmies on the beat, and sings along.", start=dict(verb="dance")),
    _feature("goalie", "Goalie", "home", mission="GOALIE", moves=True, base=True,
             card="Roll a ball at it: it slides sideways to block, and keeps score.", start=dict(verb="goalie")),
    _feature("program", "Program", "home", mission="PROGRAM", moves=True, base=True,
             card="Line up moves (forward, turn, spin, wait, go to a place) and press Run."),
    _feature("call", "Call", "home", card="Telepresence: its camera big, drive it and talk through the robot.",
             hint="Telepresence: the camera big, drive and talk through the robot"),
    _feature("goto", "Go To", "map", ("nav",), mission="GOTO", moves=True, base=True,
             card="Click on the map, or pick a saved place."),
    _feature("patrol", "Patrol", "map", ("nav",), mission="PATROL", moves=True, base=True,
             card="Drives a saved route, once or in a loop."),
    _feature("explore", "Explore", "map", ("nav",), mission="EXPLORE", moves=True, base=True,
             card="Maps the house by itself, room by room.", start=dict(verb="explore", args=dict(new_map=False))),
    _feature("slam", "SLAM", "map", hint="New map, save, load, where the robot is"),
    _feature("mapedit", "Map edit", "map", hint="Places, routes, rooms, no-go zones, edges"),
    _feature("arm", "Arm", "payload", ("arm",), hint="Joints, poses, gripper, wrist camera"),
    _feature("catch", "Catch", "payload", ("catch",), optional=True, mission="CATCH", moves=True, base=True,
             card="Throw the ball to the robot: it catches it and throws it back (parked catch robot).",
             start=dict(verb="mission", args=dict(name="CATCH"))),
    _feature("thrower", "Thrower", "payload", ("catch",), optional=True, mission="THROWER", moves=True,
             hint="Flywheels, tilt and one ball, with the base parked"),
    _feature("cameras", "Cameras", "see", server=True),
    # Dec 14: Objects (design.md 4.16): what a camera names, its boxes live, tweaks and timing, right-click actions.
    # The catch robot's Vision page (its ball track, a camera preview) is shown only with the catch code running
    _feature("objects", "Objects", "see", hint="What the cameras name (YOLO): live boxes, settings, timing; right-click "
             "a thing to go beside it, follow or pick it (design.md 4.16)"),
    _feature("vision", "Vision", "see", ("catch",), optional=True, hint="The catch robot's ball track and a camera"),
    _feature("preflight", "Preflight", "test", hint="Automatic checks, nothing moves"),
    _feature("bringup", "Bring-up", "test", hint="Guided checks on the real robot (design.md 8)"),
    _feature("calibrate", "Calibrate", "test", mission="CALIBRATE", moves=True, base=True),
    _feature("base", "Base", "see", hint="The MCU's 200 Hz samples"),
    # a bench test a person runs and judges (wheels up): not "moves", so only what makes it impossible refuses it
    # (checks.BENCH: no MCU, other firmware, the e-stop), not a fault stop, a low pack, the IMU or a missing motor
    _feature("motors", "Motors", "see", mission="MOTORS",
             hint="Drive each wheel motor by itself, with the wheels off the ground"),
    _feature("lidar", "Lidar", "see", hint="The lidar from its serial port: model, health, scan modes, live turns",
             server=True),
    _feature("imu", "IMU", "see", hint="The BNO085 as the robot sees it (/imu): a box that turns with it, live charts"),
    _feature("vio", "VIO", "see", hint="The stereo visual-inertial odometry (OpenVINS): its tracks, health, speed "
             "against the wheels and SLAM, drift, timing (design.md 4.15; only with the VIO pair)"),
    _feature("faults", "Faults", "test", ("sim",), optional=True, hint="Break the sim robot on purpose"),
    _feature("face", "Face", "robot", needs=("face",)),
    _feature("health", "Health", "robot"),
    _feature("logbook", "Logbook", "robot", server=True),
    _feature("rc", "RC", "robot"),
    _feature("settings", "Settings", "robot", hint="Every console setting and the robot nodes' ROS parameters"),
    _feature("system", "System", "robot", server=True),
    _feature("version", "Version", "robot", server=True),
    _feature("ros", "ROS", "robot", server=True),
)
# Home's task list (Dec 5 overhaul, Fernando agreed the order): one row per task, by complexity, in fixed sections, so a
# task never moves when it becomes available. Each row's icon is the page's (web/js/icons.js, by feature id).
HOME_ORDER = (("Move", ("manual", "goto", "follow", "patrol", "explore")),
              ("Errands", ("message", "fetch", "tower", "tidy")),
              ("Play and talk", ("dance", "goalie", "program", "call", "catch")))
for _rank, (_sec, _id) in enumerate((sec, i) for sec, ids in HOME_ORDER for i in ids):
    next(f for f in FEATURES if f["id"] == _id).update(home=_sec, rank=_rank)
FEATURE = {f["id"]: f for f in FEATURES}
# the verbs that start a feature (the preflight's gate): verb -> feature; "mission" by its name
VERB_FEATURE = {"tidy": "tidy", "pick": "tidy", "goto": "goto", "explore": "explore", "patrol": "patrol",
                "follow": "follow", "program_run": "program", "move": "program", "calib_start": "calibrate",
                "calib_mounts_start": "calibrate", "calib_board": "calibrate",
                "thrower": "thrower", "fire": "thrower", "fetch": "fetch", "message": "message", "tower": "tower",
                "dance": "dance", "goalie": "goalie", "motors": "motors", "motors_run": "motors"}
# MANUAL is refused only by what stops driving by hand (missing drive motors, no MCU, the e-stop): a low pack or a
# fault stop leaves it, to drive to the charger (checks.FAULTS_BASE)
MISSION_FEATURE = {"CATCH": "catch", "THROWER": "thrower", "MOTORS": "motors", "MANUAL": "manual"}


@dataclass(frozen=True)
class Setting:
    key: str
    tabs: tuple
    label: str
    default: float | bool | str
    unit: str = ""
    lo: float | None = None
    hi: float | None = None
    step: float | None = None
    hint: str = ""
    options: tuple = ()              # a choice setting: its values

    def coerce(self, v):
        if self.options:
            v = str(v)
            if v not in self.options:
                raise ValueError(f"{self.label}: one of {', '.join(self.options)}")
            return v
        if isinstance(self.default, bool):
            if isinstance(v, str):
                v = v.strip().lower() in ("1", "true", "yes", "on")
            return bool(v)
        v = float(v)
        if not math.isfinite(v) or (self.lo is not None and v < self.lo) or (self.hi is not None and v > self.hi):
            raise ValueError(f"{self.label}: {self.lo:g} to {self.hi:g} {self.unit}".rstrip())
        return v

    def describe(self, value) -> dict:
        kind = "choice" if self.options else "bool" if isinstance(self.default, bool) else "float"
        d = dict(key=self.key, tabs=list(self.tabs), label=self.label, kind=kind, default=self.default, value=value,
                 unit=self.unit, hint=self.hint)
        if kind == "float":
            d.update(min=self.lo, max=self.hi, step=self.step)
        if kind == "choice":
            d.update(options=list(self.options))
        return d


SETTINGS = (
    # (manual.max_speed and manual.boost_speed went Dec 1: full stick is the speed mode's top speed)
    Setting("manual.max_turn", ("manual",), "Turn rate", 120.0, "deg/s", 20.0, 200.0, 10.0,
            "Turn speed at full twist (right stick, stick twist, Q / E)."),
    Setting("manual.expo", ("manual",), "Stick softness", 0.3, "", 0.0, 1.0, 0.05,
            "0 = linear. Higher makes small stick moves gentler for fine positioning; full stick is still full speed."),
    Setting("manual.obstacle_stop", ("manual", "settings"), "Obstacle slow-down", True,
            hint="The lidar guard, for all driving (this stick, the RC, the flight stick, navigation): full speed, then "
                 "it brakes to stop ~10 cm short of what the lidar sees and lets you creep the rest; never limits "
                 "driving away. Needs only the lidar. Off: nothing stops the robot. Hold it off for a moment with the "
                 "RC's channel 6 or the flight stick's button 3."),
    # the localization's speed cap (Dec 7, omni_slam loc_monitor locspeed.py: /localization/speed_cap/enable, latched)
    Setting("nav.slam_speed", ("settings",), "SLAM speed guard", True,
            hint="The robot drives itself slower while SLAM is late or correcting it a lot (navigation, tasks, the AI; "
                 "never the sticks or the RC): 0.6 m of odometry alone over SLAM's lateness, lower for big corrections, "
                 "never under 0.3 m/s. Off: it still shows what it would cap, without capping."),
    # design.md 4.15 (proposal, Dec 10): omni_vio's velocity into the EKF (/vio/enable, latched; the vio_monitor's gate)
    Setting("nav.vio", ("settings", "vio"), "VIO odometry", True,
            hint="While the stereo cameras' visual-inertial odometry is healthy, its velocity goes into the robot's "
                 "odometry (the EKF) beside the wheels, and the SLAM speed guard allows 1.5 m on odometry instead of "
                 "0.6. Off: VIO still runs and shows on its page and the Map, without steering anything. Only with "
                 "the VIO pair (vio:=true)."),
    # traction control (Dec 1, omni_cpp traction.hpp in mcu_link: these set its traction_* parameters, all driving). Tab
    # 'settings': Robot > Settings' Driving aids, with the guard, the D435's obstacles and the mood's pace (Dec 2)
    Setting("traction.on", ("settings",), "Traction control", True,
            hint="While the wheels slip as the robot speeds up, it asks the firmware for a gentler acceleration, then "
                 "lets it rise back once the floor holds. Never limits slowing down or stopping. Off: the firmware's own "
                 "acceleration always (its charts still show what it sees)."),
    Setting("traction.slip", ("settings",), "Wheel slip trigger", 0.08, "m/s", 0.02, 0.5, 0.01,
            "How far the four wheels may disagree while speeding up before it counts as a wheel slipping (one or two "
            "wheels spinning). Lower reacts sooner; too low and rollers or rug edges trip it."),
    Setting("traction.shortfall", ("settings",), "IMU shortfall trigger", 0.2, "m/s", 0.0, 1.0, 0.05,
            "How far the wheels may run ahead of the body (by the IMU) while speeding up before it counts as all four "
            "spinning alike, which the wheels can't see. 0 = don't use the IMU."),
    Setting("traction.a_min", ("settings",), "Lowest acceleration", 0.8, "m/s²", 0.3, 3.0, 0.1,
            "The gentlest it ever makes a start, however much it slips (the firmware's own: 2.8-4.3, 1.5 in Slow)."),
    Setting("traction.recover", ("settings",), "Recovery", 2.0, "m/s² per s", 0.5, 10.0, 0.5,
            "How fast the acceleration comes back after a slip (it holds 0.3 s first)."),
    Setting("rec.profile", ("settings",), "Flight recorder", "auto", options=("auto", "mcu", "pose", "medium", "lean", "full", "vio"),
            hint="What ● Rec records beside the MCU's black box (every byte to and from the MCU, always). mcu: nothing "
                 "more (free); pose: SLAM's pose and what localization, the guard and the limits said (light: the "
                 "odometry calibration needs it); medium: navigation, driving and the console without /tf, /odom and "
                 "the raw scan; lean: with them; full: every topic but pictures (too much for a Pi 4); vio: the VIO "
                 "pair's pictures, the IMUs, odometry, SLAM and VIO's own (to replay VIO offline; ~10 MB/s). auto: pose "
                 "on a Pi, full elsewhere."),
    Setting("motors.max_speed", ("motors",), "Top wheel speed", WHEEL_TEST_MAX, "rad/s", 0.5, WHEEL_TEST_MAX, 0.5,
            "Wheel speed at full stick (1 rad/s is about 10 rpm). The top is the firmware's cap, 0.95 of the motor's "
            "own no-load speed (the arm robot's AK40-10: 37.2 rad/s, 355 rpm; it tops out at ~38.5 on 24 V); lower "
            "it for gentler tests."),
    Setting("motors.expo", ("motors",), "Stick softness", 0.3, "", 0.0, 1.0, 0.05,
            "0 = linear. Higher makes small stick moves gentler; full stick is still the top speed."),
    Setting("motors.ramp", ("motors",), "Ramp", WHEEL_TEST_ACCEL, "rad/s²", 5.0, WHEEL_TEST_ACCEL_MAX, 5.0,
            "How fast the firmware changes each wheel's speed, for the stick and the profiles. 20 rad/s² is gentle "
            "(rest to full speed in ~2 s); 2000 is a step for a bare wheel (its motor's current limit sets the real "
            "rate). Letting go, STOP or leaving the test always ramps to rest at 20."),
    # (goto.speed, explore.speed, patrol.speed and nav.fast went Dec 1: navigation always drives as Fast mode did, at
    # its own speed for the task under the speed mode's cap)
    # (goto.max_speed went Dec 5: the speed mode is the one limit)
    Setting("goto.turn", ("goto",), "Turn rate", 90.0, "deg/s", 20.0, 180.0, 5.0,
            "Nav2's top turn rate, and how fast it turns to face the way it's going."),
    Setting("goto.facing", ("goto", "patrol", "explore"), "Driving", "forward",
            options=("forward", "axis", "agnostic", "spinning"),
            hint="forward: the face turns toward where it's going (it hands the turn back to Nav2 near the goal, to "
                 "end at the goal's heading). axis: the nearest side of the body (front, back, left or right) turns "
                 "toward where it's going, at most 45 deg: the least turning at the base's top speed, but the "
                 "floor camera often looks sideways or back. agnostic: Nav2 picks the heading (it often drives sideways). spinning: "
                 "it spins all the way there (Explore drives forward instead: spinning maps worse)."),
    Setting("goto.spin", ("goto", "patrol"), "Spin rate", 120.0, "deg/s", 45.0, 220.0, 5.0,
            "How fast it spins when driving is 'spinning' (the speed mode still caps turning: 115 / 143 / 172 deg/s)."),
    Setting("goto.stuck_time", ("goto", "patrol", "explore"), "Stuck after", 40.0, "s", 10.0, 180.0, 5.0,
            "On the way to a goal, this long without getting 0.5 m from where it was means it's stuck: it gives up "
            "the goal, says so and drives home (the place 'home', else where the task started). Stuck on the way home "
            "too: it stops and waits for help."),
    Setting("goto.goal_time", ("goto", "patrol", "explore"), "Time per goal", 60.0, "s", 20.0, 600.0, 10.0,
            "A goal not reached after this long plus three times its drive time (along Nav2's route, else the "
            "straight line) is stuck too (the same as above)."),
    Setting("explore.radius", ("explore",), "How far", 15.0, "m", 2.0, 30.0, 0.5,
            "Openings farther than this from where exploring started are left alone."),   # (10 until Nov 25: the
            # home's kitchen and back hall are 11.3 m from the family room and were never explored, hm12)
    Setting("explore.max_time", ("explore",), "Time limit", 30.0, "min", 1.0, 60.0, 1.0,   # (10 until Nov 25: the
            # home's whole reachable floor took ~12 min of robot time, hm16)
            "Stops exploring after this long, mapped or not."),
    Setting("explore.min_frontier", ("explore",), "Smallest opening", 0.5, "m", 0.2, 2.0, 0.1,
            "Gaps into unknown space narrower than this are ignored (chair legs, clutter)."),
    Setting("explore.no_drops", ("explore",), "No drops: doors shut", False,
            hint="Every drop in the house is closed off (the den's doors shut). Explore then drives at up to 2 m/s "
                 "(the speed mode still caps it) without the floor camera's limits for floor it hasn't seen; a ramp "
                 "seen from its top still slows it. Leave off where a step down is open."),
    Setting("explore.return_home", ("explore",), "Come back when done", True,
            hint="Drive back to where exploring started when nothing is left (or the time is up)."),
    Setting("patrol.mode", ("patrol",), "Order", "loop", options=("loop", "once", "back and forth"),
            hint="loop: last point back to the first. once: stop at the last point. back and forth: reverse at each "
                 "end."),
    Setting("patrol.laps", ("patrol",), "Laps", 0.0, "", 0.0, 100.0, 1.0, "How many times round; 0 = until stopped."),
    Setting("patrol.dwell", ("patrol",), "Wait at each point", 3.0, "s", 0.0, 300.0, 1.0,
            "Time the robot stays at every point before driving on."),
    Setting("catch.returns", ("catch",), "Throw back", True,
            hint="Throw the ball back to the thrower after each catch. Off: the robot keeps the ball."),
    Setting("catch.return_to", ("catch",), "Throw it to", "the thrower", options=("the thrower", "the other player"),
            hint="The other player: the pass game. Two people stand apart (2 m or more) and take turns; the robot "
                 "throws each ball it catches to the one who didn't throw it, and turns to face them."),
    Setting("follow.distance", ("follow",), "Distance", 1.0, "m", 0.6, 2.5, 0.1,
            "How far behind the person the robot keeps."),
    Setting("follow.speed", ("follow",), "Top speed", 0.6, "m/s", 0.2, 1.2, 0.05,
            "Follow's top speed (the speed mode still caps it)."),
    Setting("tag.speed", ("follow",), "Tag speed", 0.5, "m/s", 0.2, 0.8, 0.05,
            "How fast the robot chases in Tag (never above 0.8 m/s)."),
    Setting("program.speed", ("program",), "Speed", 0.3, "m/s", 0.1, 0.6, 0.05,
            "How fast programs drive their moves."),
    Setting("program.turn", ("program",), "Turn rate", 60.0, "deg/s", 20.0, 120.0, 5.0,
            "How fast programs turn and spin."),
    Setting("calib.distance", ("calibrate",), "Straight-line distance", 2.0, "m", 1.0, 4.0, 0.5,
            "How far the odometry check drives (more is more precise; leave room in front of the robot)."),
    Setting("calib.turns", ("calibrate",), "Spin turns", 3.0, "", 1.0, 5.0, 1.0,
            "How many turns the heading check spins."),
    Setting("tidy.max_objects", ("tidy",), "How many", 20.0, "", 1.0, 50.0, 1.0,
            "Stops after picking up this many things (the bin holds about a dozen small toys)."),
    # the robot's display and speaker, and the page's mirror of them (Face tab; omni_face display.py)
    Setting("face.on", ("face",), "Face on", False,
            hint="The robot's face, voice and feelings (omni_face's face_node). Off, the node isn't running at all: "
                 "nothing to say, no feelings, no CPU. The console starts and stops it at once (Dec 2: off by default "
                 "on the robot, to leave the Pi's CPU to navigation)."),
    Setting("face.gfx", ("face",), "Face graphics on the robot", True,
            hint="Draw the face on the robot's own screen. Off: nothing is drawn there (a small computer's CPU goes to "
                 "driving); the face still works for the mirror and the text lines. The Pi bench has no screen, so "
                 "its display never draws unless the mirror asks."),
    Setting("face.snd", ("face",), "Sound on the robot", True,
            hint="Play speech and sounds on the robot's speaker. Off: nothing is played there, and with the sound "
                 "mirror off too the voice isn't even made (the neural voice is the costly part)."),
    Setting("face.mirror_gfx", ("face",), "Mirror the face to this page", False,
            hint="Show the robot's face here, over the network, while the robot is far away. The robot draws a small "
                 "picture only while this page is asking for it (a few frames a second)."),
    Setting("face.mirror_snd", ("face",), "Hear the robot on this page", False,
            hint="Play on this page what the robot says and the sounds it makes (a second or two late). The robot "
                 "keeps the last few seconds of sound only while this is on."),
    Setting("face.antics", ("face",), "Antics", "normal", options=("off", "quiet", "normal", "lively"),
            hint="How often the robot looks around, hums, sings, yawns, naps or says something dry when nothing "
                 "else is going on (quiet: every few minutes, normal: every two to five minutes, lively: often). "
                 "Never during a throw or a fault."),
    Setting("face.humor", ("face",), "Humor", 75.0, "%", 0.0, 100.0, 5.0,
            hint="How funny it tries to be: 0 is plain and businesslike, 100 is a wisecrack whenever it can. Also "
                 "by voice: \"Omni, humor sixty percent\". Faults are always said plainly."),
    Setting("face.preset", ("face",), "Voice", "cbt_vocoder",
            options=("cbt_vocoder", "cbt_voc1", "cbt_voc2", "cbt_voc3", "cbt_voc4", "cbt_emotion", "cbt_dry", "deadpan"),
            hint="Who it sounds like (Fernando's pick, Nov 23: cbt_vocoder, Chatterbox Turbo's designed dry voice with "
                 "a reference clip per feeling through a soft vocoder; cbt_voc1-4 the same voice, steps more robotic; "
                 "cbt_emotion more feeling, cbt_dry the round-2 original). Made on the main PC with each line's "
                 "feeling (omni_face voice_server); deadpan is the robot's own Kokoro voice, the fallback when the PC's "
                 "voice service doesn't answer. (Dec 5: the other auditioned voices left the list; the PC still has "
                 "them, voice_engines.VOICES.)"),
    Setting("face.voice", ("face",), "Voice commands", "on", options=("off", "chat only", "on"),
            hint="Talk to the robot: its name first (\"Omni, follow me\"). Chat only: it answers and stops but "
                 "nothing else drives it. On: also follow, play catch, go to a saved place, explore. Off: the "
                 "microphones stay off."),
    # its feelings (omni_face affect.py, expression.py; Fernando, Nov 21: each channel tunable 0-10)
    Setting("emotion.on", ("face",), "Emotion", True,
            hint="The robot feels what happens to it (a pick that works, a grab that slips, praise, being pushed, a "
                 "flat battery) and shows it on its face, in its voice and sounds and, when they are free, with its "
                 "wheels and arm. Off: its moods and lines as before, nothing moves for a feeling."),
    Setting("emotion.speech", ("face",), "Talk", 5.0, "", 0.0, 10.0, 1.0,
            "How often it speaks up on its own: 0 only faults and answers to what you ask, 5 as designed, 10 chatty."),
    Setting("emotion.sounds", ("face",), "Chirps and sounds", 5.0, "", 0.0, 10.0, 1.0,
            "How often (and how loud) it chirps, says \"whoa!\" or plays its little sounds: 0 silent (fault alerts "
            "still sound), 5 as designed, 10 every chance it gets."),
    Setting("emotion.face", ("face",), "Face motion", 6.0, "", 0.0, 10.0, 1.0,
            "How much its eyes and mouth move and how far its expressions go: 0 calm (it still blinks and shows its "
            "mood faintly), 5 as designed, 10 cartoon."),
    Setting("emotion.base", ("face",), "Wheel gestures", 3.0, "", 0.0, 10.0, 1.0,
            "How often and how big its wheel gestures are (a happy wiggle when you praise it, a recoil when "
            "startled): only while it rests in Drive with nobody at the stick, never during a task. 0 never; at 10 "
            "the largest strays 6 cm and turns 14 deg, always back where it started."),
    Setting("emotion.arm", ("face",), "Arm gestures", 3.0, "", 0.0, 10.0, 1.0,
            "How often and how big its arm gestures are (a nod, a head tilt, a flinch): only while the arm is free "
            "and holds nothing, never during a pick. Every gesture is checked like any arm move and ends where it "
            "began. 0 never."),
    Setting("emotion.nav", ("face", "goto", "patrol", "explore", "follow", "settings"), "Mood sets driving pace", True,
            hint="On: a tired or sad robot drives up to 15 % slower on its own (Go To, Patrol, Explore, Follow); it "
                 "never drives faster than set. Off: navigation exactly as set, always."),
    Setting("emotion.sound_style", ("face",), "Reaction sounds", "mix", options=("mix", "voice", "chirps"),
            hint="What its reactions sound like: voice (\"whoa!\", \"hmm?\", \"ta-da!\" in its own voice), chirps "
                 "(beeps with the feeling's intonation, its robot language), or a mix."),
    Setting("tidy.radius", ("tidy",), "How far", 2.0, "m", 0.5, 5.0, 0.25,
            "Only things within this distance of where the tidy started. The tidy drives itself (not Nav2), slowly, "
            "and only through floor its camera has seen free; it checks the whole circle, then comes back."),
    Setting("fetch.to", ("fetch",), "Bring it to", "me", options=("me", "here"),
            hint="me: the nearest person it sees (it looks round for you if nobody is in view). here: back where the "
                 "fetch started."),
    Setting("tower.max_blocks", ("tower",), "How high", 4.0, "blocks", 2.0, 5.0, 1.0,
            "The tallest tower it builds (the arm reaches about 20 cm over the floor fingers-down)."),
    Setting("dance.routine", ("dance",), "Routine", "groove", options=("groove", "party", "robot"),
            hint="groove: slides, shimmies and a spin. party: circles and spins. robot: stiff square steps and poses."),
    Setting("dance.bpm", ("dance",), "Tempo", 110.0, "bpm", 60.0, 160.0, 5.0, "Beats per minute: match the music."),
    Setting("dance.speed", ("dance",), "Moves", 0.4, "m/s", 0.1, 0.6, 0.05,
            "How big and fast the moves are (it never strays more than 0.6 m from where it started)."),
    Setting("dance.seconds", ("dance",), "Length", 60.0, "s", 15.0, 300.0, 15.0, "How long the dance lasts."),
    Setting("goalie.width", ("goalie",), "Goal width", 1.2, "m", 0.6, 2.0, 0.1,
            "The goal it keeps, centred where it stood when the game started (mark the posts)."),
    Setting("goalie.speed", ("goalie",), "Dive speed", 1.2, "m/s", 0.3, 2.0, 0.1,
            "How fast it slides to block (the speed mode still caps it: Slow 0.8 m/s)."),
    # (ai.max_speed and ai.max_turn went Dec 5: the speed mode is the one limit; the AI asks slow / medium / fast)
)
SETTING = {s.key: s for s in SETTINGS}

# The saved settings' revision (console.json's "rev"; a file without one is rev 0). The console saves every value, so a
# file saved before a default changed keeps the old default for good. RESET_AT[n]: the settings whose saved value from
# before rev n is dropped for today's default, because it was the old default, not a choice.
SETTINGS_REV = 1
RESET_AT = {
    # Nov 30 (Fernando: launch with the latest voice and explorer): his console.json of Nov 24 still said
    # face.preset deadpan (the old Kokoro voice; cbt_vocoder was picked Nov 23) and Explore's 10 m / 10 min of Nov 25
    1: ("face.preset", "explore.radius", "explore.max_time"),
}


def migrate_settings(saved: dict | None, rev) -> dict:
    """console.json's saved settings at its revision -> the ones to load: those RESET_AT names for a later revision
    are left out (they take today's default)."""
    try:
        rev = int(rev or 0)
    except (TypeError, ValueError):
        rev = 0
    drop = {k for n, keys in RESET_AT.items() if n > rev for k in keys}
    return {k: v for k, v in (saved or {}).items() if k not in drop}


@dataclass
class Reply:
    ok: bool
    message: str = ""
    data: dict | list | None = None
    effects: tuple = ()


def shape(u: float, expo: float) -> float:
    """Stick curve: linear at expo 0, cubic at 1; keeps sign and the end points."""
    return (1.0 - expo) * u + expo * u ** 3


def _points(raw) -> list:
    pts = [[float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0] for p in raw]
    if not all(math.isfinite(v) for p in pts for v in p):
        raise ValueError("not a number")
    return pts


def _program_check(blocks) -> list:
    from omni_console.program import check, flatten
    out = check(blocks)
    flatten(out)                         # too long once the repeats are unrolled: ValueError now, not at Run
    return out


_LAUNCH = None


def launch_limits() -> tuple:
    """(launch angle, the flattest launch fired), deg: the generated robot_v11.json (launch elevation = the launch angle
    minus the tilt). Below 24 deg the ball hits the face between the cameras (design.md 12.2); the firmware refuses
    those shots too (FIRE_TILT_MAX)."""
    global _LAUNCH
    if _LAUNCH is None:
        from omni_catch.robot_config import RobotConfig
        mo = RobotConfig().raw["module"]
        _LAUNCH = (float(mo["launch_angle_deg"]), float(mo.get("fire_min_elevation_deg", 25.0)))
    return _LAUNCH


def _name(a: dict, what: str) -> str:
    n = str(a.get("name", "")).strip()
    if not NAME.match(n):
        raise ValueError(f"{what} needs a name (up to 40 characters)")
    return n
