"""The operator console's robot side, ROS-free: missions, settings, saved places and routes, the SLAM requests.
mission_node.py is the ROS node around it; the web page (web/) is a thin skin over its status and its one command
service.

  IDLE     the MCU disarms (ramped stop first)                              mode_manager IDLE
  MANUAL   the console's stick drives (Foxglove / the joystick still can)   TELEOP
  GOTO     Nav2 drives to a goal on the map                                 TELEOP
  EXPLORE  Nav2 drives to frontiers (explore.py) while SLAM maps            TELEOP
  PATROL   Nav2 drives a saved route: once, in a loop or back and forth     TELEOP
  CATCH    the catch behavior plays                                         CATCH
  THROWER  bench test of the module: flywheels, tilt, fire one ball         THROWER
  FOLLOW   follow the nearest person, or play tag (people.py, the lidar)    TELEOP
  PROGRAM  run a kid's block program (program.py)                           TELEOP
  CALIBRATE  a guided calibration drive (calibration.py)                    TELEOP
  TIDY     the arm robot picks up small things and drops them in its bin    PICK
           (omni_arm's tidy task drives the base and the arm; design.md 11)
  MOTORS   the motor test (wheels up): the stick drives the chosen wheels   WHEELS
           each at its own speed (motors_output: /wheels/cmd), ramped at motors.ramp; motors_run plays a
           timed profile on them instead (steps, a speed sweep, or the caller's segments: the wheel-load captures)
A command returns effects (set_mode, nav_goal, nav_cancel, nav_limits, param, slam_start, slam_save, initial_pose,
masks, arm: a request for omni_arm's arm_brain, face / face_hear: a line for omni_face to say, a typed voice command)
that the node carries out; tick() advances Explore and Patrol, drive_output() gives the twist of the driving
missions (MANUAL, FOLLOW, PROGRAM, CALIBRATE) at 20 Hz, capped by the map's slow bands (zones.py). The core never
blocks and never touches ROS. The MCU stays the safety authority: every speed here is a request it caps by its own
profile (adult 2 m/s, kid 0.8 m/s), and its interlocks decide whether a ball is fired.
Also kept here: the map's no-go zones and edges, the kids' programs, the calibration results, the throw log and
leaderboard (throws.py) and the health counters (health.py); the node saves them.

An AI client (ai_robot_architecture.md: omni_mcp, for Claude or Codex) uses the same verbs and a few of its own
(AI_VERBS), always with its session id in args["ai"]. It chooses tasks, never wheel or servo commands: move runs a
program (PROGRAM) at the speed it asks (slow / medium / fast or m/s, never above the speed mode: Dec 5), goto drives
with Nav2, find asks omni_arm for the floor's candidates by colour and shape, pick has the tidy fetch one of them, arm
moves the arm to a named pose. Each becomes a task (ai_tasks.py) that ends with its mission. Motion needs a lease the
client renews every second (ai_lease); when it lapses, the AI's task is cancelled and the robot stops. A person
always wins: any of HUMAN_VERBS from the page or the voice, or the RC's manual switch, cancels the AI's task, and the
AI may not start motion for HUMAN_HOLD seconds after. stop and cancel need no lease.
"""

from __future__ import annotations

import json
import math
import os
import re
import tempfile
from collections import deque
from omni_console.console_defs import (  # noqa: F401  (re-exported: tests and the node import them from here)
    AI_MOVE_MAX,
    AI_TIMEOUT,
    AI_TTL,
    AI_VERBS,
    ARM_JOG_MAX,
    ARM_POSES,
    ARM_STALE,
    SCENE_FRESH,
    DRIVE_MISSIONS,
    EXPRESSIONS,
    FAST_EXPLORE,
    CONTROLLER,
    FAST_FULL_CONTROLLER,
    FAST_FULL_PARAMS,
    FULL_MAP_PARAMS,
    FAST_EXPLORE_PARAMS,
    EXPLORE_BT,
    FAST_EXPLORE_FREE,
    NO_DROPS_PARAMS,
    FAST_FULL_SPEED,
    FAST_PARAMS,
    FAST_SPEED,
    FAST_TURN,
    FAULTS_STOP_AI,
    FEATURE,
    FEATURES,
    FIND_SHAPES,
    FIND_STALE,
    FLY_RPM_MAX,
    FW_LIMITS,
    SPEED_ARMS,
    SPEED_CAPS,
    SPEED_TURNS,
    SPEED_MODES,
    SPEED_START,
    HUMAN_HOLD,
    HUMAN_VERBS,
    BACKOUT_CLEAR,
    BACKOUT_MAX,
    BACKOUT_MOVED,
    BACKOUT_S,
    BACKOUT_STALL,
    BACKOUT_SPEED,
    BLOCK_AHEAD,
    BLOCK_R,
    CREEP_AFTER,
    CREEP_CLEAR,
    CREEP_LEN,
    CREEP_LOOK,
    CREEP_S,
    CREEP_SPEED,
    TRAIL_N,
    TRAIL_STEP,
    EXPLORE_HANDOFF,
    EXPLORE_NEAR,
    EXPLORE_NEAR_S,
    EXPLORE_PASS_WAIT,
    EXPLORE_PASSES,
    HOME_RETRIES,
    HOME_RETRY_S,
    JAM_MOVE,
    KID_SPEED,
    LAUNCHER_RPMS,
    MANUAL_TIMEOUT,
    MAP_NAME,
    MISSIONS,
    MISSION_FEATURE,
    MODE_OF,
    N_WHEELS,
    WHEEL_CAN,
    WHEEL_NAMES,
    WHEEL_SHORT,
    wheel_label,
    NAME,
    NAV_MISSIONS,
    NEW_MAP,
    Reply,
    MAP_WAIT,
    NO_PROGRESS_M,
    NO_PROGRESS_S,
    SAY_MAX,
    SETTING,
    SETTINGS,
    Setting,
    TILT_RANGE,
    TRICKS,
    FEELINGS,
    FLOOR_GRACE,
    FLOOR_STALE,
    FLOOR_WAIT,
    VERB_FEATURE,
    VERBS,
    VERSION,
    WHEEL_PROFILE_MAX_S,
    WHEEL_TEST_ACCEL,
    WHEEL_TEST_ACCEL_MAX,
    WHEEL_TEST_MAX,
    WORKSPACES,
    ZERO_TAIL,
    _LAUNCH,
    _name,
    _points,
    _program_check,
    launch_limits,
    shape,
)
from omni_console.console_ai import AiMixin
from omni_console.console_calib import CalibMixin
from omni_console.console_edit import EditMixin
from omni_console.console_fun import FUN_MISSIONS, FunMixin
from omni_console.console_objects import ObjectsMixin
from omni_console.doors import blocking_doors, shut_names
from omni_console.doors import strip as door_strip
from omni_console.progress import Progress

ARM_MISSIONS = ("TIDY", "FETCH", "TOWER", "OBJECT")   # Dec 14: they wake the arm and its D435 for their run
ARM_TASKS = ("tidy", "fetch", "tower")                 # ... their features: not refused while the arm is woken
TIDY_END_HOLD = 1.5      # s arm_node's tidy_on off before the console's Tidy ends
ARM_USE_HOLD = 60.0      # s an arm request (the AI's find / look / pick, a gesture) keeps the arm and its camera awake
ARM_IDLE_VERBS = ("scene", "view", "model", "stop", "hold", "express", "cal_cancel")   # requests that don't wake it
LOST_GIVE_UP = 30.0      # s (console clock): a paused Go To / Patrol waits this long for a relocalization, then asks


def want_normal(tables, key):
    """A Fast-mode parameter's normal value (the robot's own, robot.yaml / nav2.yaml): the first table that sets it."""
    for _, table in tables:
        ps = table.get(key[0], {})
        if key[1] in ps:
            return ps[key[1]][0]
    return None


class Console(AiMixin, CalibMixin, EditMixin, FunMixin, ObjectsMixin):
    def __init__(self, settings: dict | None = None, places: dict | None = None, routes: dict | None = None,
                 programs: dict | None = None, calib: dict | None = None, throws=None, health=None,
                 ai_tasks: dict | None = None, bringup: dict | None = None):
        from omni_console.ai_tasks import TaskBook
        from omni_console.health import Health
        from omni_console.throws import ThrowLog
        self.values = {s.key: s.default for s in SETTINGS}
        for k, v in (settings or {}).items():
            if k in SETTING:
                try:
                    self.values[k] = SETTING[k].coerce(v)
                except (TypeError, ValueError):
                    pass
        self.places, self.routes = {}, {}
        self.zones, self.edges, self.rooms = {}, {}, {}
        self.slow_zones = {}                 # Map edit's slow zones: {name: {points, speed}}
        self.blocks = []                   # (x, y): where Explore found it couldn't pass (nav_zones; cleared per run)
        self.plan_xy = None                # Nav2's global plan [(x, y), ...] (the node sets it), for blocks
        self.tf = None                     # the node's TfLite (lookup, frames): the tf verb's read-only answers
        self.set_map(None, places, routes)
        self.programs = {}
        for n, b in (programs or {}).items():
            try:
                self.programs[str(n)] = _program_check(b)
            except (TypeError, ValueError):
                pass
        self.calib_results = {k: list(v) for k, v in (calib or {}).items() if isinstance(v, list)}
        self.calib_run = None              # calibration.DriveCal while CALIBRATE runs
        self.calib_shots = []              # the launcher calibration's shots so far
        self.throws = throws or ThrowLog()
        self.health = health or Health()
        self.follower = None               # people.Follower while FOLLOW runs
        self.follow_cmd, self.t_follow = (0.0, 0.0, 0.0), -math.inf
        self.runner = None                 # program.ProgramRunner while PROGRAM runs
        self.odom_pose = None              # (x, y, yaw) in odom, from the node (programs, calibrations, follow)
        self.mcu = None                    # the MCU's summary (status.mcu_summary), from the node
        self.slow = None                   # (speed, edge) while the robot is in an edge's slow band
        self.loc_health = None             # omni_slam's /localization/health (design.md 10), and when it came
        self.t_loc_health = -1e9
        # Nov 28: the house's doors (the map's places file, "doors") and what omni_slam's loc_monitor believes of them
        # (/doors/state); the doors believed shut are no-go strips (nav_zones). lost: a Go To / Patrol paused while the
        # robot relocalizes ({t0, goal}); grid_source: the node's saved map as an explore.Grid (the doors check)
        self.map_doors = {}
        self.door_states, self.t_doors = {}, -math.inf
        self.shut_doors = set()
        self.doors_dirty = False
        self.lost = None
        self.grid_source = None
        self.fx_queue = []                 # effects that come up outside a command (a program's goto)
        self.last_cmd = None               # the twist drive_output last gave (after the slow bands)
        self.programs_changed = self.calib_changed = self.zones_changed = False
        self.mission = "IDLE"
        self.adopted = False               # the first /robot_mode sets the mission (a step may start in CATCH)
        self.robot_mode = None
        self.robot_kid = None
        # mode_manager's /speed_mode (mode, source radio | console, cap, console, radio, caps), None before it reports
        self.speed = None
        self.link = None                   # mcu_link's /mcu/link: connected, last_error, drops, mcu_restarts
        self.diags = []                    # mcu_link's /mcu/diag (protocol 11, 10 Hz): the last 3 s
        self.traction = None               # mcu_link's /traction/state (10 Hz): what traction control sees
        self.t_traction = -math.inf
        self.t_mcu_back = -math.inf        # when the MCU last came back after going quiet
        self.mcu_restarts_seen = self.usb_drops_seen = 0
        self.pending_mode = None           # a set_mode on its way
        self.task = "Waiting for the robot"
        self.progress = None
        self.prog = Progress()             # the band's mission strip (progress.py)
        self.arm_said = ""                 # the arm's latest words in a task (its tidy's events), for the strip
        self.goal = None                   # dict(x, y, yaw, name, seq): the Nav2 goal of GOTO / EXPLORE / PATROL
        self.goal_seq = 0
        self.controller = CONTROLLER       # Nav2's controller as last selected (bt_navigator's ControllerSelector)
        # (Fast on, Fast on a full map, a full map, Fast Explore, Fast Explore without drops) as last pushed to the
        # robot's nodes (they start normal), and the parameter values pushed
        self.fast_applied = (False, False, False, False, False)
        self.params_applied = {}
        self.d0 = None
        self.caps = {"nav": False, "catch": False, "collision": False, "arm": False, "sim": False, "face": False}
        self.arm, self.t_arm = None, -math.inf     # omni_arm's last /arm/state, and when it came
        self.arm_model = None                      # the arm's model for the Arm page's drawing (sent once)
        # Dec 14 (Fernando: the Pi's CPU; arm and SLAM never together): arm_sleeps (the node: hardware.launch.py on
        # the robot) = the arm driver and its D435 sleep until woken (/arm/awake). arm_woken: the Arm page's Wake arm
        # (driving refused, Nav2 + SLAM paused until Sleep arm). Tidy / Fetch / Tower / a pick, and any request to
        # omni_arm that needs the camera (the AI's find, look, pick), wake them for the run: full power, nothing paused
        self.arm_sleeps = False
        self.arm_woken = False
        self.arm_used_t = -math.inf               # the last arm request that wants the arm awake (arm_touch)
        self.tidy_seen_on, self.tidy_off_t = False, None   # this TIDY mission: arm_node said tidy_on; since when off
        self.arm_awake_sent = None                # what the node was last told (the latched wake: said at start)
        self.nav_pause_sent = False               # Nav2 starts running: no resume sent while it comes up
        self.arm_ev = 0                            # the last arm event passed on
        # await_pose: a map was loaded and the operator hasn't said where the robot is (loc_monitor doesn't search);
        # has_start: the loaded map knows where it was started; placed_t: when the position was given (console clock)
        # host: where SLAM runs (robot | pc, Dec 5); pc: the PC's host_agent's SLAM job (state, detail, up_s) or None;
        # arbiter: omni_slam slam_arbiter's state (source, pc_age_s, pc_minus_robot ...) while SLAM runs on the PC
        self.slam = dict(mode=None, map=None, managed=False, maps=[], busy=False, start=None, await_pose=False,
                         has_start=False, placed_t=None, host="robot", pc=None, arbiter=None)
        # Dec 15: where Nav2 and the height map run (nav_host.py's state: host, in_use, local, pc, detail, movable);
        # movable False where the console doesn't run Nav2 itself (the sim's robot step launches it)
        self.navhost = dict(host="robot", in_use="robot", movable=False, local=None, pc=None, detail="")
        self.hosts = {}                    # host_agent's reports by host name (hosts.py), fresh ones only (the node)
        self.map_start_source = None       # name -> [x, y, yaw]: where a saved map's robot started (the node: slam.map_start)
        self.map_start_known = None        # name -> bool: the map has its start saved (<name>.start.json)
        self.nav_info = None               # the node's Nav2 bring-up: state, step, done / total, since (check_nav)
        self.pose = None                   # (frame, x, y, yaw), from the node
        self.pose_t = None                 # its TF stamp, s on the robot's clock (None: use now)
        self.explore = None                # dict: phase, start, t0, blacklist, info, t_plan, t_goal
        self.patrol = None                 # dict: route, points, i, step, lap, laps, dwell_until, fails
        # the jam check of GOTO / EXPLORE / PATROL: where it last made headway (x, y), the goal-driving time since
        # (still), and the last tick; the start of the task (home when the map has no place 'home'); the stuck fault
        self.jam = None                    # dict(x, y, still, t)
        self.creep = None                  # dict(path, i, t0, start): following Nav2's plan through a tight spot
        self.floor_grid = None             # explore.Grid: the height map's obstacles off the lidar's walls (the node)
        self.nav_home = None               # (x, y, yaw) in map
        self.homing = False                # the GOTO home after a jam: stuck again there = the fault
        self.stuck = None                  # dict(x, y, why): latched until a person starts another mode
        self.floor, self.t_floor = None, -math.inf     # omni_arm's /floor_obstacles/state (the height map), when
        self.thrower = dict(rpm=0.0, tilt=0.0, seq=0)
        # the motor test: the wheels the stick drives (0-based, the firmware's order); a profile motors_run plays
        self.motors = dict(wheels=[0], profile=None)
        self.manual_in = None              # (vx, vy, wz, boost) normalized to -1..1
        self.t_manual = -math.inf
        self.now = 0.0
        self.events = deque(maxlen=200)
        self.settings_changed = self.places_changed = False
        self.ai = None                     # the AI client's lease: dict(session, until, ttl)
        self.ai_book = TaskBook(ai_tasks)  # its tasks (the node saves them: ai_tasks.json)
        self.human_t = -math.inf           # when a person last took the robot back (the AI waits HUMAN_HOLD)
        self.rc_manual = False             # the RC holds the drive: SD or SA down (the node, from /mcu/info)
        self.rc_held = ""                  # which: "drive" (SD) or "direct" (SA)
        self.zero_until = -math.inf        # zero twist until then, after a driving mission stops (a clean stop)
        self.found, self.t_found = None, -math.inf     # omni_arm's last find, and when it came
        self.arm_scene, self.t_arm_scene = None, -math.inf   # omni_arm's last /arm/scene (the Arm page's 3D points)
        self.page_finds = 0
        self.loc_epoch = self.found_epoch = 0          # SLAM changes since start; the find's (older: stale)
        # the Test workspace (checks.py): the node's latest preflight rows, the bring-up results, what a result records
        self.preflight = None              # list of checks.preflight rows, or None (no status assessed yet)
        self.bringup = {k: list(v) for k, v in (bringup or {}).items() if isinstance(v, list)}
        self.bringup_changed = False
        self.bringup_new = []              # records to log (the node writes them to the session log)
        self.robot_config = {}             # from the node: source, firmware build, host (stored with each result)
        # the activity history: every task that ran, whoever started it (a person on the page, the voice, the AI)
        self._fun_init()                   # Fetch, Messenger, Block tower, Dance party, Goalie (console_fun.py)
        self._objects_init()               # what the cameras name (console_objects.py, design.md 4.16)
        self.activity = deque(maxlen=50)
        self.activity_n = 0                # bumped on every change: the page asks for the list again
        self.act = None                    # the running activity record
        self.who = "console"               # who sent the command being handled: console | voice | ai | ...
        self.last_level = "info"           # the last event's level: how a task that ended by itself went
        # its feelings (omni_face /face/affect) and the wheel gesture playing (gestures.Playing), its last start
        self.affect, self.t_affect = None, -math.inf
        self.gesture, self.t_gesture = None, -math.inf

    def set_map(self, name, places: dict | None, routes: dict | None, zones: dict | None = None,
                edges: dict | None = None, rooms: dict | None = None, doors: dict | None = None,
                slow: dict | None = None):
        """The map changed (another map loaded, or a new one named): its own places, routes, no-go zones, edges and
        rooms (named outlines, map frame: what "the kitchen" means; the AI reads them, nothing drives by them)."""
        from omni_console.zones import check_edge, check_slow, check_zone
        self.map_name = name
        self.nav_home = None
        self.places, self.routes, self.zones, self.edges, self.rooms = {}, {}, {}, {}, {}
        self.slow_zones = {}
        for n, z in (slow or {}).items():
            try:
                self.slow_zones[str(n)] = check_slow(z["points"], z.get("speed", 0.5))
            except (TypeError, ValueError, IndexError, KeyError):
                pass
        self.map_doors = {str(k): v for k, v in (doors or {}).items() if isinstance(v, dict) and "hinge" in v
                          and "shut" in v}
        self.door_states, self.shut_doors, self.lost = {}, set(), None
        for n, z in (rooms or {}).items():
            try:
                self.rooms[str(n)] = check_zone(z)
            except (TypeError, ValueError, IndexError):
                pass
        for n, p in (places or {}).items():
            try:
                self.places[str(n)] = [float(p[0]), float(p[1]), float(p[2])]
            except (TypeError, ValueError, IndexError):
                pass
        for n, r in (routes or {}).items():
            try:
                self.routes[str(n)] = _points(r)
            except (TypeError, ValueError, IndexError):
                pass
        for n, z in (zones or {}).items():
            try:
                self.zones[str(n)] = check_zone(z)
            except (TypeError, ValueError, IndexError):
                pass
        for n, e in (edges or {}).items():
            try:
                self.edges[str(n)] = check_edge(e["points"], e.get("height_mm", 10), e.get("speed", 1.0),
                                                e.get("kind", "rug"))
            except (TypeError, ValueError, IndexError, KeyError):
                pass
        self.zones_changed = True

    def extras(self) -> dict:
        """What <map>.places.json keeps."""
        return dict(places=self.places, routes=self.routes, zones=self.zones, edges=self.edges, rooms=self.rooms,
                    doors=self.map_doors, slow=self.slow_zones)

    # -- events ---------------------------------------------------------------------------------------------------
    def event(self, level: str, text: str):
        self.events.append((level, text))
        self.last_level = level

    def pop_events(self) -> list:
        out = list(self.events)
        self.events.clear()
        return out

    # -- commands ---------------------------------------------------------------------------------------------
    def command(self, verb: str, args: dict | None = None) -> Reply:
        """A verb from the page, the voice (omni_face) or an AI client (args["ai"]: its session). A person's verb that
        moves the robot takes it back from the AI first (its task cancelled, its mission stopped)."""
        a = args or {}
        self.who = "ai" if a.get("ai") else re.sub(r"[^a-z_]", "", str(a.get("by") or "console").lower())[:16] or "console"
        bad = self.gate(verb, a)
        if bad is not None:
            self.who = "console"
            return bad
        pre = ()
        if not a.get("ai") and verb in HUMAN_VERBS:
            pre = self._ai_takeover(f"a person took over ({verb} from the {self.who})")
        r = self._command(verb, a)
        if r.ok and self.arm_woken and verb in ARM_TASKS:   # Dec 14: a task at full power: Nav2 and SLAM back
            self.arm_woken = False
            r = Reply(r.ok, r.message, r.data, tuple(r.effects) + tuple(self._arm_wake_tick()))
        self.activity_sync()
        self.who = "console"
        return Reply(r.ok, r.message, r.data, pre + r.effects) if pre else r

    # -- the preflight's gate (checks.py) --------------------------------------------------------------------------
    def unavailable(self) -> dict:
        """{feature id: why} for what can't start now (checks.unavailable: the caps and the preflight): the status's
        "avail", what the page greys."""
        from omni_console.checks import unavailable
        out = unavailable(self.preflight, dict(self.caps, arm=self._arm_up()), FEATURES)
        if self.arm_sleeps:                                # Dec 14: the arm woken (no driving) or asleep
            for f in FEATURES:
                why = self.arm_sleep_why(f["id"])
                if why:
                    out[f["id"]] = why if f["id"] not in out else f"{why}; {out[f['id']]}"
        return out

    def gate(self, verb: str, a: dict) -> Reply | None:
        """A start refused by a failing preflight check (the check's own words) or a cap it needs being down. Stop,
        cancel and the arm's hold and torque-off are never refused; driving by hand (MANUAL) only by what stops it
        (missing drive motors, no MCU, the e-stop)."""
        from omni_console.checks import blocking
        if verb == "mission":
            fid = MISSION_FEATURE.get(str(a.get("name", "")).upper())
        elif verb == "arm":
            fid = ("arm" if str(a.get("do", "")) in ("pose", "gripper", "jog", "cal_load", "goto", "nudge", "dance",
                                                      "pick", "bin", "put_down", "find") else None)
        elif verb == "object_act":                         # the Objects page's actions: the tasks they are
            fid = {"goto": "goto", "look": "goto", "follow": "follow", "pick": "tidy"}.get(str(a.get("action", "")))
        else:
            fid = VERB_FEATURE.get(verb)
        if fid is None or fid not in FEATURE:
            return None
        asleep = self.arm_sleep_why(fid, ai=bool(a.get("ai")))   # Dec 14: the arm woken (no driving) or asleep
        if asleep:
            return Reply(False, f"Not available: {FEATURE[fid]['label']}: {asleep}",
                         dict(error="unavailable", preflight=[], needs=[], arm_wake=True))
        if not self.preflight:
            return None
        f = FEATURE[fid]
        rows = blocking(self.preflight, f)
        caps = dict(self.caps, arm=self._arm_up())
        miss = [n for n in f["needs"] if not caps.get(n)]
        if not rows and not miss:
            return None
        why = self.unavailable().get(fid, "")
        return Reply(False, f"{'Preflight refuses' if rows else 'Not available:'} {f['label']}: {why}",
                     dict(error="fault" if rows else "unavailable", preflight=[r["id"] for r in rows], needs=miss))

    # -- the activity history: what ran, who started it, how it ended --------------------------------------------
    def _act_open(self):
        if self.mission in ("IDLE", "MANUAL"):
            return
        t = self.ai_book.running()
        self.act = dict(n=self.activity_n + 1, mission=self.mission, label=self.task, who=self.who if t is None else "ai",
                        task_id=None if t is None else t.id, t0=round(self.wall_time(), 1), t1=None, state="running",
                        result="")
        self.activity.append(self.act)
        self.activity_n += 1

    def _act_close(self, state: str, result: str):
        if self.act is None:
            return
        self.prog.end(self.now, state, result)
        self.act.update(t1=round(self.wall_time(), 1), state=state, result=result)
        self.act = None
        self.activity_n += 1

    def activity_sync(self):
        """A task that ended by itself (Nav2 arrived, the tidy finished, the robot was switched elsewhere): closed with
        how its last message went; a task that started outside a command (the robot came up in CATCH): opened."""
        if self.act is not None and self.act["mission"] != self.mission:
            self._act_close("done" if self.last_level == "info" else "failed", self.task)
        if self.act is None and self.mission not in ("IDLE", "MANUAL"):
            self._act_open()

    # -- who has the robot, and how fast it may go ---------------------------------------------------------------
    CONTROL_LADDER = (("estop", "E-stop"), ("rc", "RC switch"), ("stick", "Stick / gamepad"),
                      ("task", "Task (Nav2, Tidy, Follow ...)"), ("ai", "AI"))

    def control(self, now: float) -> dict:
        """Who drives the robot now, highest first: the hardware/firmware e-stop, the RC's MANUAL switch, a person's
        stick, a task (a mission), the AI (its own task, the lowest: any person's command takes it back)."""
        m = self.mcu or {}
        t = self.ai_book.running()
        if m.get("mode") == "ESTOP":
            who, text = "estop", "E-stop: motors off"
        elif self.rc_manual:
            who, text = "rc", ("RC direct (SA middle/down): no lidar guard" if self.rc_held == "direct"
                               else "RC has the drive (SD down)")
        elif self.manual_active(now) or self.motors_active(now):
            who, text = "stick", "Stick / gamepad on the console" + (" (motor test)" if self.mission == "MOTORS" else "")
        elif t is not None:
            who, text = "ai", f"AI: {t.kind.replace('_', ' ')}"
        elif self.mission in NAV_MISSIONS:
            who, text = "task", f"Nav2 ({self.mission.title().replace('Goto', 'Go To')})"
        elif self.mission not in ("IDLE", "MANUAL"):
            who, text = "task", self.mission.title()
        elif self.mission == "MANUAL":
            who, text = "ready", "Console: ready to drive"
        else:
            who, text = "idle", "Nobody: motors off"
        lease = self.ai is not None and now <= self.ai["until"]
        hold = max(0.0, HUMAN_HOLD - (now - self.human_t)) if lease else 0.0     # only news while an AI is connected
        return dict(who=who, text=text, ladder=[dict(id=k, label=lbl) for k, lbl in self.CONTROL_LADDER],
                    ai_hold_s=round(hold, 1) if hold > 0 else None, ai_lease=lease)

    def speed_cap(self) -> dict | None:
        """The top speed the robot may drive at now, and why (the lowest of the firmware's profile, the task's own
        top speed, the arm being out, a slow band on the map)."""
        if self.mission == "IDLE":
            return None
        v = self.values
        mode = self.speed_mode()
        caps = [(self.speed_top(), f"{mode} speed" + (" (radio switch C)" if self.speed_by_radio() else ""))]
        own = {"PROGRAM": ("program.speed", "Program's speed"), "DANCE": ("dance.speed", "the dance's moves"),
               "GOALIE": ("goalie.speed", "Goalie's dive speed")}
        t = self.ai_book.running()
        lim = (t.result.get("limits") or {}) if t is not None else {}
        if lim.get("speed_m_s"):
            caps.append((lim["speed_m_s"], f"the AI asked {lim.get('asked') or 'its speed'}"))
        elif self.mission == "FOLLOW":
            tag = self.follower is not None and self.follower.mode == "tag"
            caps.append((v["tag.speed" if tag else "follow.speed"], "Tag speed" if tag else "Follow's speed"))
        elif self.mission in ("GOTO", "EXPLORE", "PATROL"):
            caps.append((self._nav_limits(0.0)[1] / max(self.tempo(), 1e-6), "navigation's speed here"))
        elif self.mission in own:
            k, why = own[self.mission]
            caps.append((v[k], why))
        if self._arm_up() and self.arm.get("out"):
            caps.append((1.0, "arm out"))
        if self.slow is not None:
            caps.append((float(self.slow[0]), f"slow band: {self.slow[1]}"))
        speed, why = min(caps, key=lambda c: c[0])
        return dict(speed=round(float(speed), 2), reason=why)

    # -- the speed mode (Dec 1): mode_manager holds it; the RC's switch C rules while the radio is linked ---------
    def speed_mode(self) -> str:
        return (self.speed or {}).get("mode") or SPEED_START

    def speed_top(self, mode: str | None = None) -> float:
        """The top speed of a speed mode (the one in force by default), as mode_manager reports it."""
        mode = mode or self.speed_mode()
        caps = (self.speed or {}).get("caps") or {}
        return float(caps.get(mode) or SPEED_CAPS[mode])

    def turn_top(self, mode: str | None = None) -> float:
        """The turn rate (rad/s) of a speed mode (the one in force by default), as mode_manager reports it."""
        mode = mode or self.speed_mode()
        turns = (self.speed or {}).get("turns") or {}
        return float(turns.get(mode) or SPEED_TURNS[mode])

    def speed_by_radio(self) -> bool:
        return (self.speed or {}).get("source") == "radio"

    def speed_status(self) -> dict:
        """The speed mode for the page: which, its top speed, who set it, each mode's top (known: mode_manager said)."""
        s = self.speed or {}
        arms = s.get("arms") or {}
        return dict(mode=self.speed_mode(), top=self.speed_top(), source=s.get("source"), radio=bool(s.get("radio")),
                    console=s.get("console"), known=self.speed is not None,
                    caps={m: self.speed_top(m) for m in SPEED_MODES},
                    turns_deg={m: round(math.degrees(self.turn_top(m))) for m in SPEED_MODES},
                    arm=float(s.get("arm") or SPEED_ARMS[self.speed_mode()]),
                    arms={m: float(arms.get(m) or SPEED_ARMS[m]) for m in SPEED_MODES})

    def _speed_set(self, mode: str) -> Reply:
        if mode not in SPEED_MODES:
            return Reply(False, f"Speed mode '{mode}': crawl, slow, medium or fast")
        fx = (("speed_mode", mode),)
        if self.speed_by_radio() and mode != "crawl":            # crawl holds whatever the radio says (mode_manager)
            return Reply(False, f"The radio's switch C sets the speed while it's linked ({self.speed_mode()} now); "
                                f"'{mode}' is kept for when the radio is off", None, fx)
        self.event("info", f"Speed: {mode} ({self.speed_top(mode):g} m/s)")
        return Reply(True, f"Speed: {mode}", None, fx)

    def on_speed_mode(self, text: str) -> tuple:
        """mode_manager's /speed_mode (JSON). Returns effects: the catch game's kid limits follow slow, and a Nav2
        goal under way takes the new cap."""
        try:
            s = json.loads(text)
        except ValueError:
            return ()
        if not isinstance(s, dict) or s.get("mode") not in SPEED_MODES:
            return ()
        was = self.speed_mode() if self.speed is not None else None
        self.speed = s
        if s["mode"] == was:
            return ()
        if was is not None:
            self.event("info", f"Speed mode {s['mode']} ({self.speed_top():g} m/s), set by "
                               + ("the radio's switch C" if s.get("source") == "radio" else "the console"))
        fx = [("param", "catch_behavior", "kid", s["mode"] in ("slow", "crawl"))] if self.caps.get("catch") else []
        if self.mission in ("GOTO", "EXPLORE", "PATROL") and self.goal is not None:
            fx.append(self._nav_limits(self.values["goto.turn"]))
        return tuple(fx)

    def _command(self, verb: str, a: dict) -> Reply:
        ai = str(a.get("ai") or "")
        if ai and verb != "ai_lease" and self.ai is not None and self.ai["session"] == ai:
            self.ai["used"] = self.now                  # the lease's holder at work (renewals alone don't count)
        try:
            if verb == "ping":
                return Reply(True, "pong", {"version": VERSION})
            if verb == "schema":
                return Reply(True, "", self.schema())
            if verb == "stop":
                if ai:
                    self._ai_end_running("CANCELLED", "stopped by the AI client (robot_stop)")
                return self._enter("IDLE", "Stopped by the AI client" if ai else "Stopped from the console", "warn")
            if verb == "mission":
                return self._mission(str(a.get("name", "")).upper())
            if verb == "goto":
                if ai:
                    return self._ai_goto(a)
                return self._goto(float(a["x"]), float(a["y"]), float(a.get("yaw", 0.0)), str(a.get("name", "")))
            if verb == "ai_lease":
                return self._ai_lease(a)
            if verb == "move":
                return self._ai_move(a)
            if verb == "find":
                return self._ai_find(a)
            if verb == "pick":
                return self._ai_pick(a)
            if verb == "task":
                return self._ai_task(a)
            if verb == "look":
                return self._look(a)
            if verb == "cancel":
                if ai or "task_id" in a:
                    return self._ai_cancel(a)
                if self.mission not in NAV_MISSIONS:
                    return Reply(True, "Nothing to cancel")
                return self._enter("MANUAL", f"{self.mission.title()} cancelled", "info")
            if verb == "set":
                return self._set(str(a["key"]), a["value"])
            if verb == "speed":
                return self._speed_set(str(a["mode"]).strip().lower())
            if verb == "place_save":
                name = str(a["name"]).strip()
                if not name:
                    return Reply(False, "A place needs a name")
                self.places[name] = [float(a["x"]), float(a["y"]), float(a.get("yaw", 0.0))]
                self.places_changed = True
                return Reply(True, f"Saved '{name}'", self.schema())
            if verb == "place_delete":
                name = str(a["name"])
                if self.places.pop(name, None) is None:
                    return Reply(False, f"No place called '{name}'")
                self.places_changed = True
                return Reply(True, f"Deleted '{name}'", self.schema())
            if verb == "route_save":
                name = str(a["name"]).strip()
                pts = _points(a["points"])
                if not name or len(pts) < 2:
                    return Reply(False, "A route needs a name and at least two points")
                self.routes[name] = pts
                self.places_changed = True
                return Reply(True, f"Saved route '{name}' ({len(pts)} points)", self.schema())
            if verb == "route_delete":
                name = str(a["name"])
                if self.routes.pop(name, None) is None:
                    return Reply(False, f"No route called '{name}'")
                self.places_changed = True
                return Reply(True, f"Deleted route '{name}'", self.schema())
            if verb == "explore":
                return self._explore(bool(a.get("new_map", False)))
            if verb == "patrol":
                return self._patrol(str(a["route"]))
            if verb == "thrower":
                return self._thrower(a)
            if verb == "motors":
                return self._motors(a)
            if verb == "motors_run":
                return self._motors_run(a)
            if verb == "fire":
                if self.mission != "THROWER":
                    return Reply(False, "Fire works in the Thrower tab's bench mode: press 'Take control' there")
                launch_angle, lowest = launch_limits()
                if launch_angle - self.thrower["tilt"] < lowest - 1e-6:
                    return Reply(False, f"Tilt {self.thrower['tilt']:+.0f}° launches at "
                                        f"{launch_angle - self.thrower['tilt']:.0f}°: the face is in the way below "
                                        f"{lowest:g}°. Tilt {launch_angle - lowest:+g}° or less to fire")
                self.thrower["seq"] = (self.thrower["seq"] + 1) & 0xFFFF
                self.event("info", "Fire requested (the firmware fires if the flywheels are at speed)")
                return Reply(True, "Fire requested")
            if verb in ("slam_new", "slam_save", "slam_load", "initial_pose", "relocalize", "slam_host"):
                return self._slam(verb, a)
            if verb == "nav_host":
                return self._nav_host(str(a.get("host", "")))
            if verb == "follow":
                return self._follow(str(a.get("mode", "follow")))
            if verb.startswith("program_"):
                return self._program(verb, a)
            if verb in ("zone_save", "zone_delete", "edge_save", "edge_delete", "slow_save", "slow_delete"):
                return self._zones(verb, a)
            if verb in ("room_save", "room_delete"):
                return self._rooms(verb, a)
            if verb in ("tf", "frames"):
                return self._tf(verb, a)
            if verb.startswith("calib"):
                return self._calib(verb, a)
            if verb == "player_set":
                name = self.throws.set_player(a["name"])
                return Reply(True, f"Now throwing: {name}", self.throws.summary())
            if verb == "stats":
                return Reply(True, "", self.throws.summary())
            if verb == "health":
                return Reply(True, "", self.health.report(int(a.get("step", 1)), float(a.get("since", -math.inf))))
            if verb == "maint_done":
                self.health.done(str(a["item"]))
                return Reply(True, f"Marked '{a['item']}' done", self.health.report(1, math.inf))
            if verb == "say":
                return self._say(a)
            if verb == "express":
                return self._express(a)
            if verb == "hear":
                text = str(a.get("text", "")).strip()[:SAY_MAX]
                if not text:
                    return Reply(False, "Type what the robot should take as heard")
                return Reply(True, f"Heard (typed): {text}", None, (("face_hear", text),))
            if verb == "preflight":
                return Reply(True, "", dict(rows=self.preflight or [], assessed=self.preflight is not None))
            if verb == "tests":
                from omni_console.checks import BRINGUP
                return Reply(True, "", dict(checks=list(BRINGUP), results=self.bringup))
            if verb == "test_record":
                from omni_console.checks import BRINGUP, BRINGUP_IDS, record
                cfg = dict(self.robot_config, console=VERSION, map=self.map_name, kid=bool(self.robot_kid),
                           speed=self.speed_mode())
                rec = record(self.bringup, a, self.wall_time(), cfg)
                self.bringup_changed = True
                self.bringup_new.append(rec)
                title = BRINGUP[BRINGUP_IDS.index(rec["id"])]["title"]
                self.event("info" if rec["result"] != "fail" else "warn", f"Bring-up '{title}': {rec['result']}")
                return Reply(True, f"Recorded: {title} {rec['result']}", dict(results=self.bringup))
            if verb == "activity":
                return Reply(True, "", dict(n=self.activity_n, items=list(reversed(self.activity))))
            if verb == "tidy":
                return self._tidy()
            if verb == "fetch":
                return self._fetch(a)
            if verb == "message":
                return self._message(a)
            if verb == "tower":
                return self._tower(a)
            if verb == "dance":
                return self._dance(a)
            if verb == "goalie":
                return self._goalie(a)
            if verb == "ai_mission":
                return self._ai_mission(a)
            if verb == "clip":
                from omni_console.console_defs import CLIP_NAME
                name = str(a.get("name", ""))
                if not CLIP_NAME.match(name):
                    return Reply(False, "clip: a name the page server gave (/api/clip)")
                caption = re.sub(r"[\x00-\x1f]+", " ", str(a.get("caption") or "(caller)"))[:80]
                self.event("info", f"Playing a clip: {caption}")
                return Reply(True, "Playing it on the robot", None, (("face_clip", name, caption),))
            if verb == "arm":
                return self._ai_arm(a) if ai else self._arm(a)
            if verb == "objects_set":               # design.md 4.16: a camera's objects node, a live setting
                return self._objects_set(a)
            if verb == "object_act":                # a thing a camera named: go beside it, face it, follow, pick
                return self._object_act(a)
            if verb == "vio_reset":                 # design.md 4.15: omni_vio restarts OpenVINS (it reinitializes)
                self.event("info", "VIO: restarting OpenVINS")
                return Reply(True, "Restarting VIO: hold the robot still while it starts", None, (("vio_reset",),))
        except (KeyError, TypeError, ValueError, IndexError) as e:
            return Reply(False, f"{verb}: {e}" if isinstance(e, ValueError) else f"{verb}: bad arguments ({e})",
                         {"error": "bad_request"})
        return Reply(False, f"Unknown command '{verb}' (one of {', '.join(VERBS)})", {"error": "bad_request"})

    # -- the face and the voice (omni_face) --------------------------------------------------------------------
    def _say(self, a: dict) -> Reply:
        """The Say box: a line for the robot to say, with an expression; or a trick (an antic) on its own."""
        text = re.sub(r"[\x00-\x1f]+", " ", str(a.get("text", ""))).strip()
        if len(text) > SAY_MAX:
            return Reply(False, f"Up to {SAY_MAX} characters at once")
        expr = str(a.get("expression", "auto"))
        if expr not in EXPRESSIONS:
            return Reply(False, f"expression: one of {', '.join(EXPRESSIONS)}")
        trick = a.get("act")
        if trick is not None and trick not in TRICKS:
            return Reply(False, f"trick: one of {', '.join(TRICKS)}")
        feel = a.get("feel")                       # a feeling to feel now (omni_face: face, sounds, the body if free)
        if feel is not None and feel not in FEELINGS:
            return Reply(False, f"feel: one of {', '.join(FEELINGS)}")
        if not text and trick is None and feel is None:
            return Reply(False, "Type something for the robot to say")
        mood, act = EXPRESSIONS[expr]
        req = dict(text=text, mood=None if feel and expr == "auto" else mood, act=trick or act)
        if feel:
            req.update(feel=feel, intensity=max(0.0, min(1.0, float(a.get("intensity", 0.6)))))
        if text:
            self.event("info", f"Robot says: {text}")
        return Reply(True, f"Saying: {text}" if text else f"Trick: {trick}" if trick else f"Feeling {feel}", None,
                     (("face", req),))

    # -- its feelings in the body (omni_face expression.py; gestures.py, omni_arm gestures.py) --------------------
    def on_affect(self, d: dict, now: float):
        """omni_face's /face/affect: what it feels (its emotion, and the pace its mood allows: affect.tempo)."""
        if isinstance(d, dict):
            self.affect, self.t_affect = d, now

    def tempo(self) -> float:
        """The pace its own driving takes from its mood (0.85-1.0), 1.0 unless emotion and emotion.nav are on (the
        switch that keeps navigation exactly as set)."""
        v = self.values
        if not (v["emotion.on"] and v["emotion.nav"]) or self.affect is None or self.now - self.t_affect > 5.0:
            return 1.0
        try:
            return max(0.85, min(1.0, float(self.affect.get("tempo", 1.0))))
        except (TypeError, ValueError):
            return 1.0

    def base_free(self, now: float) -> str:
        """"" if a wheel gesture may play now, else why not: only resting in MANUAL with nobody at the stick for 2 s,
        no fault, no AI task, not the RC's manual switch."""
        if self.mission != "MANUAL":
            return "the base is busy" if self.mission != "IDLE" else "the motors are off"
        if self.manual_in is not None or now - self.t_manual < 2.0:
            return "someone is driving"
        if (self.mcu or {}).get("faults"):
            return "a fault"
        if self.rc_manual:
            return "the RC has it"
        if self.ai_book.running() is not None:
            return "an AI task runs"
        return ""

    def _express(self, a: dict) -> Reply:
        """omni_face asks the body to show a feeling: {emotion, intensity, base: gesture or None, arm: gesture or
        None}. Each part plays only if its level allows (emotion.base / emotion.arm > 0) and that part of the robot is
        free; never during a task. The size is the level / 10 times the moment's intensity."""
        from omni_console.gestures import GAP, GESTURES, Playing, size_for
        v = self.values
        if not v["emotion.on"]:
            return Reply(False, "Emotion is off")
        k = max(0.0, min(1.0, float(a.get("intensity", 0.5))))
        done, why = [], []
        fx = ()
        base, arm = a.get("base"), a.get("arm")
        if base:
            no = ("not a gesture" if base not in GESTURES else "wheel gestures are off" if v["emotion.base"] < 1
                  else "one just played" if self.now - self.t_gesture < GAP else self.base_free(self.now))
            if no:
                why.append(f"wheels: {no}")
            else:
                self.gesture = Playing(base, size_for(v["emotion.base"], k), self.now)
                self.t_gesture = self.now
                done.append(f"wheels {base}")
        if arm:
            busy = self.mission in ("TIDY", "FETCH", "TOWER", "OBJECT", "CALIBRATE")
            s = self.arm or {}
            no = ("arm gestures are off" if v["emotion.arm"] < 1 else "the arm isn't connected" if not self._arm_up()
                  else "the arm is busy" if busy or s.get("tidy_on") or s.get("cal") or s.get("source") not in
                  ("hold", None) else "")
            if no:
                why.append(f"arm: {no}")
            else:
                size = max(0.0, min(1.0, v["emotion.arm"] / 10.0)) * (0.6 + 0.4 * k)
                fx = (("arm", dict(verb="express", gesture=str(arm), size=round(size, 3))),)
                done.append(f"arm {arm}")
        msg = (", ".join(done) or "nothing") + (f" ({'; '.join(why)})" if why else "")
        return Reply(bool(done), f"Feeling {a.get('emotion', '')}: {msg}", None, fx)

    # -- the arm (design.md 11) -----------------------------------------------------------------------------------
    def _arm_up(self) -> bool:
        return self.arm is not None and self.now - self.t_arm < ARM_STALE and bool(self.arm.get("connected"))

    # -- asleep / awake (Dec 14): the arm driver at 2 Hz and the D435 closed until an arm activity ------------------
    def arm_awake_want(self) -> bool:
        """The arm and its camera awake: always without arm_sleeps; else woken on the Arm page, an arm task running, or
        an arm request in the last ARM_USE_HOLD s."""
        return (not self.arm_sleeps or self.arm_woken or self.mission in ARM_MISSIONS
                or self.now - self.arm_used_t < ARM_USE_HOLD
                or bool((self.arm or {}).get("tidy_on")))   # a task arm_node runs, whatever the mission says

    def nav_pause_want(self) -> bool:
        """Nav2 and SLAM paused: the arm woken by hand (the Arm page's own picks keep them paused; Tidy, Fetch and
        Tower started as tasks end the wake: full power)."""
        return self.arm_sleeps and self.arm_woken

    def arm_touch(self, req: dict):
        """The node, for every request it sends omni_arm: one that wants the camera or a motion keeps it awake."""
        if str((req or {}).get("verb", "")) not in ARM_IDLE_VERBS:
            self.arm_used_t = self.now

    def arm_sleep_why(self, fid: str | None, ai: bool = False) -> str:
        """Why a feature can't start while the arm sleeps or is woken ("" if it can). The AI's arm requests wake it
        themselves (arm_touch), as a task does. Dec 14 (Fernando): no driving with the arm out of stow (mode_manager's
        arm_out_blocks stops it there too); Tidy, Fetch and Tower drive with it out by design."""
        if fid is None or fid not in FEATURE:
            return ""
        if FEATURE[fid]["base"] and fid not in ARM_TASKS and self._arm_out() and not ai:   # the AI's: error arm_out
            return "The arm isn't stowed: stow it on the Arm page before driving"
        if not self.arm_sleeps:
            return ""
        if self.arm_woken and FEATURE[fid]["base"] and fid not in ARM_TASKS:
            return "The arm is awake: press Sleep arm on the Arm page to drive"
        if fid == "arm" and not ai and not self.arm_awake_want():
            return "The arm is asleep: press Wake arm on the Arm page"
        return ""

    def _arm_wake_tick(self) -> list:
        fx = []
        if not self.arm_sleeps:                        # the sim, the bench: always awake, nothing to tell
            return fx
        awake, pause = self.arm_awake_want(), self.nav_pause_want()
        if awake != self.arm_awake_sent:
            self.arm_awake_sent = awake
            fx.append(("arm_awake", awake))
        if pause != self.nav_pause_sent:
            self.nav_pause_sent = pause
            fx.append(("nav_pause", pause))
        return fx

    def _arm_wake(self, wake: bool) -> Reply:
        """The Arm page's Wake arm / Sleep arm."""
        if not self.arm_sleeps:
            return Reply(True, "The arm is always awake here")
        if wake == self.arm_woken:
            return Reply(True, "The arm is already " + ("awake" if wake else "asleep"))
        fx = ()
        if wake:
            if self.mission not in ("IDLE", "MANUAL"):
                return Reply(False, f"Stop {self.task or self.mission.title()} first: the arm wakes with the base parked",
                             dict(error="busy"))
            if self.mission == "MANUAL":
                fx = self._enter("IDLE", "Parked: the arm is awake", "info").effects
        self.arm_woken = wake
        self.event("info", "Arm awake: driving, Nav2 and SLAM paused" if wake
                   else "Arm asleep: driving, Nav2 and SLAM back")
        return Reply(True, "Arm awake (Nav2 and SLAM paused; the camera opens in a few seconds)" if wake
                     else "Arm asleep: driving is back", None, fx + tuple(self._arm_wake_tick()))

    def _tidy(self) -> Reply:
        if not self._arm_up():
            return Reply(False, "Tidy needs the arm robot: start 'Arm robot: tidy up' (in the sim) or the arm node")
        v = self.values
        r = self._enter("TIDY", "Tidying up: looking for things on the floor", "info")
        self.tidy_seen_on, self.tidy_off_t = False, None
        req = dict(verb="tidy", max_objects=int(v["tidy.max_objects"]), radius=float(v["tidy.radius"]))
        return Reply(True, r.message, None, r.effects + (("arm", req),))

    def _arm(self, a: dict) -> Reply:
        what = str(a.get("do", ""))
        if what in ("wake", "sleep"):                # Dec 14: the Arm page's Wake arm / Sleep arm
            return self._arm_wake(what == "wake")
        if what == "model":                       # the page's drawing of the arm (omni_arm manual.py model())
            if self.arm_model is not None:
                return Reply(True, "", self.arm_model)
            if self.arm is None or self.now - self.t_arm > ARM_STALE:
                return Reply(False, "No arm node")
            return Reply(False, "Asked the arm for its model: try again", None, (("arm", dict(verb="model")),))
        # what the arm sees (Dec 7, omni_arm arm_view.py): the cameras alone, any time arm_node runs
        if what in ("scene", "view", "find"):
            if self.arm is None or self.now - self.t_arm > ARM_STALE:
                return Reply(False, "No arm node")
            if what == "view":
                return Reply(True, "", None, (("arm", dict(verb="view", mode="depth" if a.get("mode") == "depth"
                                                               else "color", ttl=float(a.get("ttl", 10.0)))),))
            if what == "find":
                self.page_finds += 1
                return Reply(True, "Looking", None, (("arm", dict(
                    verb="find", id=f"page-{self.page_finds}", color=a.get("color") or None,
                    shape=str(a.get("shape") or "any"), max_range=float(a.get("max_range_m", 1.6)))),))
            fresh = self.arm_scene is not None and self.now - self.t_arm_scene < SCENE_FRESH
            ask = (("arm", dict(verb="scene")),)               # a keep-alive: the arm sends each new frame's (Dec 8)
            since = a.get("since")
            if fresh and since is not None and self.arm_scene.get("t") == since:
                return Reply(True, "", dict(same=True, t=since), ask)      # the page has this one: not sent again
            return Reply(fresh, "" if fresh else "Asked the arm for the scene: try again",
                         self.arm_scene if fresh else None, ask)
        if not self._arm_up():
            return Reply(False, "The arm isn't connected")
        if what in ("bin", "put_down"):                  # what the page's pick holds: into the bin, or put down
            held = ((self.arm or {}).get("tidy") or {}).get("held")
            if held is None or (self.arm or {}).get("tidy_on"):
                return Reply(False, "The arm isn't holding anything" if held is None else "The task runs the arm")
            spd = {"speed": float(a["speed"])} if a.get("speed") is not None else {}   # the Arm page's slider
            if what == "bin":
                r = self._enter("TIDY", f"Object {held['id']} into the bin", "info")
                return Reply(True, r.message, None, r.effects + (("arm", dict(verb="stop", **spd)),))
            req = dict(verb="place", **spd)
            if a.get("x") is not None and a.get("y") is not None:   # a point the page picked (base_link, m)
                req.update(x=float(a["x"]), y=float(a["y"]), z=float(a.get("z", 0.0)), frame="base")
            else:
                req["ahead"] = True
            r = self._enter("TIDY", f"Putting object {held['id']} down", "info")
            return Reply(True, r.message, None, r.effects + (("arm", req),))
        if what == "hold" and self.mission == "TIDY":   # freeze: the task ends where the arm is, nothing to the bin
            self.mission, self.progress = "MANUAL", None
            self.task = "The arm's task stopped: holding where it is" + (" (with what it holds)" if (
                (self.arm or {}).get("tidy") or {}).get("held") else "")
            self.event("warn", self.task)
            return Reply(True, "Holding where it is", None, (("set_mode", "TELEOP", False), ("arm", dict(verb="hold"))))
        if self.mission == "TIDY":
            return Reply(False, "The tidy runs the arm: stop it first")
        if what == "pick":                               # one object of the last find (the Arm page)
            f = (self.arm or {}).get("found") or {}
            cands = {int(c["id"]): c for c in f.get("candidates") or []}
            try:
                oid = int(a["id"])
            except (KeyError, TypeError, ValueError):
                return Reply(False, "pick: an object id from the last find")
            if oid not in cands:
                return Reply(False, f"No object {oid} in the last find (find again)")
            if ((self.arm or {}).get("tidy") or {}).get("held") is not None:
                return Reply(False, "The arm holds something: put it down or bin it first")
            then = str(a.get("then", "bin"))
            if then not in ("bin", "hold"):
                return Reply(False, "pick: then = bin | hold")
            radius = max(float(self.values["tidy.radius"]), float(cands[oid].get("range_m", 1.0)) + 0.5)
            req = dict(verb="tidy", only=oid, max_objects=1, radius=radius)
            if a.get("speed") is not None:
                req["speed"] = float(a["speed"])             # the Arm page's slider: the whole pick at that speed
            if then == "hold":
                req.update(keep=True, carry="here")
            r = self._enter("TIDY", f"Picking object {oid}" + (", then holding it" if then == "hold" else
                                                                ", into the bin"), "info")
            return Reply(True, r.message, None, r.effects + (("arm", req),))
        # by hand from a computer (omni_arm manual.py): arm_node plans every goal clear of the robot, the floor and
        # the arm itself and refuses (the Logbook says why); here only the shape of the request
        if what in ("goto", "preview"):
            goal = {k: a[k] for k in ("joints", "pose", "name") if a.get(k) is not None}
            if len(goal) != 1:
                return Reply(False, f"arm {what}: one of joints, pose or name")
            req = dict(verb=what, **goal)
            for k in ("gap", "speed"):
                if a.get(k) is not None:
                    req[k] = float(a[k])
            if "gap_mm" in a and a["gap_mm"] is not None:
                req["gap"] = float(a["gap_mm"]) / 1000.0
            label = goal.get("name") or ("joints" if "joints" in goal else "a tool pose")
            return Reply(True, f"{'Planning' if what == 'preview' else 'Arm to'} {label}", None, (("arm", req),))
        if what == "nudge":
            req = dict(verb="nudge", frame="tool" if a.get("frame") == "tool" else "base")
            for k in ("dx", "dy", "dz", "dpitch", "droll", "speed"):
                if a.get(k) is not None:
                    req[k] = float(a[k])
            return Reply(True, "", None, (("arm", req),))
        if what == "teach_pose":                  # Dec 14: one of the arm's own poses is where it is now (omni_arm)
            name = str(a.get("name", "")).strip()
            if name not in ("stow", "high", "predrop", "drop"):
                return Reply(False, "teach: stow | high | predrop | drop")
            if self.mission not in ("IDLE", "MANUAL"):
                return Reply(False, f"Teaching a pose needs the robot still: stop {self.mission} first")
            return Reply(True, f"Teaching {name}: where the arm is now", None, (("arm", dict(verb=what, name=name)),))
        if what in ("save_pose", "delete_pose"):
            name = str(a.get("name", "")).strip()
            if not name:
                return Reply(False, "a pose name")
            return Reply(True, f"{'Saving' if what == 'save_pose' else 'Forgetting'} '{name}'", None,
                         (("arm", dict(verb=what, name=name)),))
        if what == "pose":
            name = str(a.get("name", ""))
            if name not in ARM_POSES:
                return Reply(False, f"arm pose: one of {', '.join(ARM_POSES)}")
            req = dict(verb="pose", name=name)
            if a.get("speed") is not None:
                req["speed"] = float(a["speed"])
            return Reply(True, f"Arm to {name}", None, (("arm", req),))
        if what == "gripper":
            if a.get("open"):                                   # wide open: as far as the jaw goes (gripper_open)
                req = dict(verb="gripper", open=True)
                if a.get("speed") is not None:
                    req["speed"] = float(a["speed"])
                return Reply(True, "Gripper wide open", None, (("arm", req),))
            gap = float(a.get("gap_mm", 0.0)) / 1000.0
            if not 0.0 <= gap <= 0.100:
                return Reply(False, "gripper: 0 to 100 mm")
            req = dict(verb="gripper", gap=gap)
            if a.get("speed") is not None:
                req["speed"] = float(a["speed"])
            return Reply(True, f"Gripper to {1000 * gap:.0f} mm", None, (("arm", req),))
        if what == "jog":
            joint, names = str(a.get("joint", "")), list(self.arm.get("names") or ())
            if joint not in names:
                return Reply(False, f"arm joint: one of {', '.join(names)}")
            deg = float(a.get("deg", 0.0))
            if not 0.0 < abs(deg) <= ARM_JOG_MAX:
                return Reply(False, f"jog: up to {ARM_JOG_MAX:.0f}° at a time")
            req = dict(verb="jog", joint=joint, delta=math.radians(deg))
            if a.get("speed") is not None:
                req["speed"] = float(a["speed"])
            return Reply(True, f"{joint.replace('_', ' ')} {deg:+g}°", None, (("arm", req),))
        if what == "dance":                       # arm_node plans to the dance's start, then plays it, all checked
            req = dict(verb="dance", name=str(a.get("name", "dance")))
            if a.get("speed") is not None:
                req["speed"] = float(a["speed"])
            return Reply(True, "Dancing", None, (("arm", req),))
        if what in ("hold", "relax"):
            text = "Arm holding" if what == "hold" else "Arm torque off: it drops, hold it"
            return Reply(True, text, None, (("arm", dict(verb=what)),))
        # the arm load calibration (design.md 4.5, omni_calib arm_load): arm_brain runs it, the person answers
        if what == "cal_load":
            if self.mission not in ("IDLE", "MANUAL"):
                return Reply(False, f"The arm load calibration needs the robot still: stop {self.mission} first")
            self.event("info", "Arm load calibration: started (the arm moves by itself)")
            return Reply(True, "Arm load calibration started", None,
                         (("arm", dict(verb="cal_load", quick=bool(a.get("quick", False)))),))
        if what == "cal_input":
            return Reply(True, "Sent", None, (("arm", dict(verb="cal_input", value=a.get("value", True))),))
        if what == "cal_cancel":
            return Reply(True, "Arm load calibration cancelled", None, (("arm", dict(verb="cal_cancel")),))
        return Reply(False, "arm: do = pose | gripper | jog | hold | relax | goto | preview | nudge | save_pose | "
                            "delete_pose | model | cal_load | cal_input | cal_cancel | find | pick | bin | put_down | "
                            "scene | view")

    # -- the AI client: console_ai.AiMixin; programs, zones, rooms, tf: console_edit.EditMixin; calibration:
    #    console_calib.CalibMixin -----------------------------------------------------------------------------


    def on_floor_state(self, s: dict, now: float):
        """omni_arm's height map state (2 Hz): its speed limit, and blind (null | "arm out" | "camera silent")."""
        self.floor, self.t_floor = s, now

    def floor_blind(self, now: float) -> str | None:
        """Why the floor camera can't see a drop now, or None (it can, or this robot has no height map: the catch
        robot, depth_layer:=raw). The arm robot needs one: its height map is all that keeps a new map's robot off a
        step down (Nov 25: the arm never read as stowed, every frame was skipped, and Explore drove to the den's
        edge)."""
        if self.t_floor == -math.inf and not self.caps.get("arm"):
            return None
        if now - self.t_floor > FLOOR_STALE:
            return "no word from the height map"
        return (self.floor or {}).get("blind") or None

    def on_arm_state(self, s: dict, now: float):
        """omni_arm's /arm/state (5 Hz). A tidy that ended by itself ends the mission; its events become ours."""
        was = self.arm
        self.arm, self.t_arm = s, now
        self.now = now
        if s.get("model"):                            # arm_node sends its model once (and on "model"): kept here
            self.arm_model = s["model"]
        new = []
        for ev in s.get("events", []):
            if ev.get("n", 0) > self.arm_ev:
                self.arm_ev = ev["n"]
                if was is not None:                       # not the backlog of a node that was already running
                    self.event("info", f"Arm: {ev['text']}")
                    new.append(str(ev.get("text", "")))
                    if str(ev.get("text", "")).startswith("tidy: "):
                        self.arm_said = str(ev["text"])[6:]
                        if self.mission in ("TIDY", "TOWER", "FETCH", "OBJECT"):
                            self.prog.say(now, self.arm_said, mission=self.mission)
        self._ai_on_arm(s, new)
        fun = self.fun_on_arm(s, was)
        if fun:
            return tuple(fun)
        t = s.get("tidy") or {}
        if self.mission == "TIDY":
            st = t.get("state", "")
            self.task = f"Tidying: {st.lower().replace('_', ' ')} ({t.get('picked', 0)} in the bin)" if st else self.task
            # the tidy ended: arm_node said tidy_on for this mission, then off with its task DONE, or off for
            # TIDY_END_HOLD s (Dec 14: one state with it off ended the mission while arm_node's tidy ran on; with the
            # mission over the D435 slept and the tidy waited for a depth frame for ever)
            # A state without tidy_on is the driver's fields alone: arm_node silent over 3 s (mission_node.arm_merged),
            # a long step, which says nothing about the tidy (Dec 14: a 5.5 s coverage plan ended a running Tidy)
            if s.get("tidy_on"):
                self.tidy_seen_on, self.tidy_off_t = True, None
            elif "tidy_on" in s and self.tidy_seen_on and self.tidy_off_t is None:
                self.tidy_off_t = now
            if self.tidy_seen_on and self.tidy_off_t is not None and (st == "DONE" or now - self.tidy_off_t >= TIDY_END_HOLD):
                self._ai_pick_end(t)
                self.mission, self.progress = "MANUAL", None
                self.task = (f"Tidy done: {t.get('picked', 0)} in the bin, {t.get('failed', 0)} not picked up"
                             + (f" ({t['reason']})" if t.get("reason") else ""))
                self.event("info", self.task)
                self.activity_sync()
                return (("set_mode", "TELEOP", False),)
        return ()

    def _mission(self, name: str) -> Reply:
        if name == "GOTO":
            return Reply(False, "Pick a goal on the map (Go To tab) to start Go To")
        if name == "TIDY":
            return self._tidy()
        if name in ("EXPLORE", "PATROL", "FOLLOW", "PROGRAM", "CALIBRATE"):
            return Reply(False, f"Start {name.title()} from its tab")
        if name not in MISSIONS:
            return Reply(False, f"Unknown mode '{name}'")
        if name == "CATCH" and not self.caps["catch"]:
            return Reply(False, "Catch needs the catch code running: in the sim, Home > 'Switch to the catch world' "
                                "(or 'Play catch' in the Launcher)")
        if name == "THROWER":
            self.thrower = dict(rpm=0.0, tilt=0.0, seq=0)
        if name == "MOTORS":
            self.manual_in = None
            self.motors["profile"] = None
            gone = self.wheels_missing()
            have = [i for i in range(N_WHEELS) if i not in gone]
            if not have:
                return Reply(False, "No drive motor answers on CAN: nothing to test (motor power, the CAN cable)")
            self.motors["wheels"] = [i for i in self.motors["wheels"] if i in have] or have[:1]
        text = {"IDLE": "Motors off", "MANUAL": "Driving by hand", "CATCH": "Playing catch",
                "THROWER": "Thrower bench test: base parked",
                "MOTORS": "Motor test: hold the dead man to turn the chosen wheels"}[name]
        return self._enter(name, text, "info")

    def _nav_goal(self, x, y, yaw, name, turn_deg) -> list:
        """Effects for a new Nav2 goal (replacing any), and the goal it becomes."""
        # frontier after frontier: the new goal preempts the one out (same behavior tree, which Nav2 requires to
        # preempt) and the robot rolls on; a cancel first stopped it at every goal change (Nov 28). The old goal's
        # outcome carries the old seq and is ignored.
        roll = self.goal is not None and self.mission == "EXPLORE" and self.goal["name"] == "frontier" == name
        fx = [("nav_cancel",)] if self.goal is not None and not roll else []
        self.goal_seq += 1
        self.creep, self.plan_xy = None, None              # a creep follows the old goal's plan
        fx += self._nav_setup()
        lim = self._nav_limits(turn_deg)
        here = self.pose[1:3] if self.pose is not None and self.pose[0] == "map" else (x, y)
        v = max(0.05, lim[1])
        self.goal = dict(x=x, y=y, yaw=yaw, name=name, seq=self.goal_seq, t0=self.robot_now(), v=v,
                         limit=self.values["goto.goal_time"] + 3.0 * math.hypot(x - here[0], y - here[1]) / v)
        self.d0 = None
        fx.append(lim)
        # Explore: Nav2's tree without recoveries (console_defs EXPLORE_BT); the others: the default one
        fx.append(("nav_goal", x, y, yaw, self.goal_seq) + ((EXPLORE_BT,) if self.mission == "EXPLORE" else ()))
        return fx

    def _nav_setup(self) -> list:
        """Effects that ready Nav2 for a goal: the nodes' Fast mode values and the controller (the holonomic follower's
        racing line, on a full map and on one being made: Dec 1, Fernando: one nav, Fast's), only those that change."""
        fx = []
        if self.fast_applied != self._fast_state():
            fx += self._fast_params(self._fast_state())
        ctl = FAST_FULL_CONTROLLER
        if ctl != self.controller:
            self.controller = ctl
            fx.append(("controller", ctl))
        return fx

    ai_nav_speed = None                              # an AI goal's top speed, m/s (_goto), None: the operator's goal

    def _nav_limits(self, turn_deg) -> tuple:
        """Nav2's top speed and turn rate, and which way the robot faces on the way (omni_bringup heading_node).
        The speed is Fast mode's for the task (as fast as it can stop: console_defs FAST_*) under the speed mode's cap
        (Dec 1). Explore never spins: a spinning lidar maps worse."""
        facing = self.values["goto.facing"]
        if facing == "spinning" and self.mission == "EXPLORE":
            facing = "forward"
        speed = ((FAST_EXPLORE_FREE if self.values["explore.no_drops"] else FAST_EXPLORE)
                 if self.mission == "EXPLORE" else
                 FAST_FULL_SPEED if self._fast_state()[1] else FAST_SPEED)
        speed = min(speed, self.speed_top())
        # an AI goal's own speed (slow / medium / fast, console_ai _ai_goto) may only ask for less than the speed mode
        # (Dec 5, Fernando: one global limit; the page's own Go To top speed went Dec 5 too)
        ai_v = self.ai_nav_speed if self.mission == "GOTO" else None
        if ai_v is not None:
            speed = min(speed, ai_v)
        turn_deg = min(max(turn_deg, FAST_TURN), math.degrees(self.turn_top()))
        speed = speed * self.tempo()                 # its mood's pace (emotion.nav off: exactly as set)
        return ("nav_limits", speed, math.radians(turn_deg), facing, math.radians(self.values["goto.spin"]))

    def _fast_state(self) -> tuple:
        """(Fast mode on, Fast mode on a full map, a full map, Fast on a map being made, the same with no drops):
        Fast mode is always on since Dec 1 (the speed mode caps it). A full map is a saved one SLAM localizes on,
        driven by Go To or Patrol (console_defs FULL_MAP_PARAMS, FAST_FULL_PARAMS); otherwise the map is still being
        made (Explore, or Go To while mapping: FAST_EXPLORE_PARAMS; NO_DROPS_PARAMS with explore.no_drops in
        Explore)."""
        full = self.slam.get("mode") == "localization" and self.mission in ("GOTO", "PATROL")
        growing = self.mission in ("GOTO", "EXPLORE", "PATROL") and not full
        return True, full, full, growing, growing and self.mission == "EXPLORE" and bool(self.values["explore.no_drops"])

    def _fast_params(self, state: tuple) -> list:
        """Effects that set the robot nodes' parameters for Fast mode's state (console_defs FAST_PARAMS: on;
        FAST_FULL_PARAMS: on on a full map; FULL_MAP_PARAMS: a full map), only those that change."""
        self.fast_applied = state
        tables = ((0, FAST_PARAMS), (1, FAST_FULL_PARAMS), (2, FULL_MAP_PARAMS), (3, FAST_EXPLORE_PARAMS),
                  (4, NO_DROPS_PARAMS))
        want = {}                                      # each parameter: its fast value if any active table sets it
        for k, table in tables:
            for node, ps in table.items():
                for name, (normal, fast) in ps.items():
                    if state[k]:
                        want[(node, name)] = fast
                    else:
                        want.setdefault((node, name), normal)
        fx = []
        for key, v in want.items():
            if self.params_applied.get(key, want_normal(tables, key)) != v:
                fx.append(("param", key[0], key[1], v))
            self.params_applied[key] = v
        return fx

    def _need_nav(self, new_map: bool = False) -> Reply | None:
        if not self.caps["nav"]:
            return Reply(False, "This needs navigation running: start 'Arm robot' (or 'Navigate (Nav2)') in "
                                "the Launcher")
        if self.slam.get("await_pose") and self.slam.get("mode") == "localization" and not new_map:
            return Reply(False, f"Say where the robot is on '{self.slam.get('map')}' first (Map › SLAM: Set "
                                "position, or At the map's start)")
        return None

    def _goto(self, x: float, y: float, yaw: float, name: str, ai_speed: float | None = None) -> Reply:
        """ai_speed: an AI goal's own top speed (console_ai _ai_goto), None for the operator's."""
        bad = self._need_nav()
        if bad:
            return bad
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return Reply(False, "The goal is not a number")
        label = f"'{name}'" if name else f"({x:.1f}, {y:.1f})"
        shut = self.doors_blocking(x, y)
        if shut:                                           # Nov 28: not a planner failure, a shut door
            msg = f"Can't reach {label}: it's {self.door_reason(shut)}"
            self.event("warn", msg)
            return Reply(False, msg)
        fx = list(self._enter("GOTO", f"Going to {label}", "info", cancel_nav=False).effects)
        self.ai_nav_speed = ai_speed
        fx += self._nav_goal(x, y, yaw, name, self.values["goto.turn"])
        return Reply(True, f"Going to {label}", None, tuple(fx))

    def _explore(self, new_map: bool) -> Reply:
        bad = self._need_nav(new_map)
        if bad:
            return bad
        fx = []
        if new_map:
            if not self.slam["managed"]:
                return Reply(False, "A new map needs the console to run SLAM: start 'Arm robot'")
            fx.append(("slam_start", "mapping", None, None))
            self.slam.update(mode=None, busy=True)
        elif self.slam["mode"] != "mapping":
            return Reply(False, "Exploring builds a map: press 'New map + explore' (or map in the SLAM tab first)")
        fx = list(self._enter("EXPLORE", "Exploring: waiting for the map", "info").effects) + fx
        if self.caps.get("arm"):
            fx.append(("arm", dict(verb="stop")))       # the arm stows: out, it hides the floor camera's drops
        self.explore = dict(phase="wait", start=None, t0=self.now, blacklist=[], reached=[], passed=[], info={}, t_plan=0.0,
                            t_goal=0.0, t_blind=None)
        if self.blocks:
            self.blocks = []
            fx.append(("masks",))
        return Reply(True, "Exploring", None, tuple(fx))

    def _patrol(self, route: str) -> Reply:
        bad = self._need_nav()
        if bad:
            return bad
        pts = self.routes.get(route)
        if not pts:
            return Reply(False, f"No route called '{route}'")
        r = self._enter("PATROL", f"Patrol '{route}'", "info")
        laps = int(self.values["patrol.laps"])
        self.patrol = dict(route=route, points=pts, i=0, step=1, lap=1, laps=laps, dwell_until=0.0, fails=0)
        return Reply(True, f"Patrolling '{route}'", None, r.effects)

    def _thrower(self, a: dict) -> Reply:
        if self.mission != "THROWER":
            return Reply(False, "Press 'Take control' in the Thrower tab first")
        if "rpm" in a:
            rpm = float(a["rpm"])
            if not 0.0 <= rpm <= FLY_RPM_MAX:
                return Reply(False, f"Flywheels: 0 to {FLY_RPM_MAX:g} rpm")
            self.thrower["rpm"] = rpm
        if "tilt" in a:
            t = float(a["tilt"])
            if not TILT_RANGE[0] <= t <= TILT_RANGE[1]:
                return Reply(False, f"Tilt: {TILT_RANGE[0]:g} to {TILT_RANGE[1]:g} deg")
            self.thrower["tilt"] = t
        launch_angle, lowest = launch_limits()
        el = launch_angle - self.thrower["tilt"]
        return Reply(True, f"Flywheels {self.thrower['rpm']:.0f} rpm, tilt {self.thrower['tilt']:.0f} deg (launch "
                           f"{el:.0f} deg" + (f": too flat to fire, {lowest:g} deg at least)" if el < lowest else ")"))

    def _motors(self, a: dict) -> Reply:
        """Which wheels the motor test's stick drives: wheels = a list of 0-based indices (the firmware's order)."""
        if self.mission != "MOTORS":
            return Reply(False, "Press 'Take control' in the Motors tab first")
        try:
            sel = sorted({int(i) for i in a.get("wheels", [])})
        except (TypeError, ValueError):
            return Reply(False, "wheels: a list of wheel numbers")
        if not sel or any(not 0 <= i < N_WHEELS for i in sel):
            return Reply(False, f"Pick one or more wheels, 1 to {N_WHEELS}")
        gone = [i for i in sel if i in self.wheels_missing()]
        if gone:                               # the firmware would fault-stop on turning it
            return Reply(False, f"The {', '.join(wheel_label(i) for i in gone)} motor isn't answering on CAN: nothing "
                                f"to test")
        self.motors["wheels"] = sel
        return Reply(True, "Stick drives " + ", ".join(wheel_label(i) for i in sel))

    def _motors_run(self, a: dict) -> Reply:
        """A timed profile on the chosen wheels (wheels up), for seeing how a motor and its wheel speed up and slow down
        (protocol 9: the firmware ramps at the asked rate, STATE carries each motor's current). preset "steps": rest,
        +speed, rest, -speed, +speed (a reversal), rest, each held `hold` s; "sweep": steady speeds up to `speed` and
        back, both ways (friction against speed). Or segments = [[rad/s, rad/s^2, hold s], ...]: ramp to the speed at
        that rate, then hold. speed / ramp default to the settings motors.max_speed / motors.ramp. stop = true ends it
        (the wheels ramp to rest at the default rate). Holding the stick's dead man takes over from a profile."""
        if self.mission != "MOTORS":
            return Reply(False, "Press 'Take control' in the Motors tab first")
        if a.get("stop"):
            was = self.motors.get("profile")
            self.motors["profile"] = None
            return Reply(True, f"Profile '{was['name']}' stopped: the wheels ramp to rest" if was else "No profile running")
        try:
            speed = min(abs(float(a.get("speed", self.values["motors.max_speed"]))), WHEEL_TEST_MAX)
            ramp = float(a.get("ramp", self.values["motors.ramp"]))
            hold = float(a.get("hold", 1.0))
            if not (WHEEL_TEST_ACCEL / 4 <= ramp <= WHEEL_TEST_ACCEL_MAX and 0.1 <= hold <= 10.0 and speed > 0.1):
                raise ValueError
        except (TypeError, ValueError):
            return Reply(False, f"speed 0.1 to {WHEEL_TEST_MAX:g} rad/s, ramp {WHEEL_TEST_ACCEL / 4:g} to "
                                f"{WHEEL_TEST_ACCEL_MAX:g} rad/s², hold 0.1 to 10 s")
        preset = str(a.get("preset", "steps" if "segments" not in a else "custom"))
        if preset == "steps":
            segs = [(0.0, ramp, 0.5), (speed, ramp, hold), (0.0, ramp, hold), (-speed, ramp, hold), (speed, ramp, hold),
                    (0.0, ramp, hold)]
        elif preset == "sweep":
            levels = [v for v in (2.5, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0) if v < speed - 0.5] + [speed]
            r = min(ramp, 200.0)                                   # steady speeds: how it gets there doesn't matter
            segs = [(s * v, r, 1.5) for s in (1.0, -1.0) for v in levels + levels[-2::-1]] + [(0.0, r, 0.5)]
        elif preset == "custom":
            try:
                segs = [(float(w), float(r), float(h)) for w, r, h in a["segments"]]
            except (KeyError, TypeError, ValueError):
                return Reply(False, "segments: a list of [rad/s, rad/s², hold s]")
            bad = [s for s in segs if not (abs(s[0]) <= WHEEL_TEST_MAX + 1e-6 and
                                           WHEEL_TEST_ACCEL / 4 <= s[1] <= WHEEL_TEST_ACCEL_MAX and 0.0 <= s[2] <= 10.0)]
            if not segs or len(segs) > 40 or bad:
                return Reply(False, f"1 to 40 segments, each |speed| ≤ {WHEEL_TEST_MAX:g} rad/s, ramp "
                                    f"{WHEEL_TEST_ACCEL / 4:g}-{WHEEL_TEST_ACCEL_MAX:g} rad/s², hold 0-10 s")
        else:
            return Reply(False, "preset: steps or sweep (or give segments)")
        # each segment lasts its ramp (from the speed before) plus its hold
        plan, w0, t = [], 0.0, 0.0
        for w, r, h in segs:
            t += abs(w - w0) / r + h
            plan.append((t, w, r))
            w0 = w
        if t > WHEEL_PROFILE_MAX_S:
            return Reply(False, f"That profile lasts {t:.0f} s: {WHEEL_PROFILE_MAX_S:g} s at most")
        self.manual_in = None
        self.motors["profile"] = dict(name=preset, plan=plan, total=t, t0=None, t=0.0)
        wh = ", ".join(wheel_label(i) for i in self.motors["wheels"])
        self.event("info", f"Motor test: profile '{preset}' on wheel {wh}, {t:.1f} s")
        return Reply(True, f"Profile '{preset}' on wheel {wh}: {len(plan)} segments, {t:.1f} s",
                     dict(total=round(t, 3), segments=[[w, r, round(te, 3)] for te, w, r in plan]))

    def _profile_now(self, now: float):
        """(speed, ramp) of the running profile now, or None once it's over."""
        p = self.motors.get("profile")
        if p is None:
            return None
        if p["t0"] is None:
            p["t0"] = now
        p["t"] = now - p["t0"]
        for t_end, w, r in p["plan"]:
            if p["t"] < t_end:
                return w, r
        self.motors["profile"] = None
        self.event("info", f"Motor test: profile '{p['name']}' done")
        return None

    def motors_ramp(self) -> float:
        """The ramp the motor test asks the firmware for now (rad/s^2: /wheels/cmd a_brake, protocol 9)."""
        p = self.motors.get("profile")
        if p is not None and p["t0"] is not None:
            for t_end, _, r in p["plan"]:
                if p["t"] < t_end:
                    return r
        return float(self.values["motors.ramp"])

    def motors_output(self, now: float):
        """The motor test's wheel speeds this tick (rad/s, the firmware's wheel order), or None (send nothing): a
        running profile (motors_run) on the chosen wheels, else the stick's forward axis on them while the dead man is
        held, zeros for ZERO_TAIL after it is let go. Holding the dead man ends a profile."""
        if self.mission != "MOTORS":
            return None
        if self.motors.get("profile") is not None:
            if self.motors_active(now):
                self.motors["profile"] = None
                self.event("info", "Motor test: the stick took over from the profile")
            else:
                wr = self._profile_now(now)
                w = 0.0 if wr is None else wr[0]
                return [w if i in self.motors["wheels"] else 0.0 for i in range(N_WHEELS)]
        if self.manual_in is None:
            return None
        age = now - self.t_manual
        if age > MANUAL_TIMEOUT + ZERO_TAIL:
            self.manual_in = None
            return None
        if age > MANUAL_TIMEOUT:
            return [0.0] * N_WHEELS
        w = shape(self.manual_in[0], self.values["motors.expo"]) * self.values["motors.max_speed"]
        return [w if i in self.motors["wheels"] else 0.0 for i in range(N_WHEELS)]

    def thrower_cmd(self):
        """(tilt rad, flywheel rpm, fire_seq) for /thrower/cmd while THROWER runs, else None."""
        if self.mission != "THROWER":
            return None
        t = self.thrower
        return math.radians(t["tilt"]), t["rpm"], t["seq"]

    # -- Follow (Program, Map edit, Calibrate: the mixins) ---------------------------------------------------------
    def _follow(self, mode: str) -> Reply:
        from omni_console.people import Follower
        if mode not in ("follow", "tag"):
            return Reply(False, "follow: mode 'follow' or 'tag'")
        v = self.values
        r = self._enter("FOLLOW", "Follow me: looking for a person" if mode == "follow" else "Tag: looking for a person",
                        "info")
        speed = min(v["tag.speed"], KID_SPEED) if mode == "tag" else v["follow.speed"]
        self.follower = Follower(mode, v["follow.distance"], speed)
        self.follow_cmd, self.t_follow = (0.0, 0.0, 0.0), self.now
        return Reply(True, r.message, None, r.effects)

    def on_people(self, people, now: float):
        """The node's people (base frame, people.detect) from each lidar scan while FOLLOW, MESSAGE or FETCH runs."""
        self.fun_people(people, now)
        if self.mission != "FOLLOW" or self.follower is None:
            return
        f = self.follower
        self.follow_cmd = f.tick(now, people, self.odom_pose)
        self.t_follow = now
        self.task = f.text()
        for e in f.events:
            self.event("info", e)
        f.events.clear()


    # -- the driving missions' twist ------------------------------------------------------------------------------
    def drive_output(self, now: float):
        """(vx, vy, wz) to send now for MANUAL, FOLLOW, PROGRAM, CALIBRATE, or None (send nothing). Translation is
        capped in an edge's slow band (zones.py)."""
        from omni_console.zones import speed_cap
        self.now = now
        self.fx_queue += self._ai_tick(now)
        tw = None
        if self.gesture is not None and (self.mission != "MANUAL" or self.manual_in is not None or
                                         self.gesture.done(now) or self.base_free(now) not in ("",)):
            if self.mission == "MANUAL" and not self.gesture.done(now) and self.manual_in is None:
                self.zero_until = now + ZERO_TAIL                  # stopped short (a fault): a clean stop
            self.gesture = None                     # a feeling's gesture ends at any stick, mission, fault or its end
        if self.mission == "MANUAL":
            tw = self.manual_output(now)
            if tw is None and self.gesture is not None:
                tw = self.gesture.twist(now)
                if tw is None:
                    self.gesture, self.zero_until = None, now + ZERO_TAIL
        elif self.mission == "FOLLOW" and self.follower is not None:
            tw = self.follow_cmd if now - self.t_follow < 0.5 else (0.0, 0.0, 0.0)      # no scan: stop
            k = self.tempo()
            if k < 1.0:
                tw = (tw[0] * k, tw[1] * k, tw[2])
        elif self.mission in FUN_MISSIONS:
            tw = self.fun_twist(now)
        elif self.mission == "PROGRAM" and self.runner is not None:
            p = self.runner
            tw = p.tick(now, self.odom_pose)
            place = p.wants_goto()
            if place is not None:
                x, y, yaw = self.places[place]
                self.fx_queue += self._nav_goal(x, y, yaw, place, self.values["goto.turn"])
            if tw == "done":
                name, err = p.name, p.error
                t = self.ai_book.running(("move",))
                if t is not None:
                    m = p.measured()
                    self.ai_book.finish(t, "FAILED" if err else "SUCCEEDED", self.wall_time(),
                                        f"stopped: {err}" if err else
                                        f"done: turned {m['turned_deg']:.0f} deg, drove {m['distance_m']:.2f} m in "
                                        f"{m['duration_s']:.1f} s", result=dict(error="timeout") if err else None,
                                        evidence=m)
                self.runner = None
                self.mission, self.progress = "MANUAL", None
                self.zero_until = now + ZERO_TAIL
                self.task = f"Program '{name}' stopped: {err}" if err else f"Program '{name}' finished"
                self.event("warn" if err else "info", self.task)
                tw = (0.0, 0.0, 0.0)
            else:
                self.task = f"Program '{p.name}': {p.label()}"
                self.progress = max(0, p.i) / max(1, len(p.steps))
        elif self.mission == "EXPLORE" and self.explore is not None:
            tw = self._backout_twist()
            if tw is None and self.creep is not None:
                tw = self._creep_twist()
        elif self.mission in NAV_MISSIONS and self.creep is not None:
            tw = self._creep_twist()
        elif self.mission == "CALIBRATE" and self.calib_run is not None:
            c = self.calib_run
            tw = c.tick(now, self.odom_pose, self.mcu)
            self.task = f"Calibrating ({c.proc}): {c.text()}"
            if c.proc in ("mounts", "board"):
                self._mounts_finish()
            if c.phase == "done" and c.result is not None and c.proc == "imu_level" and not getattr(c, "saved", False):
                c.saved = True
                self._calib_save(c.proc, c.result)
        if tw is None and self.mission in ("MANUAL", "IDLE") and now < self.zero_until:
            tw = (0.0, 0.0, 0.0)                         # a driving mission just stopped: hold zero a moment
        self.slow = None
        if tw is not None and self.pose is not None and self.pose[0] == "map" and (self.edges or self.slow_zones):
            cap, e = speed_cap(self.edges.values(), self.pose[1], self.pose[2], self.slow_zones.values())
            if cap is not None:
                name = next((n for book in (self.edges, self.slow_zones) for n, x in book.items() if x is e), "edge")
                self.slow = (cap, name)
                v = math.hypot(tw[0], tw[1])
                if v > cap:
                    tw = (tw[0] * cap / v, tw[1] * cap / v, tw[2])
        # the robot's own driving slows with its localization (omni_slam's health); a person at the sticks doesn't
        h = self.loc_health_now()
        if tw is not None and h is not None and self.mission in ("FOLLOW", "PROGRAM", "CALIBRATE"):
            k = float(h.get("speed_scale", 1.0))
            if k < 1.0:
                tw = (tw[0] * k, tw[1] * k, tw[2] * k)
        self.last_cmd = tw
        return tw

    def _person_rel(self):
        """The followed person as [distance m, bearing rad] from the robot (the page places it on its map)."""
        f, p = self.follower, self.odom_pose
        if f is None or f.target is None or p is None:
            return None
        dx, dy = f.target[0] - p[0], f.target[1] - p[1]
        return [round(math.hypot(dx, dy), 2), round(math.atan2(dy, dx) - p[2], 3)]

    def on_diag(self, d: dict):
        """mcu_link's /mcu/diag: the drive motors' and CAN1's health every 100 ms (the fault stop's message uses the
        last second; the Base tab shows the latest)."""
        if isinstance(d, dict) and d.get("rx_frames") is not None:
            self.diags = (self.diags + [d])[-30:]

    def on_traction(self, s: dict, now: float):
        """mcu_link's /traction/state (10 Hz): on, a cap in force, the slip and IMU shortfall it sees, its cuts."""
        if isinstance(s, dict):
            self.traction, self.t_traction = s, now

    def traction_config(self) -> dict:
        """The Base page's traction settings as mcu_link's /traction/config (its traction_* parameters)."""
        v = self.values
        return dict(enable=bool(v["traction.on"]), slip=float(v["traction.slip"]),
                    shortfall=float(v["traction.shortfall"]), a_min=float(v["traction.a_min"]),
                    recover=float(v["traction.recover"]))

    def on_link(self, link: dict):
        """mcu_link's /mcu/link (1 Hz): connected, why it last dropped, the MCU's restarts it saw."""
        self.link = link if isinstance(link, dict) else None

    def wheels_missing(self) -> list:
        """The wheels (0-based) whose motor isn't answering on CAN (STATE dm_err DM_NO_REPLY, protocol 8)."""
        from omni_console.checks import DM_NO_REPLY
        return [i for i, e in enumerate((self.mcu or {}).get("dm_err") or []) if e == DM_NO_REPLY]

    def on_mcu(self, mcu: dict | None):
        """The MCU's summary (status.mcu_summary), from the node at 20 Hz. A fault that appears is said once, with its
        hint, and so is its clearing; an e-stop or the MCU's fault stop ends the mission (the robot doesn't re-arm by
        itself); an MCU that goes quiet (the link) is said once."""
        prev, self.mcu = self.mcu, mcu
        if mcu is None:
            return
        from omni_console.status import can_context, dm_text, stop_cause
        hints = {f["name"]: f["hint"] for f in mcu.get("faults", [])}
        old = {f["name"] for f in (prev or {}).get("faults", [])}
        new = set(hints) - old
        codes = list(mcu.get("dm_err") or [])
        for n in sorted(new):
            serious = n in ("ESTOP", "LINK_LOST", "MOTOR_SILENT", "MOTOR_ERR", "LOW_BATT", "FAULT_STOP")
            if n in ("MOTOR_SILENT", "MOTOR_ERR", "LOW_BATT") and "FAULT_STOP" in new:
                continue                                 # said once, as the fault stop's cause
            if n == "FAULT_STOP" and self.mission != "IDLE" and mcu.get("mode") != "ESTOP":
                continue                                 # the mode it ends says it (below), with the cause
            if n == "FAULT_STOP":
                ctx = can_context(self.diags[-10:], wheel_label)
                text = (f"FAULT_STOP: the MCU stopped and disarmed the base because {stop_cause(mcu, wheel_label)}. "
                        + (f"In the last second: {ctx}. " if ctx else "")
                        + "The mode ended: fix that, then start a mode again (STOP first clears the stop).")
            elif n in ("MOTOR_SILENT", "MOTOR_ERR") and any(c is not None and c >= 8 for c in codes):
                text = f"{n}: " + "; ".join(f"the {wheel_label(i)} motor {'is ' if c == 255 else 'reports '}"
                                            f"{dm_text(c)}" for i, c in enumerate(codes) if c is not None and c >= 8)
            elif n == "IMU_SILENT" and self.now - self.t_mcu_back < 5.0:
                text = "IMU_SILENT: the BNO085 is starting again after the MCU restarted (heading from the wheels " \
                       "until it reports)"
                serious = None
            else:
                text = f"{n}: {hints[n]}"
            self.event("error" if serious else "warn" if serious is not None else "info", text)
        for n in sorted(old - set(hints)):
            self.event("info", f"{n} cleared")
        quiet, was = mcu.get("age", 0.0) > 1.0, (prev or {}).get("age", 0.0) > 1.0
        link = self.link or {}
        if quiet and not was:
            why = (f"mcu_link: {link['last_error']}" if not link.get("connected", True) and link.get("last_error")
                   else "no state for 1 s with the USB port still open: the MCU is hung, or the link is jammed")
            self.event("error", f"The MCU went quiet ({why}). The MCU stops the robot by itself after 0.5 s without "
                                "commands.")
        elif was and not quiet:
            self.t_mcu_back = self.now
            n = int(link.get("mcu_restarts") or 0)
            u = int(link.get("usb_only_drops") or 0)
            if n > self.mcu_restarts_seen:
                why = link.get("last_reset") or "its watchdog, a crash, or a power dropout"
                self.event("warn", f"The MCU is back: it restarted ({n} restart{'s' if n > 1 else ''} since mcu_link "
                                   f"started), reset by {why}. It boots disarmed: start a mode again.")
            elif u > self.usb_drops_seen:
                self.event("warn", f"The MCU is back: it kept running, so only its USB connection dropped ({u} time"
                                   f"{'s' if u > 1 else ''} since mcu_link started): the cable, the hub, or a power or "
                                   "ground disturbance on the USB lines (motor current sharing the Teensy's ground?).")
            else:
                self.event("info", "The MCU is back")
            self.mcu_restarts_seen, self.usb_drops_seen = n, u
        if mcu.get("mode") == "ESTOP" and (prev or {}).get("mode") != "ESTOP" and self.mission != "IDLE":
            r = self._enter("IDLE", "E-stop: motors off. Release it, then start a mode again", "error")
            self.fx_queue += list(r.effects)
        elif "FAULT_STOP" in hints and "FAULT_STOP" not in old and self.mission != "IDLE":
            # the MCU stopped the base (firmware.h's fault stop); IDLE's DISARM request is what lets it re-arm
            ctx = can_context(self.diags[-10:], wheel_label)
            r = self._enter("IDLE", f"FAULT_STOP: the MCU stopped the base: {stop_cause(mcu, wheel_label)}. "
                                    + (f"In the last second: {ctx}. " if ctx else "")
                                    + "Fix it, then start a mode again", "error")
            self.fx_queue += list(r.effects)

    def pop_fx(self) -> list:
        fx, self.fx_queue = self.fx_queue, []
        return fx

    def _slam(self, verb: str, a: dict) -> Reply:
        s = self.slam
        if verb in ("slam_new", "slam_load", "initial_pose"):
            self.loc_epoch += 1                           # the AI's last find no longer counts (odom may jump)
        if verb == "initial_pose":
            if s["mode"] != "localization":
                return Reply(False, "Setting the position is for localizing on a saved map (SLAM tab: Load)")
            if a.get("start"):                            # "the robot is where the map was started"
                if not s.get("has_start"):
                    return Reply(False, f"'{s['map']}' was saved without its start: set the position on the map")
                x, y, yaw = (float(v) for v in self.map_start_source(s["map"]))
                where = "at the map's start"
            else:
                x, y, yaw = float(a["x"]), float(a["y"]), float(a.get("yaw", 0.0))
                where = f"at ({x:.1f}, {y:.1f})"
            self.event("info", f"Robot placed {where}")
            s["start"] = [x, y, yaw]                      # the map view shows it there until the scan matcher agrees
            s["await_pose"] = False                       # loc_monitor may search again from here when lost
            s["placed_t"] = self.now
            return Reply(True, f"Position set {where}: now matching the scan to the map", None,
                         (("initial_pose", x, y, yaw),))
        if verb == "relocalize":                          # the operator asks loc_monitor to search the whole map
            if s["mode"] != "localization":
                return Reply(False, "Searching is for localizing on a saved map (Load one first)")
            s["await_pose"] = False
            s["placed_t"] = self.now
            self.event("info", "Searching the whole map for the robot")
            return Reply(True, "Searching the whole map for the robot (a few seconds)", None, (("relocalize",),))
        if verb == "slam_save":
            name = str(a["name"]).strip()
            if not MAP_NAME.match(name):
                return Reply(False, "Map names: letters, digits, - and _ (up to 40)")
            if s["mode"] != "mapping":                     # slam_toolbox can't serialize a map it only localizes on
                return Reply(False, "Saving is for a map being made (New map, or Explore): a loaded map is already "
                                    "saved" if s["mode"] else "SLAM isn't running")
            return Reply(True, f"Saving map '{name}'...", None, (("slam_save", name),))
        if not s["managed"]:
            return Reply(False, "Switching maps needs the console to run SLAM: start 'Arm robot' in the "
                                "Launcher")
        if verb == "slam_host":
            return self._slam_host(str(a.get("host", "")), bool(a.get("restart", False)))
        fx = list(self._enter("MANUAL", "Changing maps", "info").effects) if self.mission in NAV_MISSIONS else []
        if verb == "slam_new":
            s.update(mode=None, busy=True, start=None, await_pose=False, has_start=False, placed_t=None)
            self.event("info", "Starting a new map")
            return Reply(True, "Starting a new map: drive (or Explore) to fill it", None,
                         tuple(fx + [("slam_start", "mapping", None, None)]))
        name = str(a["name"])
        if name not in s["maps"]:
            return Reply(False, f"No saved map called '{name}'")
        here = bool(a.get("here", False)) and self.pose is not None and self.pose[0] == "map"
        pose = list(self.pose[1:]) if here else list(self.map_start_source(name) if self.map_start_source
                                                     else [0.0, 0.0, 0.0])
        # Dec 2 (Fernando): Load doesn't try to find the robot. It waits until the operator says where it is (a click on
        # the map, or "at the map's start"); until then loc_monitor doesn't search (status slam.await_pose). Load here
        # knows already: the robot keeps the pose it has.
        has_start = bool(self.map_start_known(name)) if self.map_start_known else False
        s.update(mode=None, busy=True, start=None if not here else pose, await_pose=not here, has_start=has_start,
                 placed_t=self.now if here else None)
        self.event("info", f"Loading map '{name}'")
        msg = (f"Localizing on '{name}' where the robot is now" if here else
               f"Loading '{name}': then say where the robot is (Set position, or At the map's start)")
        return Reply(True, msg, None, tuple(fx + [("slam_start", "localization", name, pose)]))

    def pc_agent(self):
        """The main PC's host_agent report while fresh (hosts.py), else None: what "SLAM on: Main PC" needs."""
        return next((h for h in self.hosts.values() if h.get("role") == "pc"), None)

    def _slam_host(self, host: str, restart: bool) -> Reply:
        """Where SLAM runs (Dec 5, Fernando: "when I enable PC SLAM it overrides the robot's; if the robot doesn't hear
        from the PC's SLAM it falls back to its own"). Both restart SLAM where the robot is: the robot's own in standby
        beside the PC's (pc) or alone (robot). A map being made would be lost: that needs restart (a new map)."""
        s = self.slam
        if host not in ("robot", "pc"):
            return Reply(False, "SLAM runs on 'robot' or 'pc'", {"error": "bad_request"})
        if host == s.get("host", "robot"):
            return Reply(True, f"SLAM already runs on the {'main PC' if host == 'pc' else 'robot'}")
        if host == "pc" and self.pc_agent() is None:
            return Reply(False, "The main PC isn't heard from: start its agent (ros/tools/pc_agent.sh on the PC, same "
                                "ROS domain)")
        if s["busy"] or s["mode"] is None:
            return Reply(False, "SLAM is starting: try again when it runs")
        if s["mode"] == "mapping" and not restart:
            return Reply(False, "A map is being made: switching starts SLAM again and loses it. Save it first, or "
                                "switch with a new map (restart)")
        where = "the main PC" if host == "pc" else "the robot"
        fx = list(self._enter("MANUAL", "Moving SLAM", "info").effects) if self.mission in NAV_MISSIONS else []
        s.update(busy=True, mode=None, host=host, pc=None, arbiter=None)
        self.loc_epoch += 1                           # the AI's last find no longer counts (map -> odom may jump)
        self.event("info", f"SLAM moves to {where}" + (" (the robot's own as the fallback)" if host == "pc" else ""))
        # Dec 15 (Fernando): offloading over 2.4 GHz Wi-Fi has the latency tails characterization/wifi measured; warn
        # (not refuse: the robot's own SLAM stays the fallback)
        band = "; ".join(w for w in (h.get("wifi_warn") for h in self.hosts.values()) if w) if host == "pc" else ""
        if band:
            self.event("warn", band)
        tail = f". Warning: {band}" if band else ""
        if restart or not s.get("map"):
            s.update(start=None, await_pose=False, has_start=False, placed_t=None)
            return Reply(True, f"Starting a new map on {where}{tail}", None,
                         tuple(fx + [("slam_start", "mapping", None, None, host)]))
        here = self.pose is not None and self.pose[0] == "map"
        pose = list(self.pose[1:]) if here else list(s.get("start") or [0.0, 0.0, 0.0])
        s.update(start=pose, await_pose=False, placed_t=self.now)
        return Reply(True, f"SLAM on {where}, localizing on '{s['map']}' where the robot is{tail}", None,
                     tuple(fx + [("slam_start", "localization", s["map"], pose, host)]))

    def _nav_host(self, host: str) -> Reply:
        """Where Nav2 and the height map run (Dec 15, Fernando: "Nav2 and a height map run on main PC button, similar to
        the SLAM one"): the main PC's (the robot's stopped first) or the robot's own; the robot takes them back by itself
        when the PC goes quiet or its job fails (nav_host.py). A navigation mission stops: its goal belongs to the Nav2
        that is going away."""
        n = self.navhost
        if host not in ("robot", "pc"):
            return Reply(False, "Navigation runs on 'robot' or 'pc'", {"error": "bad_request"})
        if not n.get("movable"):
            return Reply(False, "Navigation can't move here: the robot step runs it (the sim, or navigation off)")
        if host == n.get("host"):
            return Reply(True, f"Navigation already runs on the {'main PC' if host == 'pc' else 'robot'}")
        if host == "pc" and self.pc_agent() is None:
            return Reply(False, "The main PC isn't heard from: start its agent (ros/tools/pc_agent.cmd on the PC)")
        fx = list(self._enter("MANUAL", "Moving navigation", "info").effects) if self.mission in NAV_MISSIONS else []
        n["host"] = host
        where = "the main PC" if host == "pc" else "the robot"
        self.event("info", f"Navigation (Nav2 + height map) moves to {where}"
                           + (" (the robot's own takes back over if the PC goes quiet)" if host == "pc" else ""))
        band = "; ".join(w for w in (h.get("wifi_warn") for h in self.hosts.values()) if w) if host == "pc" else ""
        if band:
            self.event("warn", band)
        return Reply(True, f"Navigation moves to {where}: Go To comes back when its Nav2 is up (the robot's takes "
                           f"~1 min on the Pi, the PC's ~40 s){'. Warning: ' + band if band else ''}", None,
                     tuple(fx + [("nav_host", host)]))

    def set_slam(self, **kw):
        """The node's view of SLAM: mode (mapping / localization / None), map, managed, maps, busy."""
        old = self.slam.get("mode")
        self.slam.update(kw)
        if old == "mapping" and self.slam["mode"] != "mapping" and self.mission == "EXPLORE":
            self._finish_explore("SLAM stopped mapping")

    def _set(self, key: str, value) -> Reply:
        s = SETTING.get(key)
        if s is None:
            return Reply(False, f"Unknown setting '{key}'")
        v = s.coerce(value)
        self.values[key] = v
        self.settings_changed = True
        fx = []
        if key == "face.on":                          # the console starts / stops face_node (mission_node.FaceProc)
            fx.append(("face_proc", bool(v)))
        if key == "catch.returns":
            fx.append(("param", "catch_behavior", "return_throws", v))
        elif key == "catch.return_to":
            fx.append(("param", "catch_behavior", "return_to", "other" if v == "the other player" else "thrower"))
        elif key == "explore.no_drops" and self.mission == "EXPLORE":
            fx += self._fast_params(self._fast_state())
            fx.append(self._nav_limits(self.values["goto.turn"]))
        elif key in ("goto.facing", "goto.spin", "goto.turn") and self.mission in ("GOTO", "EXPLORE", "PATROL"):
            fx.append(self._nav_limits(self.values["goto.turn"]))
        return Reply(True, f"{s.label}: {self._fmt(s, v)}", self.schema(), tuple(fx))

    @staticmethod
    def _fmt(s: Setting, v) -> str:
        if isinstance(v, str):
            return v
        return ("on" if v else "off") if isinstance(v, bool) else f"{v:g} {s.unit}".rstrip()

    def _enter(self, mission: str, task: str, level: str, cancel_nav: bool = True) -> Reply:
        fx = []
        t = self.ai_book.running()
        if t is not None:                                # the robot switched away under the AI's task: it ends
            self._ai_end_running("CANCELLED", f"the robot was switched to {mission}: {task}")
        if self.mission in ("FOLLOW", "PROGRAM", "CALIBRATE") and mission in ("MANUAL", "IDLE"):
            self.zero_until = self.now + ZERO_TAIL       # a program stopped mid-turn: zeros, not silence
        if cancel_nav and self.goal is not None:
            fx.append(("nav_cancel",))
            self.goal = None
        if self.mission in ("TIDY", "FETCH", "TOWER", "OBJECT") and mission != self.mission:
            fx.append(("arm", dict(verb="stop")))       # the arm stows (a drop under way finishes first; held: the bin)
        if self.mission == "GOALIE" and mission != "GOALIE":
            fx.append(("goalie", False))                # the ball tracker sleeps again
        if self.fun is not None:
            self.fun, self.dance, self.goalie = None, None, None
        if mission != "EXPLORE":
            self.explore = None
        if mission != "PATROL":
            self.patrol = None
        if mission != "FOLLOW":
            self.follower = None
        if mission != "PROGRAM":
            self.runner = None
        if mission != "CALIBRATE":
            self.calib_run = None
        self.jam, self.homing = None, False              # a new task: its own jam check (_jammed sets homing after)
        if mission != "EXPLORE":
            self._drop_blocks()
        if mission != "IDLE":
            self.stuck = None                            # the stuck fault holds through the stop, until a new mode
        if mission in NAV_MISSIONS:
            self.nav_home = tuple(self.pose[1:4]) if self.pose is not None and self.pose[0] == "map" else None
        mode = MODE_OF[mission]
        if mode != self.robot_mode or self.pending_mode is not None:
            fx.append(("set_mode", mode, False))     # kid: unused, mode_manager keeps the speed mode's profile
            self.pending_mode = mode
        if mission != "MANUAL":
            self.manual_in = None
        if self.act is not None:                         # a person (or the AI) moved the robot on: the task is over
            self._act_close("stopped" if mission in ("IDLE", "MANUAL") else "replaced", task)
        self.mission, self.task = mission, task
        self.arm_said = ""
        self.progress = 0.0 if mission == "GOTO" else None
        self.event(level, task)
        self._act_open()
        return Reply(True, task, None, tuple(fx))

    # -- Explore and Patrol: what to do next ---------------------------------------------------------------------
    def tick(self, now: float, grid=None) -> tuple:
        """Every ~0.5 s from the node (grid: explore.Grid of the current map while exploring). Returns effects."""
        self.now = now
        pre = self._arm_wake_tick()
        if self.doors_dirty:                              # a door seen shut or open again: the keepout mask follows
            self.doors_dirty = False
            pre.append(("masks",))
        lost = self._lost_tick(now)
        if lost is not None:                               # paused, relocalizing: nothing else drives
            self.activity_sync()
            return tuple(pre + lost)
        fx = self._ai_tick(now)
        if not fx:
            fx = self._jam_tick(now)
        if not fx and self.mission in FUN_MISSIONS:
            fx = self.fun_tick(now)
        if not fx and self.mission == "EXPLORE" and self.explore is not None:
            fx = self._explore_tick(now, grid)
        elif not fx and self.mission == "PATROL" and self.patrol is not None:
            fx = self._patrol_tick(now)
        self.activity_sync()
        return tuple(pre + list(fx))

    # -- the jam check: no headway toward a Nav2 goal, or a goal taking too long --------------------------------------
    def robot_now(self) -> float:
        """The robot's clock: the pose's TF stamp (sim time in the sim, which runs ~0.35x real time in WSL: on the
        console's wall clock a moving robot timed out, Nov 25), else the console's."""
        return self.now if self.pose_t is None else self.pose_t

    def _jam_tick(self, now: float) -> list:
        """GOTO / EXPLORE / PATROL: a goal out for goto.stuck_time without the robot getting JAM_MOVE from where it
        last got to, or a goal past its own time limit (_nav_goal), is a jam (_jammed). Robot time (robot_now). The
        still clock runs only while a goal is out and carries across goals: Explore replanning while wedged, or Nav2
        aborting goal after goal from the same spot, is still a jam. A goal's time limit also catches wheels spinning
        against something the lidar can't see, where the pose keeps moving (Nov 25, the sim's den barrier).
        Explore stalled on its way to a frontier goal skips that opening first, once per spot: the controller failing
        the last bit (Nov 25, hm9: 0.17 m short, it drove off at once toward home) or a way that closed (Nov 26, hm18: a
        door open across the hallway) is not a wedged robot. Stalled again without headway, it is a jam."""
        if self.mission not in NAV_MISSIONS or self.pose is None or self.pose[0] != "map":
            return []
        now = self.robot_now()
        x, y = self.pose[1], self.pose[2]
        j, g = self.jam, self.goal
        if j is None or math.hypot(x - j["x"], y - j["y"]) >= JAM_MOVE:
            self.jam = j = dict(x=x, y=y, still=0.0, t=now, skipped=False, plan=list(self.plan_xy or []))
        elif self.plan_xy and not j["still"]:            # the plan it follows while making headway (blocks)
            j["plan"] = list(self.plan_xy)
        dt, j["t"] = min(1.0, max(0.0, now - j["t"])), now
        if g is None:
            return []
        j["still"] += dt
        if (j["still"] >= CREEP_AFTER and not j.get("crept") and self.creep is None
                and not (self.explore or {}).get("backout")):
            j["crept"] = True                              # once per spot (headway makes a new jam dict)
            self._creep(f"no headway for {j['still']:.0f} s")
        if j["still"] >= self.values["goto.stuck_time"]:
            e = self.explore
            if (self.mission == "EXPLORE" and e is not None and e["phase"] == "explore" and g["name"] == "frontier"
                    and not j.get("skipped")):
                j.update(still=0.0, skipped=True)
                if self._excuse(g, "no headway"):          # wedged, not a way that closed: no block, goal kept
                    self.goal = None
                    e["stale"], e["t_done"] = e.get("grid"), self.now
                    return [("nav_cancel",)]
                fx = self._explore_skip(self.now, f"no headway for {self.values['goto.stuck_time']:.0f} s on the way",
                                        reached=False)
                if math.hypot(x - g["x"], y - g["y"]) > 2 * EXPLORE_NEAR:
                    fx += self._block_ahead(x, y, j.get("plan"))
                self._backout("no headway", BACKOUT_STALL)  # and off whatever holds it, the way it came (hm30)
                return fx
            return self._jammed(f"no headway for {j['still']:.0f} s")
        if now - g.get("t0", now) > g.get("limit", math.inf):
            return self._jammed(f"not there after {now - g['t0']:.0f} s")
        return []

    def _jammed(self, why: str) -> list:
        """Stuck on the way to a goal: the stuck fault (status.stuck, an error event), the goal given up, and a drive
        home (GOTO 'home'): the map's place 'home', else where the task started (Explore: where exploring started).
        Stuck on the way home, already home, or no home known: IDLE (the motors off) to wait for a person. The fault
        holds until a person starts another mode."""
        x, y = self.pose[1], self.pose[2]
        g, e, v = self.goal, self.explore, self.values
        label = "its goal" if g is None else (g["name"] or f"({g['x']:.1f}, {g['y']:.1f})")
        stuck = dict(x=round(x, 2), y=round(y, 2), why=why, goal=label)
        home = self.places.get("home") or (e or {}).get("start") or self.nav_home
        homing = self.homing or (e is not None and e["phase"] == "home")
        area = (e or {}).get("info", {}).get("known_m2")
        what = f"Stuck at ({x:.1f}, {y:.1f}) on the way to {label} ({why}" + (f"; {area:.0f} m² mapped)" if area
                                                                             else ")")
        if homing or home is None or math.hypot(home[0] - x, home[1] - y) < JAM_MOVE:
            fx = list(self._enter("IDLE", f"{what}: free it, then start a mode again", "error").effects)
            self.stuck = stuck
            return fx
        fx = list(self._enter("GOTO", f"{what}: driving home", "error").effects)
        self.homing, self.stuck = True, stuck
        return fx + self._nav_goal(home[0], home[1], home[2], "home", v["goto.turn"])

    def _explore_tick(self, now: float, grid) -> list:
        from omni_console.explore import ExploreParams, frontier_goal, still_open
        e = self.explore
        e.setdefault("passed", [])
        e.setdefault("done", set())
        v = self.values
        blind = self.floor_blind(now)
        if e["phase"] == "wait":
            ready = (self.slam["mode"] == "mapping" and grid is not None and self.pose is not None
                     and self.pose[0] == "map")
            if not ready or blind:
                if ready:
                    self.task = f"Exploring: waiting for the floor camera ({blind})"
                if now - e["t0"] > FLOOR_WAIT:
                    self._finish_explore("the map never came (is SLAM running?)" if not ready else
                                         f"the floor camera can't see drops ({blind})", "warn")
                return []
            e.update(phase="explore", start=self.pose[1:], t0=now, t0_robot=self.robot_now())
        if blind:                                          # no drop can be seen: stop rather than drive on blind
            e["t_blind"] = now if e["t_blind"] is None else e["t_blind"]
            if now - e["t_blind"] >= FLOOR_GRACE:
                cancel = self.goal is not None
                self._finish_explore(f"stopped: the floor camera can't see drops ({blind})", "error")
                return [("nav_cancel",)] if cancel else []
        else:
            e["t_blind"] = None
        if e.get("backout"):                               # drive_output drives it; no goal meanwhile
            return []
        if e["phase"] == "home":
            if self.goal is None and e.get("t_home") is not None and now >= e["t_home"] and e["start"] is not None:
                e["t_home"] = None
                sx, sy, syaw = e["start"]
                return self._nav_goal(sx, sy, syaw, "start", v["goto.turn"])
            return []
        if grid is not None and e["info"]:                 # the area mapped so far, not only at the last plan
            e["info"]["known_m2"] = round(grid.known_area(), 1)
            if self.goal is not None:
                self.task = f"Exploring: {e['info']['frontiers']} openings left, {e['info']['known_m2']:.0f} m² mapped"
        # on the robot's clock (robot_now), as the jam check: the sim runs at ~0.35x real time in WSL
        time_up = self.robot_now() - e.get("t0_robot", e["t0"]) > 60.0 * v["explore.max_time"]
        g = self.goal                                      # hovering just short of a frontier goal: there
        if (g is not None and g["name"] == "frontier" and self.pose is not None and self.pose[0] == "map"
                and math.hypot(self.pose[1] - g["x"], self.pose[2] - g["y"]) < EXPLORE_NEAR):
            rt = self.robot_now()
            if e.get("near") is None or e["near"][0] != g["seq"]:
                e["near"] = (g["seq"], rt)
            if rt - e["near"][1] >= EXPLORE_NEAR_S:
                return self._explore_skip(now, "there", reached=True)
        else:
            e["near"] = None
        p_ex = ExploreParams(v["explore.radius"], v["explore.min_frontier"])
        # depth-first by room (explore.ROOM_COMMIT): the room committed to (the spot of the goal that entered it) and
        # the rooms left; a goal that leaves the room is never handed off or switched to mid-drive: the robot drives
        # its last goal there to the end and decides on the next map, so what the lidar sees late behind the room's
        # furniture is still taken before the room is called done (Nov 28)
        rk = dict(room_xy=e.get("room") or (e["start"][:2] if e["start"] else None), done=e["done"],
                  heading=self._travel_heading())
        if (g is not None and g["name"] == "frontier" and self.pose is not None and self.pose[0] == "map"
                and grid is not None and not time_up and now >= e["t_plan"] and now - e["t_goal"] > 1.0
                and math.hypot(self.pose[1] - g["x"], self.pose[2] - g["y"]) < EXPLORE_HANDOFF
                and not any(math.hypot(g["x"] - a, g["y"] - b) < p_ex.reached_r for a, b in e["passed"])):
            # nearly there: the next goal now, this one counted passed, sent while the robot rolls on
            # (EXPLORE_HANDOFF); none (or this one again): this one is driven to the end as before. Passed for good:
            # excluded from that one plan only, the robot shuttled between two goals 1.8 m apart in bedroom 2 for
            # 120 s, each handing off to the other (Nov 28, ex9). Passed, not reached: the robot never stood there, so
            # the frontier round it stays a goal (frontier_goal's passed); and a goal near a spot passed before is
            # driven to the end, so a place is handed off once
            e["t_plan"] = now + 1.0
            nxt, info = frontier_goal(grid, self.pose[1:], e["start"], p_ex, e["blacklist"], e["reached"],
                                      e["passed"] + [(g["x"], g["y"])], **rk)
            info.pop("room", None)                         # a set of cells: never into the status (JSON)
            if nxt is not None and math.hypot(nxt[0] - g["x"], nxt[1] - g["y"]) >= 0.3 and not info.get("leaving"):
                e["passed"].append((g["x"], g["y"]))
                e["info"], e["t_goal"] = info, now
                self.task = f"Exploring: {info['frontiers']} openings left, {info['known_m2']:.0f} m² mapped"
                return self._nav_goal(nxt[0], nxt[1], nxt[2], "frontier", v["goto.turn"])
        # after an arrival (or a failure) plan on the next /map, not the one from before the drive: slam_toolbox
        # refreshes it every map_update_interval (2 s), and the stale map made reached openings look uncleared
        fresh = grid is not e.get("stale") or now - e.get("t_done", -math.inf) > MAP_WAIT
        need = self.goal is None and now >= e["t_plan"] and fresh
        if grid is not None:
            e["grid"] = grid
        seen = (self.goal is not None and grid is not None and now - e["t_goal"] > 2.0
                and not still_open(grid, (self.goal["x"], self.goal["y"])))
        if time_up or ((need or seen) and grid is not None):
            goal, info = (None, e["info"]) if time_up else frontier_goal(
                grid, self.pose[1:], e["start"],
                p_ex, e["blacklist"], e["reached"], e["passed"], **rk)
            room_keys = info.pop("room", set())            # the room's cells (a set): never into the status (JSON)
            e["info"] = info
            e["t_plan"] = now + 1.0
            if info.get("room_xy") is not None:
                e["room"] = info["room_xy"]
            if goal is None and not time_up and e["blacklist"] and e.get("passes", 0) < EXPLORE_PASSES:
                # the skipped spots once more, from wherever the robot is now: a failure is often the moment's (a
                # floor mark since cleared, the robot's own spot; Nov 26, hm23 left the kitchen north this way; a
                # person standing in the doorway: Nov 28, the robustness runs, where Fast Explore's goals fail at
                # once without Nav2's recoveries and one end pass per run went home with 32 and 116 m² mapped). The
                # first pass at once, the later ones EXPLORE_PASS_WAIT after the last failure (the person moves on)
                rt = self.robot_now()
                wait = e.get("t_fail", -math.inf) + EXPLORE_PASS_WAIT - rt
                if e.get("passes", 0) >= 1 and wait > 0:
                    self.task = (f"Exploring: {len(e['blacklist'])} skipped openings, trying them again in "
                                 f"{wait:.0f} s")
                    return []
                e["passes"] = e.get("passes", 0) + 1
                e["second"] = True                         # and without the blocks (hm23: one shut bedroom 3's door)
                self.event("info", f"Trying the {len(e['blacklist'])} skipped openings once more")
                e["blacklist"] = []
                self._drop_blocks()
                goal, info = frontier_goal(grid, self.pose[1:], e["start"], p_ex, (), e["reached"], e["passed"], **rk)
                room_keys = info.pop("room", set())
                e["info"] = info
            if goal is None:
                why = "time is up" if time_up else "nothing left to explore"
                if v["explore.return_home"] and e["start"] is not None:
                    e["phase"] = "home"
                    self._drop_blocks()
                    self.task = f"Exploring done ({why}): driving back"
                    self.event("info", self.task)
                    sx, sy, syaw = e["start"]
                    return self._nav_goal(sx, sy, syaw, "start", v["goto.turn"])
                self._finish_explore(why)
                return [("nav_cancel",)] if self.goal is not None else []
            if self.goal is not None and math.hypot(goal[0] - self.goal["x"], goal[1] - self.goal["y"]) < 0.3:
                return []
            if info.get("leaving"):
                if self.goal is not None:                  # the room's last goal: driven to the end first
                    return []
                e["done"] |= room_keys
                e["room"] = (goal[0], goal[1])
                self.event("info", f"Room explored ({info.get('room_m2', 0):.0f} m² of floor): on to "
                                   f"({goal[0]:.1f}, {goal[1]:.1f})")
            e["t_goal"] = now
            self.task = (f"Exploring: {info['frontiers']} openings left, {info['known_m2']:.0f} m² mapped")
            return self._nav_goal(goal[0], goal[1], goal[2], "frontier", v["goto.turn"])
        return []

    def _block_ahead(self, x: float, y: float, plan=None) -> list:
        """A no-go spot where the robot stalled on its way (Nov 26, hm18-19: a door open across the hallway left a gap
        the global planner took and the robot couldn't pass, goal after goal): on Nav2's plan BLOCK_AHEAD from the robot
        (else nothing), a BLOCK_R disc in the keepout mask for the rest of this Explore and its drive home. It closes a
        1 m corridor by itself (the keepout filter isn't inflated) and stays clear of the robot's own cell. The plan is
        the one it followed while it last made headway (Nav2 replans during its recoveries: the plan of the moment led
        back the other way, and the block closed the hallway behind the robot, hm21), searched on from its point
        nearest the robot."""
        pts = plan if plan else (self.plan_xy or [])
        if not pts:
            return []
        k0 = min(range(len(pts)), key=lambda k: math.hypot(pts[k][0] - x, pts[k][1] - y))
        e = self.explore or {}
        for px, py in pts[k0:]:
            if math.hypot(px - x, py - y) >= BLOCK_AHEAD:
                from omni_console.explore import connected
                grid, start = e.get("grid"), e.get("start")
                if (grid is not None and start is not None
                        and not connected(grid, (x, y), start[:2], self.blocks + [(px, py)], BLOCK_R)):
                    self.event("warn", f"Not marking ({px:.1f}, {py:.1f}) impassable: it would cut the way back")
                    return []
                self.blocks.append((round(px, 2), round(py, 2)))
                self.event("warn", f"Marked ({px:.1f}, {py:.1f}) as impassable for this exploration")
                return [("masks",)]
        return []

    def nav_zones(self) -> dict:
        """The no-go zones for Nav2's keepout mask: the map's, the doors believed shut (a strip along each leaf; Nov
        28), and Explore's blocks as small polygons while it explores (not on the way back: a block must never keep the
        robot from home)."""
        z = dict(self.zones)
        for k in sorted(self.shut_doors):
            if k in self.map_doors:
                z[f"_door {k}"] = door_strip(self.map_doors[k])
        if not self.blocks or self.explore is None or self.explore["phase"] != "explore":
            return z
        for k, (bx, by) in enumerate(self.blocks):
            z[f"_block{k}"] = [(bx + BLOCK_R * math.cos(a * math.pi / 4), by + BLOCK_R * math.sin(a * math.pi / 4))
                               for a in range(8)]
        return z

    def _explore_skip(self, now: float, why: str, reached: bool) -> list:
        """Done with the frontier goal out without Nav2's verdict: within EXPLORE_NEAR of it (reached, as a success),
        or stalled just short of it (skipped, as a failure). The goal is cancelled; the next plan waits for a fresh map
        as after any drive (_nav_done)."""
        g, e = self.goal, self.explore
        self.goal = None
        e["stale"], e["t_done"] = e.get("grid"), now
        (e["reached"] if reached else e["blacklist"]).append((g["x"], g["y"]))
        if not reached:
            self.event("warn", f"Skipping an opening at ({g['x']:.1f}, {g['y']:.1f}): {why}")
        return [("nav_cancel",)]

    # -- backing out of a tight spot (Nov 26, hm23): the robot drove in beside the kitchen island's stools, whose seats
    # the floor camera marked only once it stood there; from inside Nav2's inscribed radius NavFn finds no path and the
    # backup recovery refuses ("collision ahead"), so goal after goal failed from the one spot for 400 s and the whole
    # kitchen north and the rooms past it were blacklisted and never seen
    def _boxed(self) -> bool:
        """Is the robot nearer walls or floor marks (Explore's grid) than Nav2 can plan from?"""
        from omni_console.explore import clearance_at
        grid = (self.explore or {}).get("grid")
        return (grid is not None and self.pose is not None and self.pose[0] == "map"
                and clearance_at(grid, self.pose[1:3]) < BACKOUT_CLEAR)

    def _backout(self, why: str, min_len: float = 0.0) -> bool:
        """Start backing out along the robot's own trail (at least min_len) to the nearest point Nav2 can plan from
        (drive_output drives it, on the manual input above Nav2's). False: no such point within BACKOUT_MAX of trail.
        Stalled on a doorway's jamb by a ramp (Nov 26, hm30) the wheels' slip had put the pose 0.4 m off, onto the
        doorway's middle, so the spot didn't look tight; Explore skipped the goal, jammed, and Nav2 couldn't drive home
        from there: a stall backs out too."""
        from omni_console.explore import backout_path
        e = self.explore
        if e is None or e.get("grid") is None or self.pose is None or self.pose[0] != "map":
            return False
        x, y = self.pose[1], self.pose[2]
        path = backout_path(e["grid"], list(e.get("trail") or []) + [(x, y)], BACKOUT_CLEAR, BACKOUT_MAX, min_len)
        if not path:
            return False
        e["backout"] = dict(path=path, i=0, t0=self.robot_now(), start=(x, y))
        self.task = "Exploring: backing out of a tight spot"
        self.event("warn", f"Backing out of a tight spot at ({x:.1f}, {y:.1f}) the way it came ({why})")
        return True

    # -- creeping along Nav2's plan through a tight spot (Nov 26, world:=course: MPPI asked 0.01-0.04 m/s at the spiral's
    # 0.8 m gap for a minute, the guard clear, while NavFn's plan ran down the gap's middle; the home's 24 in door)
    def _creep(self, why: str) -> bool:
        """Start following Nav2's current plan CREEP_LEN m from its point nearest the robot (drive_output drives it on
        the manual input, above Nav2's; the drive guard still applies). False: no plan to follow."""
        if self.pose is None or self.pose[0] != "map" or not self.plan_xy or len(self.plan_xy) < 2:
            return False
        x, y = self.pose[1], self.pose[2]
        pts = self.plan_xy
        k = min(range(len(pts)), key=lambda i: (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2)
        path, run = [tuple(pts[k])], 0.0
        for a, b in zip(pts[k:], pts[k + 1:]):
            run += math.hypot(b[0] - a[0], b[1] - a[1])
            path.append(tuple(b))
            if run >= CREEP_LEN:
                break
        if run < 0.2:                                      # the goal is right here: nothing to creep along
            return False
        self.creep = dict(path=path, i=0, t0=self.robot_now(), start=(x, y))
        self.event("warn", f"Creeping along the plan from ({x:.1f}, {y:.1f}) through a tight spot ({why})")
        return True

    def _creep_twist(self):
        """The creep's twist (body frame), or None when no creep is on (it ends at its path's end or after CREEP_S)."""
        c = self.creep
        if c is None or self.pose is None or self.pose[0] != "map" or self.mission not in NAV_MISSIONS:
            self.creep = None
            return None
        _, x, y, yaw = self.pose
        path = c["path"]
        while c["i"] < len(path) and math.hypot(path[c["i"]][0] - x, path[c["i"]][1] - y) < (
                0.08 if c["i"] < len(path) - 1 else 0.04):
            c["i"] += 1
        rt = self.robot_now()
        pg = c.get("prog")
        if pg is None or math.hypot(x - pg[0], y - pg[1]) >= NO_PROGRESS_M:
            c["prog"] = pg = (x, y, rt)
        if c["i"] >= len(path) or rt - c["t0"] > CREEP_S or rt - pg[2] > NO_PROGRESS_S:
            sx, sy = c["start"]
            self.event("info", f"Creep {'done' if c['i'] >= len(path) else 'timed out'}: "
                               f"{math.hypot(x - sx, y - sy):.2f} m from where it stalled")
            self.creep = None
            return (0.0, 0.0, 0.0)
        if self._floor_ahead(x, y, path[c["i"]:]):
            sx, sy = c["start"]
            self.event("info", f"Creep stopped: something low on the floor ahead (the floor camera's), "
                               f"{math.hypot(x - sx, y - sy):.2f} m from where it stalled")
            self.creep = None
            return (0.0, 0.0, 0.0)
        tx, ty = path[c["i"]]
        dx, dy = tx - x, ty - y
        d = math.hypot(dx, dy)
        v = CREEP_SPEED if c["i"] < len(path) - 1 else min(CREEP_SPEED, max(0.04, d))
        dx, dy = dx / d * v, dy / d * v
        cs, sn = math.cos(yaw), math.sin(yaw)
        return (cs * dx + sn * dy, -sn * dx + cs * dy, 0.0)

    def _floor_ahead(self, x: float, y: float, path) -> bool:
        """An obstacle or drop on the height map (floor_grid: /floor_obstacles/grid, set by the node) within the robot's
        radius of the next CREEP_LOOK m of path. The creep drives under the lidar guard alone, which sees nothing
        below its plane: in the Nov 28 robustness runs a creep shoved a shoe the camera had mapped 0.63 m down the
        hall, where it then blocked the way."""
        g = self.floor_grid
        if g is None or not path:
            return False
        pts, run, last = [], 0.0, (x, y)
        for p in path:
            seg = math.hypot(p[0] - last[0], p[1] - last[1])
            n = max(1, int(seg / (g.res / 2)))
            pts += [(last[0] + (p[0] - last[0]) * k / n, last[1] + (p[1] - last[1]) * k / n) for k in range(1, n + 1)]
            run += seg
            last = p
            if run >= CREEP_LOOK:
                break
        r = int(math.ceil(CREEP_CLEAR / g.res))
        H, W = g.data.shape
        for px, py in pts:
            if math.hypot(px - x, py - y) > CREEP_LOOK:
                break
            i, j = g.cell(px, py)
            for a in range(max(0, i - r), min(H, i + r + 1)):
                for b in range(max(0, j - r), min(W, j + r + 1)):
                    if g.data[a, b] >= 100 and math.hypot((a - i) * g.res, (b - j) * g.res) <= CREEP_CLEAR:
                        return True
        return False

    def _excuse(self, g: dict, why: str) -> bool:
        """A frontier goal failed with the robot in a tight spot: the spot's fault, so the goal isn't blacklisted and
        the robot backs out. Once per goal: failing again it is blacklisted as usual."""
        e = self.explore
        if e is None or not self._boxed():
            return False
        ex = e.setdefault("excused", [])
        if any(math.hypot(g["x"] - a, g["y"] - b) < 0.3 for a, b in ex) or not self._backout(why):
            return False
        ex.append((g["x"], g["y"]))
        return True

    def _travel_heading(self):
        """The robot's way of travel (rad, map frame): from its trail's point 0.6 m back to where it is; None when it
        hasn't come that far (the start) or the pose isn't on the map. explore.frontier_goal's heading."""
        e = self.explore
        if e is None or self.pose is None or self.pose[0] != "map":
            return None
        x, y = self.pose[1], self.pose[2]
        for px_, py_ in reversed(e.get("trail") or []):
            if math.hypot(x - px_, y - py_) >= 0.6:
                return math.atan2(y - py_, x - px_)
        return None

    def _stuck_spot(self, why: str) -> bool:
        """A frontier goal failed and the robot hasn't moved 0.3 m since the last one failed: NavFn can't plan from this
        spot, whatever the goal (Nov 28: in the kitchen's corner, rd3, and bathroom 2's, ta2, every opening failed at
        once and was put aside within ~6-10 s with the robot standing still, then the second pass the same, and
        Explore went home with 65 m² mapped; the robot drove home fine after backing out; rd5 in the walk-in closet:
        backed out 3 times and NavFn still found no way out of it, nor home, a stale mark across its door). Clear
        Nav2's costmaps (its default tree's recovery; Explore's tree has none) and back out along the trail (at least
        BACKOUT_STALL), keeping the goal, once per spot; the first failure is skipped as usual."""
        e = self.explore
        if e is None or self.pose is None or self.pose[0] != "map":
            return False
        here = (self.pose[1], self.pose[2])
        prev, e["fail_at"] = e.get("fail_at"), here
        if prev is None or math.hypot(here[0] - prev[0], here[1] - prev[1]) > 0.3:
            return False
        tried = e.setdefault("spot_outs", [])
        if any(math.hypot(here[0] - a, here[1] - b) < 0.5 for a, b in tried):
            return False
        self.fx_queue.append(("clear_costmaps",))
        tried.append(here)
        if not self._backout(f"{why}, again from the same spot", BACKOUT_STALL):
            self.event("warn", f"Clearing Nav2's costmaps at ({here[0]:.1f}, {here[1]:.1f}): goals fail from here")
        return True

    def _backout_twist(self):
        """EXPLORE's own driving: None while Nav2 drives (the trail recorded: where the robot's body has been), a
        back-out's twist (body frame; the base is holonomic) while one is on."""
        e = self.explore
        if self.pose is None or self.pose[0] != "map":
            return None
        _, x, y, yaw = self.pose
        b = e.get("backout")
        tr = e.setdefault("trail", [])
        if b is None:
            if not tr or math.hypot(x - tr[-1][0], y - tr[-1][1]) >= TRAIL_STEP:
                tr.append((x, y))
                del tr[:-TRAIL_N]
            return None
        path = b["path"]
        while b["i"] < len(path) and math.hypot(path[b["i"]][0] - x, path[b["i"]][1] - y) < (
                0.05 if b["i"] < len(path) - 1 else 0.02):        # passing through; the last point itself
            b["i"] += 1
        rt = self.robot_now()
        pg = b.get("prog")
        if pg is None or math.hypot(x - pg[0], y - pg[1]) >= NO_PROGRESS_M:
            b["prog"] = pg = (x, y, rt)
        if b["i"] >= len(path) or rt - b["t0"] > BACKOUT_S or rt - pg[2] > NO_PROGRESS_S:
            e["backout"] = None
            sx, sy = b.get("start", (x, y))
            if math.hypot(x - sx, y - sy) >= BACKOUT_MOVED:
                self.jam = None                            # it got off: headway starts again from here (else the
            #                                                next stall without headway is a jam, as before)
            e["trail"] = tr[:max(0, len(tr) - len(path))] + [(x, y)]
            self.task = "Exploring: out of the tight spot" if b["i"] >= len(path) else "Exploring: backing out timed out"
            return (0.0, 0.0, 0.0)
        tx, ty = path[b["i"]]
        dx, dy = tx - x, ty - y
        d = math.hypot(dx, dy)
        v = BACKOUT_SPEED if b["i"] < len(path) - 1 else min(BACKOUT_SPEED, max(0.04, d))
        dx, dy = dx / d * v, dy / d * v
        c, s = math.cos(yaw), math.sin(yaw)
        return (c * dx + s * dy, -s * dx + c * dy, 0.0)

    def _drop_blocks(self):
        """Explore's blocks off Nav2's keepout mask (the run is over)."""
        if self.blocks:
            self.blocks = []
            self.fx_queue.append(("masks",))

    def _finish_explore(self, why: str, level: str = "info"):
        area = (self.explore or {}).get("info", {}).get("known_m2")
        self._drop_blocks()
        self.explore, self.goal = None, None
        self.mission, self.progress = "MANUAL", None
        self.task = f"Exploring done: {why}" + (f", {area:.0f} m² mapped" if area else "")
        self.event(level, self.task)

    def _patrol_tick(self, now: float) -> list:
        p = self.patrol
        if self.goal is not None or now < p["dwell_until"]:
            return []
        x, y, yaw = p["points"][p["i"]]
        n = len(p["points"])
        shut = self.doors_blocking(x, y)
        if shut:                                           # Nov 28: a point behind a shut door is skipped, said why
            p["door_skips"] = p.get("door_skips", 0) + 1
            self.event("warn", f"Patrol '{p['route']}': skipping point {p['i'] + 1}: it's {self.door_reason(shut)}")
            if p["door_skips"] >= n or not self._patrol_next():
                return list(self._enter("MANUAL", f"Patrol '{p['route']}' stopped: the rest is behind shut doors",
                                        "warn").effects)
            return []
        p["door_skips"] = 0
        lap = f", lap {p['lap']}" + (f" of {p['laps']}" if p["laps"] else "")
        self.task = f"Patrol '{p['route']}': point {p['i'] + 1} of {n}{lap}"
        self.progress = p["i"] / max(1, n - 1)
        return self._nav_goal(x, y, yaw, f"point {p['i'] + 1}", self.values["goto.turn"])

    def _patrol_next(self) -> bool:
        """Advance to the next point; False when the patrol is over."""
        p = self.patrol
        n = len(p["points"])
        mode = self.values["patrol.mode"]
        i = p["i"] + p["step"]
        if mode == "back and forth":
            if i >= n or i < 0:
                p["step"] = -p["step"]
                i = p["i"] + p["step"]
                if p["step"] > 0:
                    p["lap"] += 1
        elif i >= n:
            if mode == "once":
                return False
            i = 0
            p["lap"] += 1
        if p["laps"] and p["lap"] > p["laps"]:
            return False
        p["i"] = i
        return True

    # -- what the robot reports ----------------------------------------------------------------------------------
    def on_robot_mode(self, text: str) -> tuple:
        fx = self._on_robot_mode(text)
        self.activity_sync()
        return fx

    def _on_robot_mode(self, text: str) -> tuple:
        """/robot_mode, e.g. "CATCH adult". Adopts the first one; afterwards a change nobody here asked for (another
        client of /set_mode) moves the mission along. Returns effects (a nav cancel when a Nav2 mission loses its
        mode)."""
        parts = text.split()
        if not parts:
            return ()
        mode, kid = parts[0].upper(), len(parts) > 1 and parts[1] == "kid"
        self.robot_mode, self.robot_kid = mode, kid
        if self.pending_mode is not None:
            if mode == self.pending_mode:
                self.pending_mode = None
            return ()
        adopt = {"CATCH": "CATCH", "TELEOP": "MANUAL", "THROWER": "THROWER", "PICK": "MANUAL", "WHEELS": "MOTORS"}
        if not self.adopted:
            self.adopted = True
            self.mission = adopt.get(mode, "IDLE")
            self.task = {"CATCH": "Playing catch", "MANUAL": "Ready to drive", "IDLE": "Motors off",
                         "THROWER": "Thrower bench test", "MOTORS": "Motor test"}[self.mission]
            self.event("info", f"Robot is in {mode} ({'kid' if kid else 'adult'} profile)")
            return ()
        if not self.mode_ok(self.mission, mode):
            fx = (("nav_cancel",),) if self.goal is not None else ()
            self.goal = self.explore = self.patrol = None
            self.follower = self.runner = self.calib_run = None
            self.mission = adopt.get(mode, "IDLE")
            self.task = f"Switched to {mode} outside the console"
            self.progress = None
            self.event("warn", self.task)
            return fx
        return ()

    def on_set_mode_result(self, ok: bool, message: str):
        if not ok:
            self.pending_mode = None
            self.event("error", f"mode change refused: {message}")

    def on_nav_feedback(self, seq: int, distance: float):
        if self.goal is None or seq != self.goal["seq"]:
            return
        g = self.goal                    # the time limit grows to Nav2's route (around walls: Nov 25, ~3x the line)
        if "v" in g and math.isfinite(distance):
            g["limit"] = max(g["limit"], self.values["goto.goal_time"] + 3.0 * distance / g["v"])
        if self.mission == "GOTO":
            if self.d0 is None or distance > self.d0:
                self.d0 = max(distance, 1e-3)
            self.progress = max(0.0, min(1.0, 1.0 - distance / self.d0))
            name = self.goal["name"] or f"({self.goal['x']:.1f}, {self.goal['y']:.1f})"
            self.task = f"Going to {name}: {distance:.1f} m left"

    def on_nav_done(self, seq: int, outcome: str, now: float | None = None, why: str | None = None):
        """outcome: succeeded | aborted | canceled | rejected. why: the node's account of a failure (nav_why.explain:
        Nav2's error code with the robot's state then). A goal replaced or cancelled here reports nothing."""
        self._why = why
        self._on_nav_done(seq, outcome, now)
        self.activity_sync()

    def _on_nav_done(self, seq: int, outcome: str, now: float | None = None):
        if self.goal is not None and seq == self.goal["seq"] and self.mission in ("FETCH", "MESSAGE", "OBJECT"):
            self.goal = None
            why = getattr(self, "_why", None) or {"aborted": "Nav2 gave up", "rejected": "Nav2 refused the goal",
                                                  "canceled": "cancelled"}.get(outcome, outcome)
            self.fx_queue += self.fun_nav_done(outcome == "succeeded", why)
            return
        if self.goal is None or seq != self.goal["seq"] or self.mission not in NAV_MISSIONS + ("PROGRAM",):
            return
        now = self.now if now is None else now
        g, self.goal = self.goal, None
        ok = outcome == "succeeded"
        if self.mission == "PROGRAM":                      # a program's goto block
            if self.runner is not None:
                self.runner.goto_state = "done" if ok else "failed"
            return
        why = getattr(self, "_why", None) or {"aborted": "Nav2 gave up (blocked or no path)",
                                              "rejected": "Nav2 refused the goal",
                                              "canceled": "cancelled by Nav2"}.get(outcome, outcome)
        if self.mission == "GOTO" and self.homing:            # the drive home after a jam
            s = self.stuck or {}
            if ok:
                self.mission, self.progress, self.homing = "MANUAL", None, False
                self.task = f"Home after getting stuck at ({s.get('x', 0):.1f}, {s.get('y', 0):.1f}): {s.get('why')}"
                self.event("warn", self.task)
            else:
                self.fx_queue += list(self._enter("IDLE", f"Stuck: could not drive home either ({why}): free it, then "
                                                          "start a mode again", "error").effects)
                self.stuck = s or dict(why=why)
            return
        if self.mission == "GOTO":
            name = g["name"] or f"({g['x']:.1f}, {g['y']:.1f})"
            self.mission, self.progress = "MANUAL", None
            shut = [] if ok else self.doors_blocking(g["x"], g["y"])
            if shut:                                       # a door seen shut on the way
                why = f"it's {self.door_reason(shut)}"
            self.task = f"Arrived at {name}" if ok else f"Could not reach {name}: {why}"
            self.event("info" if ok else "warn", self.task)
            t = self.ai_book.running(("goto",))
            if t is not None:
                ev = dict(nav2=outcome)
                if self.pose is not None:
                    fr, x, y, yaw = self.pose
                    ev.update(pose=dict(frame=fr, x=round(x, 3), y=round(y, 3), yaw_deg=round(math.degrees(yaw), 1)),
                              distance_to_goal_m=round(math.hypot(x - g["x"], y - g["y"]), 3),
                              heading_error_deg=round(math.degrees(math.remainder(yaw - g["yaw"], 2 * math.pi)), 1))
                self.ai_book.finish(t, "SUCCEEDED" if ok else "FAILED", self.wall_time(), self.task,
                                    result=None if ok else dict(error=f"nav2_{outcome}"), evidence=ev)
        elif self.mission == "EXPLORE":
            e = self.explore
            if e is None:
                return
            if e["phase"] == "home":
                if not ok and e.get("home_tries", 0) < HOME_RETRIES:      # a passing mark may have closed the way
                    e["home_tries"] = e.get("home_tries", 0) + 1
                    e["t_home"] = now + HOME_RETRY_S
                    # and back the way it came first, at least BACKOUT_STALL: Nov 28 (home ex7) it ended between the
                    # living room coffee table's legs, clear on Explore's grid but not on Nav2's (the floor camera's
                    # marks), and NavFn failed from there three times without the robot moving
                    self._backout(f"driving back: {why}", 0.0 if self._boxed() else BACKOUT_STALL)
                    self.event("warn", f"Driving back: {why}; trying again ({e['home_tries']} of {HOME_RETRIES})")
                    return
                self._finish_explore("back at the start" if ok else f"could not drive back: {why}")
                return
            e["stale"], e["t_done"] = e.get("grid"), now   # the next plan waits for a map drawn after this drive
            if ok:                                         # if its opening is still there, it can't be cleared from here
                e["reached"].append((g["x"], g["y"]))
            elif self._excuse(g, why):                     # the robot's tight spot, not the goal: backing out
                pass
            elif self._stuck_spot(why):                    # failing again from where the last failed: the spot's
                pass
            else:
                e["blacklist"].append((g["x"], g["y"]))
                e["t_fail"] = self.robot_now()             # the end's later passes wait from here
                self.event("warn", f"Skipping an opening at ({g['x']:.1f}, {g['y']:.1f}): {why}")
        elif self.mission == "PATROL":
            p = self.patrol
            if p is None:
                return
            if ok:
                p["fails"] = 0
                p["dwell_until"] = now + self.values["patrol.dwell"]
            else:
                p["fails"] += 1
                self.event("warn", f"Patrol: skipping {g['name']}: {why}")
                if p["fails"] >= 3:
                    self.patrol = None
                    self.mission, self.progress = "MANUAL", None
                    self.task = "Patrol stopped: three points in a row unreachable"
                    self.event("warn", self.task)
                    return
            if not self._patrol_next():
                route = p["route"]
                self.patrol = None
                self.mission, self.progress = "MANUAL", None
                self.task = f"Patrol '{route}' finished"
                self.event("info", self.task)

    def set_caps(self, **caps):
        self.caps.update(caps)
        if self.mission in NAV_MISSIONS and not self.caps["nav"]:
            self.goal = self.explore = self.patrol = None
            self.mission, self.progress = "MANUAL", None
            self.task = "Navigation stopped: goal dropped"
            self.event("warn", self.task)
        self.activity_sync()

    # -- the console's stick -----------------------------------------------------------------------------------
    def manual_input(self, vx: float, vy: float, wz: float, boost: bool, now: float):
        """The page's stick, -1..1 per axis (vx forward, vy left, wz turn left), sent while the dead man is held. In
        the motor test (MOTORS) its forward axis drives the chosen wheels (motors_output)."""
        if self.mission not in ("MANUAL", "MOTORS"):
            return
        c = lambda u: max(-1.0, min(1.0, float(u))) if math.isfinite(float(u)) else 0.0      # noqa: E731
        vx, vy, wz = c(vx), c(vy), c(wz)
        n = math.hypot(vx, vy)
        if n > 1.0:
            vx, vy = vx / n, vy / n
        self.manual_in = (vx, vy, wz, bool(boost))
        self.t_manual = now

    def manual_output(self, now: float):
        """The twist to send this tick (m/s, rad/s, body frame), or None (send nothing)."""
        if self.mission != "MANUAL" or self.manual_in is None:
            return None
        age = now - self.t_manual
        if age > MANUAL_TIMEOUT + ZERO_TAIL:
            self.manual_in = None
            return None
        if age > MANUAL_TIMEOUT:
            return (0.0, 0.0, 0.0)
        vx, vy, wz, _boost = self.manual_in
        e = self.values["manual.expo"]
        speed = self.speed_top()                       # full stick: the speed mode's top (Dec 1)
        n = math.hypot(vx, vy)
        k = speed * shape(n, e) / n if n > 1e-6 else 0.0
        return (vx * k, vy * k, shape(wz, e) * math.radians(self.values["manual.max_turn"]))

    def manual_active(self, now: float) -> bool:
        return self.mission == "MANUAL" and self.manual_in is not None and now - self.t_manual <= MANUAL_TIMEOUT

    def motors_active(self, now: float) -> bool:
        """The motor test's stick is held (its dead man) now."""
        return self.mission == "MOTORS" and self.manual_in is not None and now - self.t_manual <= MANUAL_TIMEOUT

    # -- what the page shows ------------------------------------------------------------------------------------
    def schema(self) -> dict:
        return dict(version=VERSION, missions=list(MISSIONS), features=list(FEATURES),
                    workspaces=[dict(id=k, label=lbl) for k, lbl in WORKSPACES],
                    settings=[s.describe(self.values[s.key]) for s in SETTINGS],
                    places={k: v for k, v in sorted(self.places.items())},
                    routes={k: v for k, v in sorted(self.routes.items())}, map=self.map_name,
                    zones={k: v for k, v in sorted(self.zones.items())},
                    rooms={k: v for k, v in sorted(self.rooms.items())},
                    edges={k: v for k, v in sorted(self.edges.items())},
                    slow={k: v for k, v in sorted(self.slow_zones.items())},
                    programs={k: v for k, v in sorted(self.programs.items())}, player=self.throws.player,
                    wheels=[dict(name=WHEEL_NAMES[i], short=WHEEL_SHORT[i], can=WHEEL_CAN[i]) for i in range(N_WHEELS)],
                    ai=dict(verbs=list(AI_VERBS), poses=list(ARM_POSES), shapes=list(FIND_SHAPES),
                            human_hold_s=HUMAN_HOLD, lease_ttl_s=list(AI_TTL),
                            firmware={k: dict(max_speed=v[0], max_turn_deg_s=round(math.degrees(v[1]), 1))
                                      for k, v in FW_LIMITS.items()}))

    def summary(self) -> dict:
        g = None if self.goal is None else {k: self.goal[k] for k in ("x", "y", "yaw", "name")}
        e = self.explore
        p = self.patrol
        strip = self.prog.update(
            self.now, self.mission, self.task, self.progress, tidy=(self.arm or {}).get("tidy"),
            fun=getattr(self, "fun", None), explore=None if e is None else dict(phase=e["phase"], info=e["info"]),
            patrol=None if p is None else dict(i=p["i"], n=len(p["points"]), lap=p["lap"], laps=p["laps"]),
            arm_text=self.arm_said,
            elapsed_s=None if self.act is None else self.wall_time() - self.act["t0"])
        return dict(mission=self.mission, task=self.task, progress=self.progress, goal=g, robot_mode=self.robot_mode,
                    strip=strip,
                    kid=bool(self.robot_kid), speed=self.speed_status(), can=self.diags[-1] if self.diags else None,
                    traction=self.traction if self.now - self.t_traction < 2.0 else None, caps=dict(self.caps, arm=self._arm_up()), version=VERSION,
                    arm_wake=dict(sleeps=self.arm_sleeps, woken=self.arm_woken, awake=self.arm_awake_want(),
                                  nav_paused=self.nav_pause_want()),
                    control=self.control(self.now), cap=self.speed_cap(), activity_n=self.activity_n,
                    slam=dict(self.slam), nav=self.nav_info, navhost=dict(self.navhost), stuck=self.stuck,
                    lost=self.lost is not None,
                    hosts=list(self.hosts.values()),
                    doors={k: dict(state=(self.door_states.get(k) or {}).get("state", "unknown"),
                                   open=(self.door_states.get(k) or {}).get("open"),
                                   confidence=(self.door_states.get(k) or {}).get("confidence"),
                                   age=(self.door_states.get(k) or {}).get("age"), hinge=d["hinge"], shut=d["shut"],
                                   no_go=k in self.shut_doors) for k, d in self.map_doors.items()},
                    floor=None if self.t_floor == -math.inf and not self.caps.get("arm")
                    else dict(blind=self.floor_blind(self.now), **({} if self.now - self.t_floor > FLOOR_STALE else dict(
                        cells=(self.floor or {}).get("cells"), limit=(self.floor or {}).get("speed_limit"),
                        why=(self.floor or {}).get("why")))),
                    explore=None if e is None else dict(phase=e["phase"], start=e["start"], info=e["info"],
                                                         failed=e["blacklist"], blocks=self.blocks),
                    patrol=None if p is None else dict(route=p["route"], i=p["i"], n=len(p["points"]),
                                                       lap=p["lap"], laps=p["laps"]),
                    thrower=dict(self.thrower, fire_tilt_max=launch_limits()[0] - launch_limits()[1])
                    if self.mission == "THROWER" else None,
                    motors=dict(wheels=list(self.motors["wheels"]), max_speed=self.values["motors.max_speed"],
                                active=self.motors_active(self.now), missing=self.wheels_missing(),
                                ramp=self.motors_ramp(),
                                profile=None if self.motors.get("profile") is None else dict(
                                    name=self.motors["profile"]["name"], t=round(self.motors["profile"]["t"], 2),
                                    total=round(self.motors["profile"]["total"], 2)))
                    if self.mission == "MOTORS" else None,
                    follow=None if self.follower is None else dict(
                        mode=self.follower.mode, phase=self.follower.phase, text=self.follower.text(),
                        tags=self.follower.tags, person=self._person_rel()),
                    program=None if self.runner is None else dict(name=self.runner.name, i=self.runner.i,
                                                                  n=len(self.runner.steps), label=self.runner.label()),
                    calib=None if self.calib_run is None else dict(proc=self.calib_run.proc, phase=self.calib_run.phase,
                                                                   text=self.calib_run.text()),
                    slow=None if self.slow is None else dict(speed=self.slow[0], edge=self.slow[1]),
                    player=self.throws.player, localization=self.loc_health_now(),
                    arm=self._arm_summary(), ai=self.ai_summary(),
                    goalie=None if self.goalie is None else dict(self.goalie.summary(),
                                                                  ball=self.now - self.t_ball < 0.5),
                    fun=None if self.fun is None else {k: v for k, v in self.fun.items()
                                                       if k in ("kind", "phase", "what", "text", "i", "camera", "oid",
                                                                "cand")},
                    objects=self.objects_summary(),
                    dance=None if self.dance is None else dict(routine=self.dance.routine, bpm=self.dance.bpm),
                    emotion=dict(tempo=round(self.tempo(), 3),
                                 gesture=None if self.gesture is None else self.gesture.name))

    @staticmethod
    def mode_of(mission: str) -> str:
        return MODE_OF[mission]

    def _arm_summary(self):
        if not self._arm_up():
            return None
        s = self.arm
        out = {k: s.get(k) for k in ("torque", "source", "ok", "joints", "names", "loads", "temps", "volts", "out",
                                     "tidy", "tidy_on", "wrist_cam", "external", "strained", "force", "load_model",
                                     "reflexes", "reflex", "reflex_active", "current", "servo_notes", "cal",
                                     "cal_last", "manual", "estop", "fixed_base", "missing")}
        f = s.get("found")                                # the last find, for the Arm page's objects
        if isinstance(f, dict):
            out["found"] = {k: f.get(k) for k in ("id", "t", "error", "hint", "query")}
            out["found"]["candidates"] = [
                {k: c.get(k) for k in ("id", "x", "y", "range_m", "size_mm", "score", "status", "box")}
                | dict(color=(c.get("color") or {}).get("name"), shape=(c.get("shape") or {}).get("class"))
                for c in f.get("candidates") or []]
        return out

    def on_arm_scene(self, s: dict, now: float):
        """omni_arm's /arm/scene (once per request: the depth as points, the find's objects as boxes)."""
        self.arm_scene, self.t_arm_scene = s, now

    # -- localization health (design.md 10: omni_slam's /localization/health) ----------------------------------------
    def on_loc_health(self, h: dict, now: float):
        prev = (self.loc_health or {}).get("level")
        self.loc_health, self.t_loc_health = h, now
        # not while a loaded map waits for the operator's position: it can't match yet, and saying LOST then is noise
        if prev is not None and h.get("level") != prev and not self.slam.get("await_pose"):
            why = "; ".join(h.get("reasons") or []) or "fixes agree again"
            self.event("warn" if h.get("level") in ("POOR", "LOST") else "info",
                       f"Localization {h.get('level')}: {why}")

    # -- doors and getting lost (Nov 28: omni_slam's loc_monitor) -------------------------------------------------
    def on_doors(self, d: dict, now: float):
        """/doors/state: each door's state; the shut set changing redraws the keepout mask (tick)."""
        if d.get("map") not in (None, self.map_name):
            return
        self.door_states, self.t_doors = d.get("doors") or {}, now
        shut = shut_names(self.door_states, doors=self.map_doors) & set(self.map_doors)
        if shut != self.shut_doors:
            for k in sorted(shut - self.shut_doors):
                ajar = (self.door_states.get(k) or {}).get("state") == "ajar"
                self.event("info", f"The {k} door is {'only ajar, too narrow' if ajar else 'shut'}: the robot won't go "
                                   "through it")
            for k in sorted(self.shut_doors - shut):
                self.event("info", f"The {k} door is open again")
            self.shut_doors = shut
            self.doors_dirty = True

    def doors_blocking(self, x: float, y: float) -> list:
        """The shut doors that keep the robot from (x, y) on the saved map ([] if none, or no map / pose)."""
        if not self.shut_doors or self.pose is None or self.pose[0] != "map" or self.grid_source is None:
            return []
        g = self.grid_source()
        if g is None:
            return []
        return blocking_doors(g, (self.pose[1], self.pose[2]), (x, y), self.map_doors, self.shut_doors)

    def door_reason(self, names: list) -> str:
        def one(k):
            age = (self.door_states.get(k) or {}).get("age")
            return f"the {k} door" + (f" (seen shut {age / 60:.0f} min ago)" if age and age >= 90 else "")
        return "behind " + (" and ".join(one(k) for k in names) if len(names) <= 2 else
                            f"{len(names)} shut doors ({', '.join(names)})") + ", which is shut"

    def _lost_tick(self, now: float):
        """Fernando (Nov 28): lost, the robot stops, relocalizes and goes on. A Go To or Patrol with a goal out when
        the health says LOST is paused (its goal cancelled, kept here); OK or DEGRADED again resends it; no fix within
        LOST_GIVE_UP: IDLE, asking a person to set its position. None: not paused (the tick goes on as usual)."""
        h = self.loc_health_now()
        level = (h or {}).get("level")
        if self.lost is None:
            if level == "LOST" and self.mission in ("GOTO", "PATROL") and self.goal is not None and not self.homing:
                self.lost = dict(t0=now, goal=dict(self.goal), mission=self.mission)
                self.goal = None                           # its cancel's outcome is ignored
                self.task = "Lost: stopped to find where I am"
                self.event("warn", "I'm lost: stopping to find where I am on the map")
                return [("nav_cancel",)]
            return None
        if self.mission != self.lost["mission"]:           # stopped or replaced by a person meanwhile
            self.lost = None
            return None
        if level in ("OK", "DEGRADED"):
            g, self.lost = self.lost["goal"], None
            self.event("info", "Found where I am again: going on")
            name = g["name"] or f"({g['x']:.1f}, {g['y']:.1f})"
            self.task = f"Going to {name}"
            return self._nav_goal(g["x"], g["y"], g["yaw"], g["name"], self.values["goto.turn"])
        if now - self.lost["t0"] > LOST_GIVE_UP:
            self.lost = None
            why = "; ".join((h or {}).get("reasons") or []) or "no relocalization"
            return list(self._enter("IDLE", f"Lost: I can't tell where I am ({why}). Set my position on the Map page, "
                                            "then start again", "error").effects)
        self.task = "Lost: relocalizing" + (f" ({h.get('relocalize')})" if h and h.get("relocalize") not in
                                            (None, "searching") else "")
        return []

    def loc_health_now(self):
        h = getattr(self, "loc_health", None)
        if h is None or self.now - getattr(self, "t_loc_health", -1e9) > 2.0:
            return None                                       # stale: nobody is assessing (no omni_slam running)
        return h


def load_json(path) -> dict:
    try:
        with open(path) as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def save_json(path, obj):
    """Atomic: a crash mid-write leaves the old file."""
    d = os.path.dirname(os.path.abspath(path))
    os.makedirs(d, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=d, suffix=".tmp")
    with os.fdopen(fd, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True)
    os.replace(tmp, path)
