"""Objects (design.md 4.16, proposal): the things the cameras name, for the operator and the AI. ROS-free, a mixin of
missions.Console.

omni_perception's objects_<camera> nodes publish /objects/<camera> (each frame searched, or once a second while idle):
their tracks (id, label, kind person | small | thing, odom x, y, the map's map_x, map_y while localized, size, range,
bearing, in_view) and their status (backend, rates, times, the PC link, every live setting). The node hands each one to
on_objects; summary()["objects"] carries a compact copy per camera for the page and the AI.

  objects_set   a camera's live setting (OBJ_KEYS): a ROS parameter of objects_<camera> (the "param" effect)
  object_act    one of a camera's things, by its track id (the Objects page's right click, the AI's robot_object_act):
     goto       Go To beside it, as the robot sees it now (front, left, right or behind: beside()), facing it; a map goal
     look       turn to face it where the robot stands (a Go To in place)
     follow     a person: Follow, starting on them (the lidar's person nearest where the camera put them)
     pick       a small thing into the bin: the OBJECT mission. Nav2 to PICK_SHORT short of it when it is farther than
                PICK_NEAR; omni_arm's find (any colour, any shape); the find's candidate nearest where the camera puts
                it (PICK_MATCH); omni_arm's tidy for that one alone. The camera's track keeps updating the target while
                it runs.

Every action is a task like the page's own (Go To, Follow, a mission): a person's command, STOP or the RC ends it. The
AI's are its tasks (console_ai): goto / look a goto task, follow a mission task that runs until cancelled or its
deadline, pick a mission task that ends with the OBJECT mission.
"""

from __future__ import annotations

import math
import re

OBJ_CAMS = ("d435", "front", "usb", "vio")        # omni_bringup stack.DETECT_CAMS (the node is objects_<camera>)
OBJ_STALE = 3.0                                   # s without /objects/<camera>: that camera's node isn't running
OBJ_SUMMARY_MAX = 25                              # things per camera in the status (people first, then nearest)
SIDES = ("front", "left", "right", "behind")
ACTIONS = ("goto", "look", "follow", "pick")
ROBOT_RADIUS = 0.24                               # m: Nav2's robot_radius (nav2.yaml)
BESIDE_MARGIN = 0.15                              # m between the robot's edge and the thing's (est)
PICK_NEAR = 1.2                                   # m: a thing farther than this gets a drive closer before the find
PICK_SHORT = 0.6                                  # m short of it the drive stops (the D435 sees the floor 0.3-1.6 m)
PICK_FAR = 2.0                                    # m: without navigation, a thing farther than this can't be picked
PICK_MATCH = 0.35                                 # m between the camera's place and the arm's candidate (est: depth
                                                  # place sigma ~2 cm at 1 m, odom drift over the drive)
FIND_WAIT = 20.0                                  # s for omni_arm's find to answer
# a camera's live settings (objects_node's live parameters): key -> (type, low, high)
OBJ_KEYS = {"models": (str, None, None), "backend": (str, None, None), "rate": (float, 0.2, 30.0),
            "min_score": (float, 0.05, 0.95), "nms_iou": (float, 0.1, 0.95), "allow": (str, None, None),
            "ignore": (str, None, None), "enabled": (bool, None, None), "memory_s": (float, 1.0, 3600.0),
            "person_memory_s": (float, 0.5, 120.0), "miss_frames": (int, 1, 100), "small_h": (float, 0.05, 1.0),
            "small_w": (float, 0.05, 1.0), "view_width": (int, 160, 1920), "view_quality": (int, 10, 100)}
BACKENDS = ("auto", "pc", "robot")
LABELS = re.compile(r"^[A-Za-z0-9 ,._()'&-]{0,800}$")
MODEL_LIST = re.compile(r"^[A-Za-z0-9_.-]+(,[A-Za-z0-9_.-]+){0,3}$")


def beside(obj_xy, size, robot_xy, side: str = "front", robot_radius: float = ROBOT_RADIUS,
           margin: float = BESIDE_MARGIN):
    """The goal (x, y, yaw) beside a thing at obj_xy (its middle) of size (width, depth, height), as the robot at
    robot_xy sees it: front (between the robot and it), left or right (as the robot looks at it), behind (past it).
    The goal stands clear of the thing by the robot's radius and margin, facing the thing. Same frame in and out."""
    if side not in SIDES:
        raise ValueError(f"side: one of {', '.join(SIDES)}")
    ux, uy = obj_xy[0] - robot_xy[0], obj_xy[1] - robot_xy[1]
    n = math.hypot(ux, uy)
    if n < 1e-6:
        ux, uy, n = 1.0, 0.0, 1.0
    ux, uy = ux / n, uy / n
    size = list(size or ()) + [0.1, 0.1]
    half_across = max(0.05, 0.5 * float(size[0]))
    half_along = max(0.05, 0.5 * float(size[1]))
    if side == "front":
        dx, dy, half = -ux, -uy, half_along
    elif side == "behind":
        dx, dy, half = ux, uy, half_along
    elif side == "left":
        dx, dy, half = -uy, ux, half_across
    else:
        dx, dy, half = uy, -ux, half_across
    r = half + robot_radius + margin
    gx, gy = obj_xy[0] + dx * r, obj_xy[1] + dy * r
    return gx, gy, math.atan2(obj_xy[1] - gy, obj_xy[0] - gx)


def coerce(key: str, value):
    """A camera setting's value as its parameter's type, or ValueError."""
    if key not in OBJ_KEYS:
        raise ValueError(f"key: one of {', '.join(OBJ_KEYS)}")
    kind, lo, hi = OBJ_KEYS[key]
    if kind is bool:
        return value if isinstance(value, bool) else str(value).strip().lower() in ("1", "true", "yes", "on")
    if kind is str:
        v = str(value).strip()
        if key == "backend" and v not in BACKENDS:
            raise ValueError(f"backend: one of {', '.join(BACKENDS)}")
        if key == "models" and not MODEL_LIST.match(v.replace(" ", "")):
            raise ValueError("models: one to four model names, comma-separated (ros/tools/detect/export_models.py)")
        if key == "models":
            v = v.replace(" ", "")
        if key in ("allow", "ignore") and not LABELS.match(v):
            raise ValueError(f"{key}: labels, comma-separated")
        return v
    v = kind(float(value))
    if not math.isfinite(v) or v < lo or v > hi:
        raise ValueError(f"{key}: {lo:g} to {hi:g}")
    return v


class ObjectsMixin:
    def _objects_init(self):
        self.objects = {}                   # camera -> (its latest /objects message, when)

    # -- inputs -----------------------------------------------------------------------------------------------------
    def on_objects(self, cam: str, m: dict, now: float):
        """/objects/<camera> from objects_<camera>."""
        if not isinstance(m, dict):
            return
        self.objects[cam] = (m, now)
        f = self.fun
        if f is not None and f.get("kind") == "object" and f["camera"] == cam:
            o = next((o for o in m.get("objects") or [] if o.get("id") == f["oid"]), None)
            if o is not None:                 # the camera still sees it: its newest place
                f["obj"] = o

    def _objects_live(self, cam: str):
        got = self.objects.get(cam)
        return got[0] if got is not None and self.now - got[1] < OBJ_STALE else None

    def objects_summary(self) -> dict | None:
        """Per camera: its status and its things (compact), for the status (the page, the AI); None with no camera."""
        out = {}
        for cam, (m, t) in sorted(self.objects.items()):
            st = m.get("status") or {}
            objs = [{k: o.get(k) for k in ("id", "label", "kind", "score", "alts", "x", "y", "map_x", "map_y", "size",
                                           "range", "bearing_deg", "in_view", "seen_s", "how", "sigma")}
                    for o in (m.get("objects") or [])[:OBJ_SUMMARY_MAX]]
            out[cam] = dict(age_s=round(self.now - t, 1), up=self.now - t < OBJ_STALE, idle=m.get("idle"),
                            frame=m.get("frame"), objects=objs, n=len(m.get("objects") or []), status=st)
        return out or None

    # -- the verbs ----------------------------------------------------------------------------------------------------
    def _objects_set(self, a: dict):
        from omni_console.console_defs import Reply
        cam = str(a.get("camera", ""))
        if cam not in OBJ_CAMS:
            return Reply(False, f"camera: one of {', '.join(OBJ_CAMS)}")
        if cam not in self.objects:
            return Reply(False, f"No objects node for the {cam} camera is running (detect:=...)")
        key = str(a.get("key", ""))
        try:
            v = coerce(key, a.get("value"))
        except ValueError as e:
            return Reply(False, str(e))
        self.event("info", f"Objects ({cam}): {key} = {v}")
        return Reply(True, f"{cam}: {key} = {v}", None, (("param", f"objects_{cam}", key, v),))

    def _object_find(self, a: dict):
        """(camera, the thing's dict) for args camera, id; or (None, the refusal's text)."""
        cam = str(a.get("camera") or "")
        if not cam:                                       # the only camera with things, if only one runs
            live = [c for c in self.objects if self._objects_live(c) is not None]
            cam = live[0] if len(live) == 1 else ""
            if not cam:
                return None, "camera: which camera's thing (" + (", ".join(sorted(self.objects)) or "none running") + ")"
        m = self._objects_live(cam)
        if m is None:
            return None, f"The {cam} camera's objects node isn't running (or is silent)"
        oid = int(a["id"])
        o = next((o for o in m.get("objects") or [] if o.get("id") == oid), None)
        if o is None:
            ids = ", ".join(f"{x['id']} {x['label']}" for x in (m.get("objects") or [])[:12])
            return None, f"No thing {oid} on the {cam} camera now (it may have gone out of memory). Seen: {ids or 'none'}"
        return cam, o

    def _object_act(self, a: dict):
        from omni_console.console_defs import Reply
        action = str(a.get("action", ""))
        if action not in ACTIONS:
            return self._err("bad_request", f"action: one of {', '.join(ACTIONS)}")
        ai = bool(a.get("ai"))
        if ai:
            dup = self._ai_dup(a)
            if dup:
                return dup
            bad = self._ai_gate(a)
            if bad:
                return bad
        cam, o = self._object_find(a)
        if cam is None:
            return self._err("not_found", o)
        name = f"{o['label']} {o['id']}"
        if action in ("goto", "look"):
            if o.get("map_x") is None or self.pose is None or self.pose[0] != "map":
                return self._err("not_localized", "Going to a thing needs the robot localized on a map (the thing's "
                                                  "map place comes with it)")
            ox, oy = float(o["map_x"]), float(o["map_y"])
            _, rx, ry, _ = self.pose
            if action == "look":
                x, y, yaw, label = rx, ry, math.atan2(oy - ry, ox - rx), f"facing the {name}"
            else:
                side = str(a.get("side") or "front")
                if side not in SIDES:
                    return self._err("bad_request", f"side: one of {', '.join(SIDES)}")
                x, y, yaw = beside((ox, oy), o.get("size"), (rx, ry), side)
                label = f"{'in front of' if side == 'front' else 'behind' if side == 'behind' else f'the {side} of'} " \
                        f"the {name}"
            if ai:
                r = self._ai_goto(dict(a, x=x, y=y, yaw_deg=math.degrees(yaw), place=""))
                t = self.ai_book.running(("goto",))
                if r.ok and t is not None:
                    t.result["object"] = dict(camera=cam, id=o["id"], label=o["label"], map_x=ox, map_y=oy,
                                              action=action, side=a.get("side") or "front")
                return r
            return self._goto(x, y, yaw, label)
        if action == "follow":
            if o.get("kind") != "person":
                return self._err("bad_request", f"Follow takes a person; the {name} is a {o.get('kind')}")
            if self.odom_pose is None:
                return self._err("no_odometry", "Follow needs the robot's odometry (the MCU link)")
            r = self._follow("follow")
            if not r.ok:
                return r
            if o.get("x") is not None and self.follower is not None:
                self.follower.seed((float(o["x"]), float(o["y"])), self.now)
            self.task = f"Following the {name}"
            if ai:
                t = self._ai_new("mission", a, dict(name="follow", camera=cam, id=o["id"]), self._timeout(a, "mission"),
                                 "FOLLOW")
                t.message = self.task
                return Reply(True, self.task, t.public(self.now), r.effects)
            return Reply(True, self.task, None, r.effects)
        # pick
        if o.get("kind") == "person":
            return self._err("bad_request", "Pick takes a thing, not a person")
        if o.get("kind") != "small":
            return self._err("out_of_limits", f"The {name} isn't small enough to pick (its top under the camera's "
                                              f"small_h, narrower than small_w: Objects settings): {o.get('size')}")
        if not self._arm_up():
            return self._err("no_arm", "Pick needs the arm robot (omni_arm's arm_node)")
        if self._arm_out():
            return self._err("arm_out", "The arm is out: stow it first")
        if o.get("x") is None or self.odom_pose is None:
            return self._err("not_found", f"The {name} has no place (no depth or floor under it)")
        rng = math.hypot(float(o["x"]) - self.odom_pose[0], float(o["y"]) - self.odom_pose[1])
        nav = self.caps["nav"] and self.pose is not None and self.pose[0] == "map" and o.get("map_x") is not None
        if rng > PICK_FAR and not nav:
            return self._err("not_localized", f"The {name} is {rng:.1f} m away: driving up to it needs navigation and a "
                                              f"map (or drive within {PICK_FAR:g} m first)")
        r = self._enter("OBJECT", f"Pick: the {name}", "info")
        self.fun = dict(kind="object", camera=cam, oid=o["id"], obj=o, name=name, what=name, phase="", t_phase=self.now,
                        find_id=None, approached=False, cand=None)
        fx = list(r.effects) + (self._object_approach() if rng > PICK_NEAR and nav else self._object_look())
        if ai:
            t = self._ai_new("mission", a, dict(name="object_pick", camera=cam, id=o["id"]),
                             self._timeout(a, "mission"), "OBJECT")
            t.message = self.task
            if self.act is not None:
                self.act["who"], self.act["task_id"] = "ai", t.id
            return Reply(True, self.task, t.public(self.now), tuple(fx))
        return Reply(True, self.task, None, tuple(fx))

    # -- the pick's phases ---------------------------------------------------------------------------------------------
    def _object_approach(self) -> list:
        f = self.fun
        o = f["obj"]
        x, y, yaw = self._goal_short_of(float(o["map_x"]), float(o["map_y"]), PICK_SHORT)
        f["approached"] = True
        self._phase("approach", f"Pick: driving up to the {f['name']}")
        return self._fun_nav(x, y, yaw, f"the {f['name']}")

    def _object_look(self) -> list:
        f = self.fun
        self.fun_n += 1
        f["find_id"] = f"object-{self.fun_n}"
        self._phase("find", f"Pick: the arm's camera looking for the {f['name']}")
        return self._mode("PICK") + [("arm", dict(verb="find", id=f["find_id"], color=None, shape="any",
                                                   max_range=PICK_FAR))]

    def objects_tick(self, now: float) -> list:
        f = self.fun
        if f["phase"] == "find" and now - f["t_phase"] > FIND_WAIT:
            return self._fun_end(False, f"Pick: the arm's find didn't answer (the {f['name']})")
        return []

    def objects_nav_done(self, ok: bool, why: str) -> list:
        f = self.fun
        if f["phase"] != "approach":
            return []
        if not ok:
            self.event("warn", f"Pick: couldn't drive all the way to the {f['name']} ({why}): looking from here")
        return self._object_look()

    def objects_on_arm(self, s: dict, was) -> list:
        """omni_arm's /arm/state while OBJECT runs: the find's answer, the tidy's end."""
        f = self.fun
        found = s.get("found")
        if f["phase"] == "find" and isinstance(found, dict) and found.get("id") == f["find_id"]:
            o = f["obj"]
            tx, ty = float(o["x"]), float(o["y"])
            cands = sorted(found.get("candidates") or [], key=lambda c: math.hypot(c["x"] - tx, c["y"] - ty))
            near = cands[0] if cands else None
            d = math.hypot(near["x"] - tx, near["y"] - ty) if near else math.inf
            if found.get("error") or d > PICK_MATCH:
                rng = math.hypot(tx - self.odom_pose[0], ty - self.odom_pose[1]) if self.odom_pose else math.inf
                if not f["approached"] and rng > PICK_SHORT + 0.3 and self.caps["nav"] and o.get("map_x") is not None \
                        and self.pose is not None and self.pose[0] == "map":
                    return self._object_approach()          # the arm's camera sees less far: closer, then again
                what = found.get("error") or (f"its nearest is {d:.2f} m from where the camera put it" if near
                                              else "it sees nothing on the floor")
                return self._fun_end(False, f"Pick: the arm's camera doesn't find the {f['name']} ({what})",
                                     [self._say_fx("I can't get a good look at it.", "sad")])
            f["cand"] = dict(id=int(near["id"]), off_m=round(d, 3), range_m=near.get("range_m"))
            self._phase("pick", f"Pick: picking up the {f['name']} ({float(near.get('range_m', 0)):.1f} m away)")
            radius = max(float(self.values["tidy.radius"]), float(near.get("range_m", 1.0)) + 0.5)
            return self._mode("PICK") + [("arm", dict(verb="tidy", only=int(near["id"]), max_objects=1,
                                                      radius=radius))]
        ended = was is not None and was.get("tidy_on") and not s.get("tidy_on")
        if f["phase"] == "pick" and ended:
            t = s.get("tidy") or {}
            out = t.get("outcome") or t.get("reason") or "not picked"
            f["stages"] = dict(t.get("stages") or {})
            if out == "picked" or f["stages"].get("released"):
                # released over the bin is what the robot knows: it has no bin check yet (a ball can bounce out)
                f["in_bin"] = "uncertain"
                return self._fun_end(True, f"Picked up the {f['name']} and dropped it over the bin",
                                     [self._say_fx("Got it.", "happy", "smile")])
            return self._fun_end(False, f"Pick: couldn't pick up the {f['name']} ({out.replace('_', ' ')})")
        if f["phase"] == "pick" and s.get("tidy_on"):
            st = (s.get("tidy") or {}).get("state", "")
            if st:
                self.task = f"Pick: the {f['name']} ({st.lower().replace('_', ' ')})"
        return []
