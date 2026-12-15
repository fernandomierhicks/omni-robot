"""The mission strip (Dec 14, Fernando: "a milestone based progress bar ... each mission has slightly different
milestones ... indicate if it loops back"; mockup https://claude.ai/artifact/247An4DW8uScdLydPSyrSf). It replaced the band's
Control and Task chips: who drives, the mission, its steps (done / now / retry / next / fail), the loop back (Tidy after
every toy, Tower after every block, Message after every room, Patrol after every lap), what it is doing in words, a
count and the time it has run. Its ending stays on the strip until the page dismisses it or something new starts.

ROS-free: missions.Console feeds it on every status (summary()) and when an activity closes (_act_close). The steps come
from what each mission already reports: the arm's tidy state (omni_arm pick.py, read only: TidyTask.status()), a fun
mission's phase (console_fun.py), Explore's phase, Patrol's point.

The feed is the mission pages' "what happened" in words: the arm's own tidy events (say(), from on_arm_state), each
step a mission without the arm reaches, the start and the ending. It rides on the status only when it changed (and once
a second), since the status goes out at 10 Hz."""

from __future__ import annotations

# each mission's steps, in order: (id, label). A mission not here shows no steps (a fraction bar where it has one).
STEPS = {
    "TIDY": (("search", "Search"), ("drive", "Drive"), ("look", "Look"), ("pick", "Pick"), ("bin", "Bin")),
    "TOWER": (("search", "Search"), ("drive", "Drive"), ("pick", "Pick"), ("place", "Place")),
    "FETCH": (("find", "Find"), ("drive", "Drive"), ("pick", "Pick"), ("carry", "Carry"), ("place", "Put down"),
              ("say", "Give")),
    "OBJECT": (("drive", "Drive"), ("find", "Find"), ("pick", "Pick"), ("bin", "Bin")),
    "MESSAGE": (("go", "Room"), ("look", "Look"), ("approach", "Go over"), ("say", "Say")),
    "EXPLORE": (("wait", "Start"), ("explore", "Explore"), ("home", "Home")),
}
LOOPS = ("TIDY", "TOWER", "MESSAGE", "PATROL")
NAMES = {"GOTO": "Go To", "MANUAL": "Ready", "IDLE": "Motors off", "THROWER": "Thrower test", "MOTORS": "Motor test",
         "OBJECT": "Pick"}
PAGES = {"OBJECT": "objects", "MANUAL": "manual", "IDLE": "home", "MOTORS": "motors"}

# the arm's tidy state (pick.py) -> the step it belongs to; STOW, IDLE and DONE keep the step before them (stowing
# after the bin is the bin's, after a missed grasp the pick's retry, at the start the search's)
ARM_STEP = {"LOOK": "search", "CHECK": "search", "TURN": "search", "GO": "search",
            "APPROACH": "drive", "CREEP": "drive",
            "HOVER": "look", "REFINE": "look",
            "DESCEND": "pick", "CLOSE": "pick", "HELD_LOOK": "pick", "LIFT": "pick",
            "TO_BIN": "bin", "RELEASE": "bin", "CARRY": "carry",
            "P_CHECK": "place", "P_HOVER": "place", "P_APPROACH": "place", "P_CREEP": "place", "P_DESCEND": "place",
            "P_OPEN": "place", "P_RISE": "place"}
# a fun mission's phase (console_fun.py, console_objects.py) -> its step
FUN_STEP = {"find": "find", "turn": "find", "approach": "drive", "pick": "pick", "deliver": "carry",
            "look_person": "carry", "place": "place", "say": "say", "look": "look", "go": "go"}
# a mission whose steps the arm's own tidy runs: its tidy states map straight onto them
ARM_DRIVEN = ("TIDY", "TOWER")
LIT_S = 4.0          # the loop arrow stays lit this long after the mission loops back
KEEP_FAILED_S = 600.0  # an ending stays on the strip this long at most (done ones: KEEP_DONE_S)
KEEP_DONE_S = 60.0
FEED_N = 40          # the feed keeps this many lines (newest last); the page shows them newest first
FEED_EVERY = 10      # the feed rides on every status where it changed, else on every FEED_EVERY-th (the 10 Hz status)
# the arm's own words -> how the page colours the line: ok (green), warn (orange), else info (blue)
_OK = ("in the bin", "put down", "holding object", " high (top", "blocks high", "picked")
_WARN = ("giving up", "can't", "too big", "not there", "no grasp", "no clear path", "no reach", "askew", "try ",
         "down again", "nothing raised", "stopping", "isn't there")


def kind_of(text: str) -> str:
    t = text.lower()
    if any(w in t for w in _WARN):
        return "warn"
    if any(w in t for w in _OK):
        return "ok"
    return "info"


def _name(m: str) -> str:
    return NAMES.get(m, m.title())


class Progress:
    """One robot's mission strip: steps, loop count and ending, from the mission's own reports."""

    def __init__(self):
        self.mission = ""
        self.step = ""             # the current step's id
        self.retry = False         # the current step is a second (or later) try
        self.laps = 0              # how often it has looped back
        self.lit_until = -1.0
        self.last: dict | None = None     # the last view (an ending snapshots it)
        self.ended: dict | None = None    # the last activity's ending, shown while nothing runs
        self.t0 = 0.0              # the mission's start (the Console's clock): the feed's times count from it
        self.feed: list[list] = []  # what happened, in words: [s since the start, kind, text]
        self.feed_v = 0            # bumped on every new line
        self._sent_v = -1
        self._calls = 0

    # -- the feed (the page's "what happened") -------------------------------------------------------------------------
    def _switch(self, now: float, mission: str, task: str):
        self.mission, self.step, self.retry, self.laps, self.lit_until = mission, "", False, 0, -1.0
        if mission not in ("IDLE", "MANUAL"):
            self.ended = None                    # something new started: the old ending goes
            self.t0, self.feed = now, []
            self.feed_v += 1
            self.say(now, f"Started {_name(mission)}" + (f": {task}" if task else ""), "info")

    def say(self, now: float, text: str, kind: str | None = None, mission: str | None = None):
        """A line for the running mission's feed (the arm's tidy events, the mission's steps, its ending). mission: the
        Console's now, when it may have changed since the last status (an arm event can come first)."""
        if mission is not None and mission != self.mission:
            self._switch(now, mission, "")
        text = str(text).strip()
        if not text or self.mission in ("", "IDLE", "MANUAL") and self.ended is None:
            return
        if self.feed and self.feed[-1][2] == text:
            return
        self.feed.append([round(max(0.0, now - self.t0), 1), kind or kind_of(text), text])
        del self.feed[:-FEED_N]
        self.feed_v += 1

    # -- the model ----------------------------------------------------------------------------------------------------
    def _arm_step(self, tidy: dict, steps: tuple) -> tuple[str, bool]:
        st = str(tidy.get("state") or "")
        ids = [s[0] for s in steps]
        s = ARM_STEP.get(st)
        if s is not None and s not in ids:          # Tower: no close look (it is the pick's), no bin (the place)
            s = {"look": "pick", "bin": "place", "carry": "place"}.get(s, s)
        if s is None:                                # STOW / IDLE / DONE: the step before it
            s = self.step if self.step in ids else ids[0]
        retry = int(tidy.get("tries") or 0) > 0 and s in ("drive", "look", "pick")
        return s, retry

    def _fun_step(self, fun: dict, steps: tuple) -> str:
        ids = [s[0] for s in steps]
        s = FUN_STEP.get(str(fun.get("phase") or ""), "")
        return s if s in ids else (self.step if self.step in ids else ids[0])

    def update(self, now: float, mission: str, task: str, frac: float | None = None, *, tidy: dict | None = None,
               fun: dict | None = None, explore: dict | None = None, patrol: dict | None = None,
               arm_text: str = "", elapsed_s: float | None = None) -> dict:
        """The strip now. mission: the Console's; task: its words; frac: its 0..1 progress where it has one."""
        if mission != self.mission:
            self._switch(now, mission, task)
        steps = STEPS.get(mission, ())
        loop = None
        count = ""
        words = task
        if mission == "PATROL" and patrol:
            n = int(patrol.get("n") or 0)
            steps = tuple((f"p{i}", f"{i + 1}") for i in range(min(n, 8)))
            step = f"p{min(int(patrol.get('i') or 0), 7)}"
            lap = int(patrol.get("lap") or 0)
            if lap > self.laps:
                self.lit_until = now + LIT_S
            self.laps = lap
            if step != self.step and self.step:
                self.say(now, f"On to point {int(patrol.get('i') or 0) + 1}" + (f" (lap {lap + 1})" if lap else ""), "info")
            self.step, self.retry = step, False
            count = f"lap {lap + 1}" + (f" of {patrol['laps']}" if patrol.get("laps") else "")
        elif steps:
            ids = [s[0] for s in steps]
            if mission in ARM_DRIVEN and tidy:
                step, retry = self._arm_step(tidy, steps)
                done = int(tidy.get("picked") or 0) + int(tidy.get("failed") or 0) + int(tidy.get("skipped") or 0)
                if mission == "TOWER" and tidy.get("tower"):
                    done = int(tidy["tower"].get("n") or 0)
                if done > self.laps:
                    self.lit_until = now + LIT_S
                self.laps = max(self.laps, done)
                if mission == "TIDY":
                    count = f"{int(tidy.get('picked') or 0)} in bin"
                elif tidy.get("tower"):
                    count = f"{int(tidy['tower'].get('n') or 0)} high"
            elif mission == "EXPLORE" and explore:
                step, retry = (explore.get("phase") if explore.get("phase") in ids else ids[0]), False
                info = explore.get("info") or {}
                if info.get("known_m2") is not None:
                    count = f"{float(info['known_m2']):.0f} m²"
            elif fun:
                step, retry = self._fun_step(fun, steps), False
                if mission in ("FETCH", "OBJECT") and fun.get("phase") == "pick" and tidy:
                    retry = int(tidy.get("tries") or 0) > 0
                if mission == "MESSAGE":
                    rooms = fun.get("rooms") or []
                    i = int(fun.get("i") or 0)
                    if i > self.laps:
                        self.lit_until = now + LIT_S
                    self.laps = max(self.laps, i)
                    if rooms:
                        count = f"room {min(i + 1, len(rooms))} of {len(rooms)}"
            else:
                step, retry = (self.step if self.step in ids else ids[0]), False
            if step != self.step and self.step and mission not in ARM_DRIVEN:
                label = dict(steps).get(step, step)       # the arm's missions say their steps in their own words
                self.say(now, f"{label}: {task}" if task else label, "info")
            self.step, self.retry = step, retry
        if steps:
            k = [s[0] for s in steps].index(self.step) if self.step in [s[0] for s in steps] else 0
            out = [dict(id=i, label=lbl, state="done" if j < k else ("retry" if self.retry else "now") if j == k
                        else "next") for j, (i, lbl) in enumerate(steps)]
        else:
            out = []
        if mission in LOOPS:
            loop = dict(n=self.laps, lit=now < self.lit_until)
        if mission in ARM_DRIVEN + ("FETCH", "OBJECT") and arm_text:
            words = arm_text                            # the arm says what it is doing, in its own words
        self.last = dict(mission=mission, name=_name(mission), page=PAGES.get(mission, mission.lower()), steps=out,
                         loop=loop, now=words, count=count, frac=None if frac is None else round(float(frac), 3),
                         elapsed_s=None if elapsed_s is None else round(max(0.0, elapsed_s), 1))
        self._calls += 1
        extra = {}
        if self.feed_v != self._sent_v or self._calls % FEED_EVERY == 0:
            extra = dict(feed=list(self.feed), feed_v=self.feed_v)     # the page keeps the last feed it was sent
            self._sent_v = self.feed_v
        if mission in ("IDLE", "MANUAL") and self.ended is not None:
            e = self.ended
            age = now - e["t"]
            if age > (KEEP_FAILED_S if e["state"] == "failed" else KEEP_DONE_S):
                self.ended = None
            else:
                return dict(e["view"], ended=dict(state=e["state"], text=e["text"], age_s=round(age, 1), key=e["key"]),
                            **extra)
        return dict(self.last, ended=None, **extra)

    def end(self, now: float, state: str, text: str):
        """An activity closed (done | failed | stopped | replaced): its strip, frozen, with how it ended. A step that
        failed shows red; done marks every step done."""
        if self.last is None or self.last["mission"] in ("IDLE", "MANUAL") or state == "replaced":
            return
        v = dict(self.last)
        steps = [dict(s) for s in v["steps"]]
        for s in steps:
            if state == "done":
                s["state"] = "done"
            elif s["state"] in ("now", "retry"):
                s["state"] = "fail" if state == "failed" else "next"
        v.update(steps=steps, now=text)
        self.ended = dict(view=v, state=state, text=text, t=now, key=f"{v['mission']}:{now:.1f}")
        word = {"done": "Done", "failed": "Failed", "stopped": "Stopped"}.get(state, state.title())
        self.say(now, f"{word}: {text}" if text else word, {"done": "ok", "failed": "fail"}.get(state, "info"))
