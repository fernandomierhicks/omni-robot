"""Nav2's bring-up as the console sees it (ROS-free; mission_node feeds it): where it has got to, from its lifecycle
manager's own log lines (/rosout, lifecycle_manager_navigation), and when to reset and start it again.

Why (Dec 2, the robot's Pi 4): the console reset Nav2 whenever it wasn't active 30 s after the map frame appeared, to
recover a bring-up that had failed because the map came late. On the loaded Pi a healthy bring-up takes ~60 s
(configure 7 nodes, then activate them; one step took 15 s), so every bring-up was reset just as it finished ("Managed
nodes are active", then at once "Resetting managed nodes...") and Nav2 never went green. Now it resets only a bring-up
that said it failed, or one that has logged nothing for STALL_S, and never more often than RETRY_S.

state(): {state, text, done, total, since}
  off        the lifecycle manager doesn't answer (navigation not running: Robot > System > Navigation)
  starting   configuring / activating its nodes (done of total steps: each node configured, then activated)
  active     every node active: Go To, Patrol and Explore can run
  failed     it said it couldn't bring a node up (the console starts it again once the map frame is there)
  stalled    not active and nothing logged for STALL_S (likewise)
  waiting    not active, the map frame not there yet (Nav2 needs it: load a map, or SLAM is starting)
"""

from __future__ import annotations

import re

STALL_S = 45.0          # s with no lifecycle line and not active: stalled (the Pi's slowest single step seen: 15 s)
RETRY_S = 60.0          # s between two resets at most
NODES = 7               # Nav2's managed nodes here (nav2.yaml lifecycle_manager node_names); more if more are seen
ANSI = re.compile(r"\x1b\[[0-9;]*m")
STEP = re.compile(r"^(Configuring|Activating|Deactivating|Cleaning up) (\S+)")


class NavBringup:
    def __init__(self, now: float, nodes: int = NODES):
        self.nodes = nodes
        self.step, self.t_step = "", now
        self.configured, self.activated = set(), set()
        self.failed = False
        self.t_retry = now                   # no reset sooner than RETRY_S after the console starts
        self.t_active = None
        self.resets = 0
        self.paused = False                  # Dec 14: paused on purpose (the arm awake): no reset, said so

    def set_paused(self, paused: bool, now: float):
        """The console paused Nav2 (the arm woken) or resumed it: a paused Nav2 is never reset; a resumed one gets
        RETRY_S to come back before it counts as stalled."""
        self.paused = paused
        self.t_step = self.t_retry = now

    def feed(self, msg: str, now: float):
        """One lifecycle_manager_navigation log line."""
        text = ANSI.sub("", msg).strip()
        self.t_step = now
        m = STEP.match(text)
        if m:
            verb, node = m.group(1), m.group(2)
            if verb == "Configuring":
                self.configured.add(node)
            elif verb == "Activating":
                self.activated.add(node)
            elif verb in ("Deactivating", "Cleaning up"):
                self.activated.discard(node)
                if verb == "Cleaning up":
                    self.configured.discard(node)
            self.step = f"{verb.lower()} {node}"
        elif "Managed nodes are active" in text:
            self.step, self.failed = "active", False
        elif "Starting managed nodes bringup" in text:
            self.step, self.failed = "starting", False
            self.configured, self.activated = set(), set()
        elif "Resetting managed nodes" in text:
            self.step = "resetting"
        elif "Failed to bring up" in text or "Aborting bringup" in text or text.startswith("Failed to change state"):
            self.step, self.failed = text[:120], True

    def total(self) -> int:
        return 2 * max(self.nodes, len(self.configured))

    def should_reset(self, now: float, up: bool, active: bool, in_map: bool) -> bool:
        """A failed or stalled bring-up, the map frame there, the last reset RETRY_S ago: reset and start it again."""
        if not up or active or not in_map or self.paused or now - self.t_retry < RETRY_S:
            return False
        return self.failed or now - self.t_step > STALL_S

    def did_reset(self, now: float):
        self.t_retry = self.t_step = now
        self.failed, self.step = False, "restarting"
        self.configured, self.activated = set(), set()
        self.resets += 1

    def state(self, now: float, up: bool, active: bool, in_map: bool) -> dict:
        done = len(self.configured) + len(self.activated)
        d = dict(done=min(done, self.total()), total=self.total(), resets=self.resets, step=self.step,
                 since=round(now - self.t_step, 1))
        if not up:
            return dict(d, state="off", text="Navigation (Nav2) isn't running: Robot › System › Navigation, then "
                                             "Restart")
        if active:
            self.t_active = self.t_active or now
            return dict(d, state="active", done=self.total(), text="Nav2 is active: Go To, Patrol and Explore can run")
        self.t_active = None
        if self.paused:
            return dict(d, state="paused", text="Nav2 and SLAM are paused while the arm is awake (Arm page: Sleep arm)")
        if not in_map:
            return dict(d, state="waiting", text="Nav2 waits for the map frame (load a map; SLAM is starting)")
        if self.failed:
            return dict(d, state="failed", text=f"Nav2 couldn't start ({self.step}): starting it again")
        if now - self.t_step > STALL_S:
            return dict(d, state="stalled", text=f"Nav2 has said nothing for {now - self.t_step:.0f} s (last: "
                                                 f"{self.step or 'nothing'}): starting it again")
        return dict(d, state="starting", text=f"Nav2 starting: {self.step or 'waiting for its nodes'}")
