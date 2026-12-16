"""Nav2 and the height map on the main PC or the robot (Dec 15): nav_host.py (the robot's side), pc_nav.py (the PC's)
and the console's nav_host verb. ROS-free: fake processes and a fake clock.

The rule under test everywhere: the two jobs never run at once (they share every node name)."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console import nav_host as nh  # noqa: E402
from omni_console import pc_nav as pn  # noqa: E402
from omni_console.missions import Console  # noqa: E402


class FakeProc:
    """ChildProc's surface: start / stop(wait) / alive / died / last_line."""

    def __init__(self, *a, **k):
        self.running, self.ended, self.starts, self.stops = False, False, 0, 0

    def start(self):
        self.running, self.ended = True, False
        self.starts += 1
        return True, "started"

    def stop(self, wait=False):
        self.running = False
        self.stops += 1
        return "stopped"

    def alive(self):
        return self.running

    def died(self):
        return self.ended

    def last_line(self):
        return "boom"


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def settle(host):
    """The stop thread finishes (it runs stop(wait=True) on a fake: immediate)."""
    for _ in range(100):
        if not host.stopping:
            return
        time.sleep(0.005)


def make():
    clk, local = Clock(), FakeProc()
    return nh.NavHost(local, depth=True, clock=clk, log=lambda m: None), local, clk


def test_the_robot_starts_its_own_after_listening_for_a_pc():
    h, local, clk = make()
    h.tick(False, None)
    assert not local.alive()                        # boot hold: a PC may still run the job
    clk.t += nh.BOOT_HOLD_S
    h.tick(False, None)
    assert local.alive() and h.in_use() == "robot" and h.request() == {"on": False}


def test_a_pc_still_running_the_job_keeps_the_robot_waiting():
    h, local, clk = make()
    clk.t += nh.BOOT_HOLD_S
    h.tick(True, dict(state="running", seq=3))
    assert not local.alive()                        # never both
    h.tick(True, dict(state="stopping", seq=3))
    assert not local.alive()
    h.tick(True, dict(state="off", seq=3))
    assert local.alive()


def test_to_the_pc_only_once_the_robots_job_has_ended_and_back():
    h, local, clk = make()
    clk.t += nh.BOOT_HOLD_S
    h.tick(True, dict(state="off", seq=None))
    assert local.alive()
    h.want("pc")
    h.tick(True, dict(state="off", seq=None))
    assert h.request() == {"on": False}             # the robot's job is still being stopped: the PC not asked yet
    settle(h)
    h.tick(True, dict(state="off", seq=None))
    req = h.request()
    assert req["on"] and req["seq"] == h.seq and req["depth"] and not local.alive()
    h.tick(True, dict(state="starting", seq=h.seq))
    assert h.in_use() == "none"
    h.tick(True, dict(state="running", seq=h.seq))
    assert h.in_use() == "pc" and h.state()["host"] == "pc"
    h.want("robot")                                  # back: the PC told off first, the robot waits for it to end
    h.tick(True, dict(state="stopping", seq=h.seq))
    assert h.request() == {"on": False} and not local.alive()
    h.tick(True, dict(state="off", seq=h.seq))
    assert local.alive() and h.in_use() == "robot"


def to_pc(h, clk):
    clk.t += nh.BOOT_HOLD_S
    h.tick(True, dict(state="off"))
    h.want("pc")
    h.tick(True, dict(state="off"))
    settle(h)
    h.tick(True, dict(state="off"))
    h.tick(True, dict(state="running", seq=h.seq))
    assert h.in_use() == "pc"


def test_the_pc_going_quiet_brings_it_back_after_the_pcs_own_watchdog():
    h, local, clk = make()
    to_pc(h, clk)
    clk.t += nh.FALLBACK_S - 1
    assert h.tick(False, None) == [] and not local.alive()
    clk.t += 1
    ev = h.tick(False, None)
    assert ev and "went quiet" in ev[0][1] and local.alive() and h.request() == {"on": False}
    assert nh.FALLBACK_S > pn.LOST_ROBOT_S + 5      # the PC has stopped its own by then (ChildProc kills after 5 s)
    h.tick(True, dict(state="running", seq=h.seq))  # the PC back: no automatic return, the operator decides
    assert h.state()["host"] == "robot" and h.request() == {"on": False}


def test_silence_while_the_pc_starts_is_not_a_fallback_but_the_start_limit_is():
    """Dec 16: while the PC's Nav2 came up, the robot heard none of the PC's reports for 19 s+ on a clean link."""
    h, local, clk = make()
    clk.t += nh.BOOT_HOLD_S
    h.tick(True, dict(state="off"))
    h.want("pc")
    h.tick(True, dict(state="off"))
    settle(h)
    h.tick(True, dict(state="off"))
    h.tick(True, dict(state="starting", seq=h.seq))
    clk.t += nh.FALLBACK_S + 5
    assert h.tick(False, None) == [] and h.state()["host"] == "pc" and not local.alive()
    clk.t += nh.PC_START_S
    ev = h.tick(False, None)
    assert ev and "didn't start" in ev[0][1] and local.alive()


def test_a_restarted_console_never_reuses_a_seq():
    """Dec 16: the PC starts only for a new seq; a console restarted mid-session asked with 1 again and was ignored."""
    a, _, _ = make()
    a.want("pc")
    time.sleep(0.003)                                # the restart comes later in wall time
    b, _, _ = make()
    b.want("pc")
    assert b.seq != a.seq and b.seq >= a.seq


def test_a_failed_pc_job_brings_it_back():
    h, local, clk = make()
    to_pc(h, clk)
    ev = h.tick(True, dict(state="failed", seq=h.seq, detail="lost the robot"))
    assert ev and "failed" in ev[0][1] and "lost the robot" in ev[0][1]
    assert local.alive()


def test_a_pc_that_never_starts_gives_up():
    h, local, clk = make()
    clk.t += nh.BOOT_HOLD_S
    h.tick(True, dict(state="off"))
    h.want("pc")
    h.tick(True, dict(state="off"))
    settle(h)
    h.tick(True, dict(state="off"))
    clk.t += nh.PC_START_S
    ev = h.tick(True, dict(state="starting", seq=h.seq))
    assert ev and "didn't start" in ev[0][1]
    assert not local.alive()                        # still starting on the PC: told off, the robot waits for it
    h.tick(True, dict(state="off", seq=h.seq))
    assert local.alive()


def test_the_robots_own_restarts_after_a_crash_not_in_a_loop():
    h, local, clk = make()
    clk.t += nh.BOOT_HOLD_S
    h.tick(False, None)
    local.running, local.ended = False, True
    assert h.tick(False, None) == [] and not local.alive()       # within RESTART_S of the last start
    clk.t += nh.RESTART_S
    ev = h.tick(False, None)
    assert ev and "boom" in ev[0][1] and local.alive()


# -- the PC's side ---------------------------------------------------------------------------------------------------

def make_pc():
    clk, procs = Clock(), []

    def factory(*a, **k):
        p = FakeProc()
        procs.append(p)
        return p
    return pn.PcNav(lambda m: None, "/tmp/test_pc_nav", clock=clk, proc_factory=factory), procs, clk


def wait(cond):
    for _ in range(200):
        if cond():
            return
        time.sleep(0.005)
    raise AssertionError("timed out")


def test_pc_runs_a_job_once_per_seq_and_stops_on_off():
    n, procs, clk = make_pc()
    n.want(dict(on=True, seq=1, depth=True))
    wait(lambda: n.status == "starting")
    assert "depth:=true" in pn.nav_cmd("full", True) and "depth_best_effort:=true" in pn.nav_cmd("full", True)
    n.tick(0.5, active=False)
    assert n.state()["state"] == "starting"
    n.tick(0.5, active=True)
    assert n.state()["state"] == "running" and n.state()["seq"] == 1
    n.want(dict(on=True, seq=1, depth=True))         # the same request again (latched, re-delivered): nothing
    assert sum(p.starts for p in procs) == 1
    n.want(dict(on=False))
    wait(lambda: n.status == "off")
    assert not procs[-1].alive()


def test_pc_stops_itself_when_the_robot_goes_quiet_and_stays_off_for_that_seq():
    n, procs, clk = make_pc()
    n.want(dict(on=True, seq=4, depth=False))
    wait(lambda: n.status == "starting")
    n.tick(0.5, active=True)
    n.tick(pn.LOST_ROBOT_S + 0.5, active=True)
    wait(lambda: n.status == "failed")
    assert "lost the robot" in n.state()["detail"] and not procs[-1].alive()
    n.want(dict(on=True, seq=4, depth=False))         # the robot back, the same old request: stays off
    assert n.status == "failed"
    n.want(dict(on=False))                            # the robot took it back
    assert n.status == "off"
    n.want(dict(on=True, seq=5, depth=False))         # asked again: a new job
    wait(lambda: n.status == "starting")


def test_pc_tolerates_a_longer_silence_while_its_job_starts():
    n, procs, clk = make_pc()
    n.want(dict(on=True, seq=7))
    wait(lambda: n.status == "starting")
    n.tick(pn.LOST_ROBOT_S + 5, active=False)          # starting: a discovery burst, not a lost robot
    assert n.status == "starting"
    n.tick(0.5, active=True)
    assert n.status == "running"
    n.tick(pn.LOST_ROBOT_S + 0.5, active=True)          # running: the short limit
    wait(lambda: n.status == "failed")
    assert pn.LOST_ROBOT_START_S + 5 < nh.PC_START_S       # the PC's has ended before the robot starts its own


def test_pc_job_that_dies_is_failed():
    n, procs, clk = make_pc()
    n.want(dict(on=True, seq=1))
    wait(lambda: n.status == "starting")
    procs[-1].running, procs[-1].ended = False, True
    n.tick(0.5)
    wait(lambda: n.status == "failed")
    assert "boom" in n.state()["detail"]


# -- the console's verb ----------------------------------------------------------------------------------------------

def test_the_verb_needs_a_movable_navigation_and_a_pc():
    c = Console()
    c.on_robot_mode("TELEOP adult")
    assert not c.command("nav_host", {"host": "pc"}).ok           # the sim: the step runs Nav2
    c.navhost["movable"] = True
    r = c.command("nav_host", {"host": "pc"})
    assert not r.ok and "isn't heard from" in r.message
    c.hosts = {"pc/pc": dict(host="pc", role="pc", wifi_warn="the main PC is on 2.4 GHz Wi-Fi")}
    r = c.command("nav_host", {"host": "pc"})
    assert r.ok and ("nav_host", "pc") in r.effects and "2.4 GHz" in r.message
    assert c.command("nav_host", {"host": "pc"}).ok and not c.command("nav_host", {"host": "mars"}).ok
    r = c.command("nav_host", {"host": "robot"})
    assert r.ok and ("nav_host", "robot") in r.effects
    assert c.summary()["navhost"]["host"] == "robot"
