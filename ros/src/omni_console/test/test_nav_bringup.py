"""nav_bringup: Nav2's bring-up from its lifecycle manager's lines, and when to reset it (Dec 2: the console reset every
bring-up on the Pi, which takes ~60 s, after 30 s)."""

from omni_console.nav_bringup import RETRY_S, STALL_S, NavBringup

C = "\x1b[34m\x1b[1m{}\x1b[0m\x1b[0m"           # the lifecycle manager's colours, as /rosout carries them
NODES = ("controller_server", "smoother_server", "planner_server", "behavior_server", "velocity_smoother",
         "collision_monitor", "bt_navigator")


def test_a_slow_bring_up_is_left_alone_and_counted():
    b = NavBringup(0.0)
    t = 100.0                                    # the console has run a while; the map frame is there
    b.feed(C.format("Starting managed nodes bringup..."), t)
    for i, n in enumerate(NODES):                # the Pi: a step every ~4 s, one of 15 s
        t += 15.0 if i == 1 else 4.0
        b.feed(C.format(f"Configuring {n}"), t)
        assert not b.should_reset(t + 1, True, False, True)
    s = b.state(t + 1, True, False, True)
    assert s["state"] == "starting" and s["done"] == 7 and s["total"] == 14 and "bt_navigator" in s["text"]
    for n in NODES:
        t += 4.0
        b.feed(C.format(f"Activating {n}"), t)
        assert not b.should_reset(t + 2, True, False, True)
    b.feed(C.format("Managed nodes are active"), t + 1)
    assert b.state(t + 2, True, True, True)["state"] == "active"
    assert not b.should_reset(t + 500, True, True, True)          # active: never


def test_a_failed_or_stalled_bring_up_is_reset_once_a_minute_at_most():
    b = NavBringup(0.0)
    b.feed("Failed to bring up all requested nodes. Aborting bringup.", 70.0)
    assert b.state(71.0, True, False, True)["state"] == "failed"
    assert not b.should_reset(71.0, True, False, False)          # the map frame isn't there: no use yet
    assert b.should_reset(71.0, True, False, True)
    b.did_reset(71.0)
    assert not b.should_reset(71.0 + RETRY_S - 1, True, False, True)
    assert b.state(72.0, True, False, True)["state"] == "starting"
    t = 71.0 + max(STALL_S, RETRY_S) + 1                          # said nothing since: stalled
    assert b.state(t, True, False, True)["state"] == "stalled" and b.should_reset(t, True, False, True)


def test_off_and_waiting():
    b = NavBringup(0.0)
    assert b.state(5.0, False, False, True)["state"] == "off"
    assert b.state(5.0, True, False, False)["state"] == "waiting"
    assert not b.should_reset(500.0, False, False, True)
