"""The drive wheels' corners and CAN ids, and the fault stop's cause in words (Dec 1). Run from the repo root:
    & $py -m pytest -q ros/src/omni_console/test/test_wheels.py
"""

import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console import status as st                                      # noqa: E402
from omni_console.console_defs import WHEEL_CAN, wheel_label                # noqa: E402
from omni_console.missions import Console                                  # noqa: E402

FW = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "firmware", "lib", "omni_fw", "fw_params_arm.h")


def test_the_consoles_can_ids_are_the_firmwares():
    ids = re.search(r"DM_IDS\[4\] = \{([^}]*)\}", open(FW).read()).group(1)
    assert tuple(int(x) for x in ids.split(",")) == WHEEL_CAN
    assert wheel_label(1) == "rear-left (CAN 3)" and wheel_label(3) == "front-right (CAN 2)"


def mcu(**kw):
    m = dict(mode="AUTO", profile="adult", faults=[], v_bus=24.0, dm_err=[1, 1, 1, 1], fly_rpm=[0, 0], tilt=0.0,
             ball_held=False, drive_mode=1)
    m.update(kw)
    return st.mcu_summary(m, kw.pop("age", 0.01) if "age" in kw else 0.01)


def test_a_fault_stop_says_which_motor_and_why():
    c = Console()
    c.on_robot_mode("TELEOP adult")
    c.command("mission", {"name": "MANUAL"})
    c.on_mcu(mcu())
    c.pop_events()
    c.on_mcu(mcu(mode="DISARMED", faults=["MOTOR_ERR", "FAULT_STOP"], dm_err=[1, 1, 1, 10]))
    ev = [e[1] for e in c.pop_events()]
    assert len([e for e in ev if "front-right (CAN 2) motor reported over-current" in e]) == 1, ev   # said once
    assert c.mission == "IDLE"
    assert "the pack was under 21 V" in st.stop_cause(mcu(faults=["LOW_BATT", "FAULT_STOP"], v_bus=20.8), wheel_label)
    assert "didn't name" in st.stop_cause(mcu(faults=["FAULT_STOP"]), wheel_label)      # an older firmware


def test_a_restarted_mcu_says_so_and_why_the_link_dropped():
    c = Console()
    c.on_robot_mode("TELEOP adult")
    c.on_mcu(mcu())
    c.on_link(dict(connected=False, last_error="the MCU's USB device disappeared (it reset, ...): No such device",
                   mcu_restarts=0))
    c.on_mcu(st.mcu_summary(dict(mode="AUTO", profile="adult", faults=[], v_bus=24.0, dm_err=[1] * 4, fly_rpm=[0, 0],
                                 tilt=0.0, ball_held=False, drive_mode=1), 2.0))
    c.on_link(dict(connected=True, last_error="x", mcu_restarts=1))
    c.on_mcu(mcu())
    c.on_mcu(mcu(faults=["IMU_SILENT"]))
    ev = c.pop_events()
    text = " | ".join(e[1] for e in ev)
    assert "USB device disappeared" in text and "it restarted (1 restart" in text
    assert [e for e in ev if e[1].startswith("IMU_SILENT")][0][0] == "info"      # expected after a restart


def diag(**kw):
    d = dict(rx_frames=[50, 50, 50, 50], max_gap_ms=[2, 2, 2, 2], gap_now_ms=[1, 1, 1, 1], silent_events=[0] * 4,
             can_err_ticks=[0] * 6, tec=0, rec=0, fltconf=0, bus_off=0, rx_overrun=0, tx_full=0, rx_other=0,
             rx_total=1000, tick_max_us=1100, cmd_age_ms=4)
    d.update(kw)
    return d


def test_a_fault_stop_says_what_the_can_bus_and_the_other_motors_did():
    c = Console()
    c.on_robot_mode("TELEOP adult")
    c.command("mission", {"name": "MANUAL"})
    c.on_mcu(mcu())
    for _ in range(9):
        c.on_diag(diag())
    c.on_diag(diag(rx_frames=[50, 50, 50, 21], max_gap_ms=[2, 2, 2, 62], can_err_ticks=[12, 0, 0, 3, 0, 0],
                   fltconf=1, tec=131))
    c.pop_events()
    c.on_mcu(mcu(mode="DISARMED", faults=["MOTOR_SILENT", "FAULT_STOP"], dm_err=[1, 1, 1, 255]))
    text = " | ".join(e[1] for e in c.pop_events())
    assert "the front-right (CAN 2) motor went quiet for 62 ms" in text
    assert "the others kept answering (front-left (CAN 1) 500/s" in text
    assert "12 bit-0, 3 CRC" in text and "error passive" in text and "TX 131" in text
    assert "heard the robot computer 4 ms before" in text
    assert st.can_context([], wheel_label) == ""                       # firmware before protocol 11
    assert c.summary()["can"]["max_gap_ms"][3] == 62
