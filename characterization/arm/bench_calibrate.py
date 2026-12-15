"""The bench SO-101's calibration in the robot's convention (so101_calibration.json for arm_driver).

arm_driver reads a joint's angle as (ticks - mid(range_min, range_max)) * 2 pi / 4096, so 0 rad is the middle of the
range in the JSON. The sim (feetech.cpp nominal_calibration) puts that middle at 2048 with the range symmetric by the
model's joint limits, and its 0 rad is the official zero pose: upper arm straight up, forearm and gripper pointing
forward, wrist roll level, the gripper closed. A range recorded from the physical travel (LeRobot, servo_gui's Record
limits) has its middle elsewhere, the gripper's about half open, so every pose would be aimed off. This writes the
sim's convention instead:

    --zero   with the arm held in the zero pose: each servo's present position becomes 2048 (the STS3215's own
             calibrate-here, an EEPROM homing offset), then the JSON gets range 2048 -/+ the model's limit (the
             larger side; the planner also clamps to the model's limits) and drive_mode 0
    (none)   read only: each joint's ticks and its angle under the JSON, to check the zero and the directions

Uses the servo link directly (the Waveshare adapter, else the ESP8266 bridge): close tcp_bridge.py and servo_gui.py
first. Directions: start the arm bench, Torque off on the
Arm page, move each joint by hand and compare the page's drawing; a joint that turns the wrong way gets
"drive_mode": 1 in the JSON (then restart the bench).

    C:\\Users\\ferna\\.venvs\\omni-robot-sim\\Scripts\\python.exe bench_calibrate.py [--zero] [--port COM14]
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from feetech import REG_TORQUE_ENABLE, SO101_JOINTS, TICKS, FeetechBus, find_servo_port, link_baud
from tcp_bridge import open_serial, probe_bridge

HERE = Path(__file__).resolve().parent
CAL_PATH = HERE / "so101_calibration.json"
ARM_CONFIG = HERE.parents[1] / "ros" / "src" / "omni_arm" / "omni_arm" / "config" / "robot_arm_d435.json"


def model_limits() -> dict[str, tuple[float, float]]:
    """The model's joint limits (rad) by joint name; the gripper is the jaw's."""
    arm = json.loads(ARM_CONFIG.read_text())["arm"]
    out = {c["joint"]["name"]: tuple(c["joint"]["range"]) for c in arm["chain"] if c.get("joint")}
    out["gripper"] = tuple(arm["jaw"]["range"])
    return out


def calibration(offsets: dict[int, int]) -> dict:
    lim = model_limits()
    data = {}
    for sid, name in SO101_JOINTS:
        lo, hi = lim[name]
        half = round(max(abs(lo), abs(hi)) * TICKS / (2 * math.pi))     # as feetech.cpp nominal_calibration
        data[name] = {"id": sid, "drive_mode": 0, "homing_offset": offsets.get(sid, 0),
                      "range_min": 2048 - half, "range_max": 2048 + half}
    return data


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None)
    ap.add_argument("--zero", action="store_true", help="the arm is in the zero pose: zero every servo here, write the JSON")
    a = ap.parse_args()
    device, kind = find_servo_port(a.port) or (a.port or "COM14", "esp8266")
    ser = open_serial(device, link_baud(kind))
    if kind != "waveshare" and not probe_bridge(ser):
        raise SystemExit(f"the ESP8266 bridge doesn't answer (another program has {device}? reflash?)")
    bus = FeetechBus(ser, timeout_s=0.03)
    missing = [sid for sid, _ in SO101_JOINTS if not bus.ping(sid, timeout_s=0.03)]
    if missing:
        raise SystemExit(f"no answer from servo ids {missing} (12 V on? ids set?)")
    if a.zero:
        input("Hold the arm in the zero pose: upper arm straight up, forearm and gripper forward, wrist roll level, "
              "gripper closed. Torque goes off. Enter to zero all six, Ctrl+C to cancel: ")
        bus.set_torque([sid for sid, _ in SO101_JOINTS], False)
        offsets = {}
        for sid, name in SO101_JOINTS:
            ok, pos, ofs = bus.set_zero_here(sid)
            print(f"  {sid} {name:13s} now {pos} (homing offset {ofs})" + ("" if ok and pos is not None
                                                                            and abs(pos - 2048) <= 3 else "  <- CHECK"))
            offsets[sid] = ofs or 0
        old = json.loads(CAL_PATH.read_text()) if CAL_PATH.exists() else {}
        data = calibration(offsets)
        for name in data:                                  # keep a direction already found
            if name in old and "drive_mode" in old[name]:
                data[name]["drive_mode"] = old[name]["drive_mode"]
        CAL_PATH.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        print(f"wrote {CAL_PATH}")
    cal = json.loads(CAL_PATH.read_text()) if CAL_PATH.exists() else None
    print("joint          ticks  angle (deg, 0 = the zero pose)" + ("" if cal else "   [no JSON yet: --zero]"))
    for sid, name in SO101_JOINTS:
        st = bus.read_status(sid)
        tq = bus.read_reg(sid, *REG_TORQUE_ENABLE)
        if st is None:
            print(f"  {sid} {name:13s} no reply")
            continue
        ang = ""
        if cal:
            c = cal[name]
            mid = 0.5 * (c["range_min"] + c["range_max"])
            ang = f"{(-1 if c.get('drive_mode') else 1) * (st.position - mid) * 360 / TICKS:+7.1f}"
        print(f"  {sid} {name:13s} {st.position:5d}  {ang}   torque {tq}, {st.volts:.1f} V, {st.temp_c} C")
    ser.close()


if __name__ == "__main__":
    main()
