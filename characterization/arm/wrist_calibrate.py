"""Re-zero the SO-101's wrist roll and gripper only, and measure their travel (Dec 14: both moved on the robot when the
wrist camera's mount went on). The other four joints keep their calibration and keep holding.

The robot's convention (bench_calibrate.py): a joint's 0 rad is the middle of its range in so101_calibration.json, and
the servo's EEPROM homing offset puts the zero pose at tick 2048. For these two:
    wrist roll 0  = with the forearm and gripper pointing forward, the moving finger on top (the jaw opens up and down)
    gripper 0     = fully closed
The range stays centred on 2048 (the zero) and is what the driver clamps every goal to, so a range narrower than the
real travel keeps the servos off their stops: roll 2048 -/+ (the nearer stop - margin), gripper 2048 -/+ (the open
stop - margin).

Runs on the robot with the arm driver stopped (the port is exclusive; the servos keep holding). Steps, one at a time:
    status                      ticks, angles under the JSON, homing offsets, EEPROM angle limits, torque
    free                        torque off on the roll and the gripper only (they don't fall; the rest holds)
    zero                        the roll and gripper are where 0 is: each becomes 2048, the JSON's offsets updated
    limits [--seconds 40]       move both by hand to their stops meanwhile: the travel each way, in degrees
    limits --write [...]        the same, then the JSON's ranges from it (margins --roll-margin / --grip-margin)
    hold                        torque back on where they are
The JSON is backed up (.bak_<time>) before every write.

    python3 wrist_calibrate.py status [--port /dev/serial/by-id/usb-1a86_...] [--cal ~/.omni/so101_calibration.json]
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import shutil
import time

from feetech import (REG_MAX_LIMIT, REG_MIN_LIMIT, REG_TORQUE_ENABLE, TICKS, FeetechBus, link_baud)

JOINTS = (("wrist_roll", 5), ("gripper", 6))
DEG = 360.0 / TICKS


def deg(ticks: float) -> float:
    return (ticks - 2048) * DEG


def find_port() -> str:
    found = sorted(glob.glob("/dev/serial/by-id/usb-1a86_*"))
    if not found:
        raise SystemExit("no Waveshare adapter (/dev/serial/by-id/usb-1a86_*): give --port")
    return found[0]


def load(path: str) -> dict:
    return json.loads(open(path).read())


def save(path: str, cal: dict):
    shutil.copy(path, f"{path}.bak_{time.strftime('%Y%m%d_%H%M%S')}")
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        f.write(json.dumps(cal, indent=2) + "\n")
    os.replace(tmp, path)
    print(f"wrote {path} (backup beside it)")


def status(bus: FeetechBus, cal: dict):
    for name, sid in JOINTS:
        st = bus.read_status(sid)
        if st is None:
            print(f"  {sid} {name:10s} no reply")
            continue
        c = cal[name]
        mid = 0.5 * (c["range_min"] + c["range_max"])
        ang = (-1 if c.get("drive_mode") else 1) * (st.position - mid) * DEG
        print(f"  {sid} {name:10s} ticks {st.position:4d}  angle {ang:+7.1f} deg  homing {bus.read_homing_offset(sid)}"
              f"  EEPROM limits {bus.read_reg(sid, *REG_MIN_LIMIT)}..{bus.read_reg(sid, *REG_MAX_LIMIT)}"
              f"  torque {bus.read_reg(sid, *REG_TORQUE_ENABLE)}  JSON range {c['range_min']}..{c['range_max']}"
              f" ({deg(c['range_min']):+.0f}..{deg(c['range_max']):+.0f} deg)  {'ok' if st.ok else 'ERROR'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step", choices=("status", "free", "zero", "limits", "hold"))
    ap.add_argument("--port", default=None)
    ap.add_argument("--cal", default=os.path.expanduser("~/.omni/so101_calibration.json"))
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--roll-margin", type=float, default=5.0, help="deg inside the nearer roll stop")
    ap.add_argument("--grip-margin", type=float, default=3.0, help="deg inside the gripper's open stop")
    a = ap.parse_args()
    bus = FeetechBus.open(a.port or find_port(), link_baud("waveshare"), timeout_s=0.03)
    missing = [sid for _, sid in JOINTS if not bus.ping(sid, timeout_s=0.03)]
    if missing:
        raise SystemExit(f"no answer from servo ids {missing} (12 V on? the arm driver stopped?)")
    cal = load(a.cal)
    ids = [sid for _, sid in JOINTS]
    if a.step == "status":
        status(bus, cal)
    elif a.step == "free":
        bus.set_torque(ids, False)
        print("torque off: the wrist roll and the gripper (the other joints hold)")
        status(bus, cal)
    elif a.step == "hold":
        for sid in ids:
            st = bus.read_status(sid)
            if st is not None:
                bus.write_reg(sid, 42, 2, st.position)            # the goal where it is, then torque on
        bus.set_torque(ids, True)
        print("torque on: the wrist roll and the gripper hold where they are")
    elif a.step == "zero":
        for name, sid in JOINTS:
            ok, pos, ofs = bus.set_zero_here(sid)
            good = ok and pos is not None and abs(pos - 2048) <= 3
            print(f"  {sid} {name:10s} now {pos} (homing offset {ofs})" + ("" if good else "  <- CHECK"))
            cal[name]["homing_offset"] = ofs or 0
        save(a.cal, cal)
        status(bus, cal)
    elif a.step == "limits":
        print(f"recording {a.seconds:.0f} s: turn the roll to each stop and open the gripper fully, gently, by hand")
        lo = {sid: 10 ** 6 for sid in ids}
        hi = {sid: -10 ** 6 for sid in ids}
        t_end, t_say = time.monotonic() + a.seconds, 0.0
        while time.monotonic() < t_end:
            for sid in ids:
                st = bus.read_status(sid)
                if st is not None:
                    lo[sid], hi[sid] = min(lo[sid], st.position), max(hi[sid], st.position)
            if time.monotonic() > t_say:
                t_say = time.monotonic() + 5.0
                print("  " + "   ".join(f"{n} {deg(lo[s]):+.0f}..{deg(hi[s]):+.0f}" for n, s in JOINTS), flush=True)
            time.sleep(0.02)
        r_lo, r_hi = deg(lo[5]), deg(hi[5])
        g_lo, g_hi = deg(lo[6]), deg(hi[6])
        print(f"travel: wrist roll {r_lo:+.1f}..{r_hi:+.1f} deg, gripper {g_lo:+.1f}..{g_hi:+.1f} deg")
        half_r = max(5.0, min(-r_lo, r_hi) - a.roll_margin)
        half_g = max(5.0, g_hi - a.grip_margin)
        print(f"ranges: wrist roll -/+{half_r:.1f} deg, gripper -/+{half_g:.1f} deg (0 stays the zero; the driver "
              f"clamps goals to these)")
        if -r_lo < 20 or r_hi < 20 or g_hi < 20:
            print("  <- a side under 20 deg: was every stop reached? (not written)" if a.write else "")
            return
        if a.write:
            for name, half in (("wrist_roll", half_r), ("gripper", half_g)):
                h = round(half / DEG)
                cal[name]["range_min"], cal[name]["range_max"] = 2048 - h, 2048 + h
            save(a.cal, cal)
            status(bus, cal)
    bus.close()


if __name__ == "__main__":
    main()
