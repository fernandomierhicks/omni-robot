"""The console's status bar, ROS-free: battery, faults and states in words an operator can act on.

Battery % is an estimate from the pack voltage alone (6S OVONIC 5200 mAh LiPo, light load; design.md 2): it reads low
while the motors pull hard and recovers at rest. The firmware's LOW_BATT fault (21 V, provisional: a ramped stop) is the
real limit; test_console checks BATT_LOW_V against both fw_params headers.
"""

from __future__ import annotations

import hashlib
import os
from pathlib import Path

CELLS = 6
BATT_LOW_V = 21.0                  # firmware fw_params BATT_LOW: 3.5 V/cell (provisional)
# (V/cell, %) at light load, a generic LiPo curve (est, not measured on the OVONIC pack)
CELL_CURVE = ((3.30, 0), (3.50, 5), (3.60, 10), (3.68, 20), (3.73, 30), (3.77, 40), (3.80, 50), (3.84, 60),
              (3.90, 70), (3.97, 80), (4.06, 90), (4.20, 100))

FAULT_HINTS = {
    "LINK_LOST": "The MCU heard nothing from the robot computer for 0.5 s and stopped. It recovers when commands return.",
    "ESTOP": "The e-stop is pressed: power to the motors is cut. Release it, then start a mode again.",
    "BUMPER": "The bumper is pressed. Move the robot clear by hand.",
    "MOTOR_ERR": "A drive motor reports an error (Base tab), usually over-temperature or under-voltage. The base "
                 "stopped: fix it, then start a mode again.",
    "MOTOR_SILENT": "A drive motor stopped answering on CAN: check its cable. The base stopped: start a mode again "
                    "once it answers.",
    "LOW_BATT": "Battery below 21 V (3.5 V a cell): the base stopped. Charge it; it re-arms above 22.2 V.",
    "IMU_SILENT": "The BNO085 stopped reporting: heading comes from the wheels only.",
    "FLY_TELEM": "A flywheel ESC stopped sending rpm: the thrower won't fire.",
    "FAULT_STOP": "The MCU stopped and disarmed the base on a fault (battery or drive motor). The mode ended: fix the "
                  "fault, then start a mode again.",
}
# STATE dm_err (firmware dm_motor.h DmErr; the AK40-10's own errors mapped onto them by firmware.cpp ak_as_dm_err)
DM_CODES = {
    0: "disabled", 1: "enabled",
    8: "over-voltage", 9: "under-voltage (the pack sagged, or its power lead)", 10: "over-current",
    11: "driver over-temperature", 12: "motor over-temperature", 13: "lost its CAN link (its own timeout)",
    14: "a fault of its own (encoder, stall, or a newer CubeMars code)",
    255: "not answering on CAN (no status for 50 ms: its CAN cable or connector, its power, or CAN bus errors)",
}


def dm_text(code) -> str:
    return DM_CODES.get(code, f"error code {code}")


CAN_ERRS = ("bit-0", "bit-1", "ACK", "CRC", "form", "stuff")     # DiagBody.can_err_ticks, in order
FLTCONF = ("error active", "error passive", "bus off")


def can_context(diags: list, labels) -> str:
    """The CAN bus and the motors over the DIAGs given (mcu_link /mcu/diag, 10 Hz, oldest first), in words: who went
    quiet and for how long, whether the others kept answering, what the controller saw, and that the MCU's loop and its
    link to the robot computer were alive. '' without DIAGs (firmware before protocol 11)."""
    if not diags:
        return ""
    n = len(diags[-1].get("rx_frames") or [])
    gap = [max(d["max_gap_ms"][i] for d in diags) for i in range(n)]
    frames = [sum(d["rx_frames"][i] for d in diags) for i in range(n)]
    per = 1000.0 / (100.0 * len(diags))                 # frames per second from the periods covered
    quiet = [i for i in range(n) if gap[i] > 20]
    fine = [i for i in range(n) if i not in quiet]
    parts = []
    if quiet:
        parts.append("; ".join(f"the {labels(i)} motor went quiet for {gap[i]} ms" for i in quiet))
        if fine:
            parts.append(f"the other{'s' if len(fine) > 1 else ''} kept answering ("
                         + ", ".join(f"{labels(i)} {frames[i] * per:.0f}/s" for i in fine) + ")")
    errs = [sum(d["can_err_ticks"][k] for d in diags) for k in range(6)]
    worst = max(d.get("fltconf", 0) for d in diags)
    bus = ", ".join(f"{e} {CAN_ERRS[k]}" for k, e in enumerate(errs) if e)
    lost = sum(d.get("rx_overrun", 0) for d in diags)
    full = sum(d.get("tx_full", 0) for d in diags)
    tec = max(d.get("tec", 0) for d in diags)
    rec = max(d.get("rec", 0) for d in diags)
    if bus or worst or lost or full:
        parts.append("the CAN bus " + (f"flagged errors in {bus} ticks, " if bus else "had no bus errors, ")
                     + f"was {FLTCONF[min(worst, 2)]} (error counters TX {tec}, RX {rec})"
                     + (f", {lost} frames lost to full mailboxes" if lost else "")
                     + (f", {full} sends queued (no free mailbox)" if full else ""))
    else:
        parts.append("the CAN bus showed no errors (error active, counters TX {}, RX {})".format(tec, rec))
    loop = max(d.get("tick_max_us", 0) for d in diags) / 1000.0
    cmd = diags[-1].get("cmd_age_ms", 65535)
    parts.append(f"the MCU's loop ran (longest tick {loop:.1f} ms) and "
                 + (f"heard the robot computer {cmd} ms before" if cmd < 65535 else "had no command yet"))
    return "; ".join(parts)


def stop_cause(mcu: dict, labels) -> str:
    """Why the MCU's fault stop latched, in words: from the cause the firmware holds while it latches (its fault bit,
    and the motor's code in dm_err: firmware.h F_FAULT_STOP). labels(i): a wheel's name (console_defs.wheel_label)."""
    names = {f["name"] if isinstance(f, dict) else f for f in mcu.get("faults") or []}
    codes = list(mcu.get("dm_err") or [])
    why = []
    if "LOW_BATT" in names:
        why.append(f"the pack was under {BATT_LOW_V:g} V for 1 s ({mcu.get('v_bus', 0):.1f} V now)")
    bad = [(i, c) for i, c in enumerate(codes) if c is not None and c >= 8]
    for i, c in bad:
        why.append(f"the {labels(i)} motor {'is ' if c == 255 else 'reported '}{dm_text(c)}")
    if not why and "MOTOR_SILENT" in names:
        why.append("a drive motor stopped answering on CAN")
    if not why and "MOTOR_ERR" in names:
        why.append("a drive motor reported an error")
    if not why:
        return "a battery or drive-motor fault the MCU didn't name (firmware before Dec 1 doesn't hold the cause)"
    return "; ".join(why)
MCU_MODE_HINTS = {
    "BOOT": "The MCU is starting.",
    "DISARMED": "Motors off. Start a mode to arm them.",
    "AUTO": "Armed: the robot computer drives, within the firmware's limits.",
    "MANUAL": "The RC drives the base straight through the firmware (its fallback): no lidar guard, and the console "
              "can't drive. Turn the RC's drive switch off, then on again, to drive through the robot computer.",
    "ESTOP": "Emergency stop: motors unpowered.",
}
CATCH_TEXT = {
    "wait": "Waiting for a throw",
    "flight": "Ball in the air: moving under it",
    "settle": "Settling after the catch",
    "aim": "Aiming the return throw",
    "launch": "Throwing back",
    "return": "Going back to its spot",
}


def battery_pct(v_bus: float, cells: int = CELLS) -> float | None:
    if v_bus is None or v_bus <= 0:
        return None
    v = v_bus / cells
    if v <= CELL_CURVE[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in zip(CELL_CURVE, CELL_CURVE[1:]):
        if v <= v1:
            return p0 + (p1 - p0) * (v - v0) / (v1 - v0)
    return 100.0


def faults(names) -> list:
    return [dict(name=n, hint=FAULT_HINTS.get(n, "")) for n in names]


def parse_wireless(text: str) -> dict | None:
    """/proc/net/wireless: the first interface's link quality and signal (dBm), or None (no Wi-Fi, e.g. in WSL)."""
    for line in text.splitlines()[2:]:
        parts = line.split()
        if len(parts) >= 4 and parts[0].endswith(":"):
            try:
                return dict(iface=parts[0][:-1], quality=float(parts[2].rstrip(".")), dbm=float(parts[3].rstrip(".")))
            except ValueError:
                continue
    return None


def mcu_summary(m: dict, age: float) -> dict:
    """m: the McuState fields the console uses (mission_node fills it); age: s since the last STATE."""
    pct = battery_pct(m.get("v_bus"))
    return dict(mode=m["mode"], mode_hint=MCU_MODE_HINTS.get(m["mode"], ""), profile=m["profile"],
                faults=faults(m["faults"]), v_bus=round(m["v_bus"], 2),
                battery_pct=None if pct is None else round(pct), battery_low=m["v_bus"] < BATT_LOW_V,
                age=round(age, 2), dm_err=list(m["dm_err"]), fly_rpm=[round(r) for r in m["fly_rpm"]],
                tilt=round(m["tilt"], 3), ball_held=m["ball_held"], drive_mode=m["drive_mode"],
                **{k: round(m[k], 3) if isinstance(m[k], float) else m[k] for k in EXTRA if k in m})


def power_summary(mcu: dict | None, info: dict | None) -> dict | None:
    """The status band's Power (Dec 5, Fernando: voltages, currents and temperatures together): the pack's volts and
    current (McuInfo i_bus, protocol 12: None when the firmware doesn't measure it, 0 A exactly), each drive motor's
    current (STATE wheel_cur, A, signed) and its winding and driver temperatures (McuInfo, deg C). Dec 14 (protocol
    13): the 12 V and 19 V rails, the INA3221's CH2 and CH3 (rail_12 / rail_19: v, i; None without INFO)."""
    if mcu is None and info is None:
        return None
    i_bus = (info or {}).get("i_bus")
    cur = list((mcu or {}).get("wheel_cur") or [])

    def rail(n):
        return dict(v=info.get(f"v_{n}", 0.0), i=info.get(f"i_{n}", 0.0)) if info else None
    return clean(dict(v=round(mcu["v_bus"], 2) if mcu else None, i_bus=i_bus if i_bus else None,
                      rail_12=rail(12), rail_19=rail(19),
                      w=round(mcu["v_bus"] * i_bus, 1) if mcu and i_bus else None,
                      motor_a=[round(float(c), 2) for c in cur], motor_a_sum=round(sum(abs(c) for c in cur), 2) if cur else None,
                      motor_temp=list((info or {}).get("motor_temp") or []),
                      driver_temp=list((info or {}).get("driver_temp") or [])))


# McuState fields the Base, Thrower and Motors tabs show, passed through as they are
EXTRA = ("fly_target_rpm", "fly_ready", "tilt_cmd", "feed_state", "feed_exit_beam", "fire_seq_done", "fire_rejected",
         "vx", "vy", "wz", "slip", "roll", "pitch", "sync_rtt_ms", "wheel_cmd", "wheel_vel", "wheel_cur")


def clean(v):
    """NaN and infinities to None, all the way down: JSON has no NaN, and the page's JSON.parse refuses the whole
    message for one."""
    if isinstance(v, float):
        return v if v == v and v not in (float("inf"), float("-inf")) else None
    if isinstance(v, dict):
        return {k: clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [clean(x) for x in v]
    return v


def catch_summary(c: dict) -> dict:
    """The status's catch part. The last throw's path stays out (it goes once, on /console/throw)."""
    last = {k: v for k, v in (c.get("last") or {}).items() if k != "path"}
    return clean(dict(state=c["state"], text=CATCH_TEXT.get(c["state"], c["state"]), tosses=c["tosses"],
                      catches=c["catches"], rate=round(100.0 * c["catches"] / c["tosses"]) if c["tosses"] else None,
                      last=last, ball=c.get("ball"), target=c.get("target")))


def firmware_build_id(core) -> str | None:
    """firmware/fw_build_id.py's id of a copy of lib/omni_fw (None if absent): what the MCU should report."""
    core = Path(core)
    files = sorted(core.glob("*.h")) + sorted(core.glob("*.cpp"))
    if not files:
        return None
    h = hashlib.sha1()
    for p in files:
        h.update(p.name.encode())
        h.update(p.read_bytes().replace(b"\r\n", b"\n"))
    return h.hexdigest()[:8]


def system() -> dict:
    """The computer the robot code runs on (the robot computer; WSL in the sim): load and the hottest thermal zone."""
    try:
        load = os.getloadavg()[0]
    except (OSError, AttributeError):                    # AttributeError: Windows
        load = None
    temps = []
    for z in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
        try:
            temps.append(int(z.read_text().strip()) / 1000.0)
        except (OSError, ValueError):
            pass
    return dict(load=None if load is None else round(load, 2), cpus=os.cpu_count(),
                temp_c=round(max(temps), 1) if temps else None)
