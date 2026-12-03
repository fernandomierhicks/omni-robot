#!/usr/bin/env python3
"""Run OMNIHUD against a mock EdgeTX API (behaviour).

Copied from the Air75 TX15 package and rewritten for the robot. Loads the
widget through edgetx_stub.lua, builds it at four zone sizes, drives it
through frames per scenario and calls every property function -- what a
syntax check cannot exercise -- then checks the callouts each scenario must
(or must not) play.

Needs `lupa` (radio/requirements.txt).

Usage:
    python check_lua.py
"""
import sys
from pathlib import Path

try:
    from lupa import LuaRuntime
except ImportError:
    sys.exit("check_lua.py needs lupa:  pip install -r radio/requirements.txt")

ROOT = Path(__file__).resolve().parents[1]
SD = ROOT / "sdcard"
STUB = Path(__file__).resolve().parent / "edgetx_stub.lua"
WIDGET = SD / "WIDGETS" / "OMNIHUD" / "main.lua"

# what the ELRS receiver gives as soon as it is bound
LINK = {"1RSS": -48.0, "RQly": 100.0, "RSNR": 11.0, "TPWR": 100.0, "RFMD": 250.0}

ZONES = [
    ("full screen 480x320", 0, 0, 480, 320, True),
    ("half screen 480x150", 0, 34, 480, 150, False),
    ("quarter 236x150", 0, 34, 236, 150, False),
    ("tile 120x70", 0, 34, 120, 70, False),
]
MIN_OBJECTS = {"full screen 480x320": 60, "half screen 480x150": 6,
               "quarter 236x150": 6, "tile 120x70": 2}

ON, OFF = 1024, -1024


def lua_setup():
    lua = LuaRuntime(unpack_returned_tuples=True)
    chunk = lua.eval("load([==[%s]==], 'edgetx_stub.lua')" % STUB.read_text(encoding="utf-8"))
    if chunk is None:
        sys.exit("edgetx_stub.lua failed to parse")
    S = chunk()
    S.root = str(SD).replace("\\", "/")
    lua.globals().S = S
    return lua, S


def syntax_check(lua):
    checker = lua.eval("function(s, n) local fn, err = load(s, n) if fn then return '' end return tostring(err) end")
    problems = []
    for p in sorted(SD.rglob("*.lua")):
        err = checker(p.read_text(encoding="utf-8"), p.name)
        if err:
            problems.append("%s: %s" % (p.relative_to(SD), err))
    return problems


def set_sensors(lua, table):
    lua.execute("S.sensors = {}")
    for k, v in table.items():
        lua.globals().S.sensors[k] = v


def robot(state="SAFE", pct=82.0, volts=24.3, drive=OFF, guard=OFF, sticks=(0, 0, 0), speed=OFF, direct=OFF,
          **extra):
    """A linked robot: link stats + its battery / state / heading + this
    radio's channels."""
    d = dict(LINK)
    d.update({"RxBt": volts, "Curr": 3.4, "Capa": 410.0, "Yaw": 92.0,
              "ch1": sticks[0], "ch2": sticks[1], "ch4": sticks[2],
              "ch5": drive, "ch6": guard, "ch7": speed, "ch8": direct})
    if pct is not None:
        d["Bat%"] = pct
    if state is not None:
        d["FM"] = state
    d.update(extra)
    return d


def run_widget(lua, S, scenario, sensors, frames=6, series=None, tap_buttons=False,
               widget_opts=None, zones=ZONES):
    problems = []
    chunk = lua.eval("load([==[%s]==], 'OMNIHUD/main.lua')" % WIDGET.read_text(encoding="utf-8"))
    if chunk is None:
        return ["OMNIHUD/main.lua: failed to load"], {}, []
    widget = chunk()
    for name in ("name", "create", "update", "refresh", "background"):
        if widget[name] is None:
            problems.append("main.lua does not return %r" % name)
    if problems:
        return problems, {}, []
    if len(widget["name"]) > 10:
        problems.append("widget name %r is over the 10-char limit" % widget["name"])

    set_sensors(lua, sensors)
    S.rssi = 0
    built, played = {}, []
    for label, x, y, w, h, fullscreen in zones:
        S.reset()
        S.fullScreen = fullscreen
        S.time = 0
        o = dict(Sounds=1, BattAlarm=1, TimerSw=0)
        if widget_opts:
            o.update(widget_opts)
        opts = lua.table(**o)
        try:
            wgt = widget["create"](lua.table(x=x, y=y, w=w, h=h), opts)
            widget["update"](wgt, opts)
            for f in range(frames):
                S.time = S.time + 20          # 200 ms a frame
                if series is not None and fullscreen:
                    for key, values in series.items():
                        S.sensors[key] = values[min(f, len(values) - 1)]
                widget["refresh"](wgt, None, None)
                S.callRefs()
                if tap_buttons and fullscreen and f == 0:
                    n = 0
                    for i in range(1, len(S.objects) + 1):
                        obj = S.objects[i]
                        if obj["kind"] == "button":
                            n += 1
                            if obj["settings"]["press"] is None:
                                problems.append("%s / %s: a button has no press" % (scenario, label))
                            else:
                                obj["settings"]["press"]()
                    if n != 2:
                        problems.append("%s / %s: expected 2 buttons (TIMER, ALM), found %d" % (scenario, label, n))
        except Exception as exc:                      # noqa: BLE001
            problems.append("%s / %s: %s" % (scenario, label, exc))
            continue
        if S.objectCount < MIN_OBJECTS[label]:
            problems.append("%s / %s: built %d objects, expected at least %d"
                            % (scenario, label, S.objectCount, MIN_OBJECTS[label]))
        built[label] = S.objectCount
        for i in range(1, len(S.errors) + 1):
            problems.append("%s / %s: %s" % (scenario, label, S.errors[i]))
        lua.execute("S.errors = {}")
        for i in range(1, len(S.played) + 1):
            played.append(S.played[i])
    return problems, built, played


def files_of(played):
    return [p["file"].rsplit("/", 1)[-1] for p in played if p["file"] is not None]


def texts(lua, S):
    """Every label/button text currently on the (last built) screen."""
    out = []
    for i in range(1, len(S.objects) + 1):
        o = S.objects[i]
        if o["kind"] in ("label", "button"):
            t = S.prop(o, "text")
            if t is not None:
                out.append(str(t))
    return out


def main():
    lua, S = lua_setup()
    problems = syntax_check(lua)
    if problems:
        print("Lua syntax errors:", file=sys.stderr)
        for p in problems:
            print("  - %s" % p, file=sys.stderr)
        return 1
    print("syntax ok: %d files" % len(list(SD.rglob("*.lua"))))

    failures = []

    def report(label, found, built):
        shape = "  ".join("%s=%d" % (k.split()[0], v) for k, v in built.items())
        print("%s  %-58s  %s" % ("FAIL" if found else "ok  ", label, shape))
        failures.extend(found)

    # (label, sensors, frames, series, must play, must NOT play, options, texts on full screen)
    battery_sounds = {"batlow.wav", "batcrit.wav"}
    cases = [
        ("no link at all", {"ch5": OFF, "ch6": OFF}, 6, None, set(), battery_sounds, None, {"NO TELEMETRY"}),
        ("receiver linked, robot silent (firmware CRSF a stub)", dict(LINK, ch5=OFF), 6, None, set(),
         battery_sounds, None, {"NO ROBOT"}),
        ("robot SAFE, drive off", robot(), 6, None, set(), battery_sounds, None, {"SAFE", "NONE", "SLOW"}),
        ("robot ACTIVE, driving, sticks half", robot("AUTO", drive=ON, sticks=(300, 512, -200)), 6, None,
         set(), battery_sounds, None, {"ACTIVE", "DRIVE", "ON"}),
        ("firmware MANUAL: guard shown NONE", robot("MANUAL", drive=ON), 6, None, set(), set(), None,
         {"DIRECT", "NONE"}),
        ("guard held off by SF", robot("AUTO", drive=ON, guard=ON), 6, None, set(), set(), None, {"BYPASS"}),
        ("fault stop with two flags", robot("FAULT LOWBAT MOTOR", pct=8.0, volts=20.9), 6, None, set(), set(),
         {"BattAlarm": 0}, {"FAULT", "LOWBAT+"}),
        ("e-stop", robot("ESTOP"), 6, None, set(), set(), None, {"E-STOP"}),
        ("unknown state text shown raw", robot("CALIB"), 6, None, set(), set(), None, {"CALIB"}),
        ("battery 25%: 'batlow'", robot("AUTO", pct=25.0), 10, None, {"batlow.wav"}, {"batcrit.wav"}, None, set()),
        ("battery 10%: 'batcrit'", robot("AUTO", pct=10.0), 10, None, {"batcrit.wav"}, set(), None, set()),
        ("battery 10%, BattAlarm off: silent", robot("AUTO", pct=10.0), 10, None, set(), battery_sounds,
         {"BattAlarm": 0}, set()),
        ("no Bat%, 21.2 V by the LiPo curve: 'batcrit'", robot("AUTO", pct=None, volts=21.2), 10, None,
         {"batcrit.wav"}, set(), None, set()),
        ("Teensy on USB, no pack: 'NO PACK', silent", robot("SAFE", pct=None, volts=0.4), 10, None, set(),
         battery_sounds, None, {"NO PACK"}),
        ("acceleration sag 400 ms to 8%: silent", robot("AUTO"), 12,
         {"Bat%": [82.0, 82.0, 82.0, 8.0, 8.0] + [82.0] * 7}, set(), battery_sounds, None, set()),
        ("drive switch on after boot: 'driveon'", robot(), 6, {"ch5": [OFF, OFF, ON, ON, ON, ON]},
         {"driveon.wav"}, set(), None, set()),
        ("drive switch already on at boot: silent (adopted)", robot(drive=ON), 6, None, set(),
         {"driveon.wav", "driveoff.wav"}, None, set()),
        ("SC up -> middle -> down: 'spmed' then 'spfast'", robot(), 8,
         {"ch7": [OFF, OFF, 0, 0, ON, ON, ON, ON]}, {"spmed.wav", "spfast.wav"}, {"spslow.wav"}, None, {"FAST"}),
        ("SC already down at boot: silent (adopted)", robot(speed=ON), 6, None, set(),
         {"spslow.wav", "spmed.wav", "spfast.wav"}, None, {"FAST"}),
        ("SF pressed and released: 'guardoff' then 'guardon'", robot("AUTO", drive=ON), 6,
         {"ch6": [OFF, OFF, ON, ON, OFF, OFF]}, {"guardoff.wav", "guardon.wav"}, set(), None, set()),
        ("SA down: RAW chip, guard NONE (before the robot says so)", robot("AUTO", drive=ON, direct=ON), 6,
         None, set(), set(), None, {"RAW", "NONE"}),
        ("SA middle: DIRECT chip, guard NONE (Dec 2: SA 3-position)", robot("AUTO", drive=ON, direct=0), 6,
         None, set(), set(), None, {"DIRECT", "NONE"}),
        ("SA down then up: 'straw' then 'diroff' (Dec 2: down is RAW)", robot("AUTO", drive=ON), 6,
         {"ch8": [OFF, OFF, ON, ON, OFF, OFF]}, {"straw.wav", "diroff.wav"}, {"stman.wav"}, None, set()),
        ("SA middle then down then up: 'stman', 'straw', 'diroff'", robot("AUTO", drive=ON), 8,
         {"ch8": [OFF, OFF, 0, 0, ON, ON, OFF, OFF]}, {"stman.wav", "straw.wav", "diroff.wav"}, set(), None, set()),
        ("SA already down at boot: silent (adopted)", robot(direct=ON), 6, None, set(),
         {"stman.wav", "diroff.wav"}, None, {"RAW"}),
        ("robot SAFE -> ACTIVE: 'stauto'", robot(), 6, {"FM": ["SAFE", "SAFE", "AUTO", "AUTO", "AUTO", "AUTO"]},
         {"stauto.wav"}, set(), None, set()),
        ("ACTIVE -> MANUAL: 'stman'", robot("AUTO"), 6, {"FM": ["AUTO", "AUTO", "MANUAL", "MANUAL"]},
         {"stman.wav"}, set(), None, set()),
        ("link drops while ACTIVE: no state callout", robot("AUTO"), 6,
         {"RQly": [100.0, 100.0, 0.0, 0.0, 0.0, 0.0]}, set(),
         {"stsafe.wav", "stauto.wav", "stfault.wav", "stestop.wav", "stman.wav"}, None, set()),
        ("Sounds option off: nothing plays", robot(), 6, {"ch5": [OFF, OFF, ON, ON]}, set(),
         {"driveon.wav"}, {"Sounds": 0}, set()),
        ("S1 / S6 LED buttons", robot(), 6, {"SW1": [OFF, OFF, ON, ON], "SW6": [OFF, OFF, ON, ON]}, set(),
         set(), None, set()),
        ("TimerSw bound to a source", robot(), 7, {"ch7": [OFF, OFF, ON, ON, ON]}, set(), set(),
         {"TimerSw": "ch7"}, set()),
    ]
    for label, sensors, frames, series, must, must_not, opts, want_text in cases:
        found, built, played = run_widget(lua, S, label, sensors, frames=frames, series=series,
                                          widget_opts=opts, zones=ZONES[:1])
        files = files_of(played)
        for m in sorted(must):
            if m not in files:
                found.append("%s: expected %s, played %s" % (label, m, files))
        bad = sorted(set(files) & must_not)
        if bad:
            found.append("%s: must not play %s" % (label, bad))
        on_screen = set(texts(lua, S))
        missing = sorted(t for t in want_text if t not in on_screen)
        if missing:
            found.append("%s: expected %s on screen; found %s" % (label, missing, sorted(on_screen)))
        report(label, found, built)

    # every zone size, healthy and with no link
    for label, sensors in (("all zone sizes, robot ACTIVE", robot("AUTO", drive=ON, sticks=(500, 500, 0))),
                           ("all zone sizes, no link", {"ch5": OFF})):
        found, built, _ = run_widget(lua, S, label, sensors)
        report(label, found, built)

    label = "touch: TIMER + ALM buttons press"
    found, built, _ = run_widget(lua, S, label, robot(), tap_buttons=True, zones=ZONES[:1])
    report(label, found, built)

    # REGRESSION (from the Air75): the runtime must run without refresh(), on
    # the property-callback heartbeat alone, or nothing speaks outside app mode.
    label = "runtime alive with NO refresh() (normal screen)"
    lua2, S2 = lua_setup()
    widget2 = lua2.eval("load([==[%s]==], 'OMNIHUD/main.lua')" % WIDGET.read_text(encoding="utf-8"))()
    set_sensors(lua2, robot())
    S2.reset()
    S2.fullScreen = False
    S2.time = 0
    o2 = lua2.table(Sounds=1, BattAlarm=1, TimerSw=0)
    g2 = widget2["create"](lua2.table(x=0, y=48, w=480, h=272), o2)
    widget2["update"](g2, o2)
    S2.time = 20
    S2.callRefs()
    lua2.globals().S.sensors["ch5"] = ON            # drive on
    S2.time = 120
    S2.callRefs()
    played2 = files_of([S2.played[i] for i in range(1, len(S2.played) + 1)])
    found = [] if "driveon.wav" in played2 else ["%s: no 'driveon' without refresh(): %s" % (label, played2)]
    report(label, found, {})

    if failures:
        print("\n%d problem(s):" % len(failures), file=sys.stderr)
        for f in failures:
            print("  - %s" % f, file=sys.stderr)
        return 1
    print("\nall scenarios clean: %d property callbacks exercised" % S.propCalls)
    return 0


if __name__ == "__main__":
    sys.exit(main())
