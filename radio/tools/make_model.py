#!/usr/bin/env python3
"""Write sdcard/MODELS/model4.yml, the omni robot's EdgeTX model for the TX15.

Structure follows the Air75's model2.yml on the same radio (EdgeTX 2.11,
semver 3.0.0 YAML); the ELRS receiver number (model match) is 2, written as
header.modelId the way the wheeled-leg robot's model90.yml carries its 1.

The channel map is the robot's (firmware.cpp MANUAL, mode_manager_node.cpp):

    ch 1  Ail  right stick X   strafe right        rc[0]
    ch 2  Ele  right stick Y   forward             rc[1]
    ch 3  Thr  left stick Y    unused by the robot rc[2]
    ch 4  Rud  left stick X    turn right          rc[3]
    ch 5  SD   3-pos           > 0.5 = DRIVE        rc[4] (only fully down)
    ch 6  SF   momentary       held = lidar guard off (rc_bypass_channel 6)
    ch 7  SC   3-pos           speed mode           rc[6] (up slow, middle medium, down fast: mode_manager rc_speed_channel 7)
    ch 8  SA   2/3-pos         > 0.5 = DIRECT       rc[7]: the firmware's MANUAL (Dec 1: the only way into it, on a flip)
    ch 9  SB   3-pos           spare                (beyond the firmware's 8)

Usage:
    python make_model.py
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sdcard" / "MODELS" / "model4.yml"

NAME = "OMNI"
RX_NUMBER = 2           # ELRS model match: the receiver bound with this number answers only this model
BITMAP = "omni.png"

# (dest channel 0-based, source, mix name <= 6 chars)
MIXES = [
    (0, "I0", "strafe"),
    (1, "I1", "fwd"),
    (2, "I2", "spare"),
    (3, "I3", "turn"),
    (4, "SD", "drive"),
    (5, "SF", "guard"),
    (6, "SC", "speed"),
    (7, "SA", "direct"),
    (8, "SB", "aux9"),
]
INPUTS = ["Ail", "Ele", "Thr", "Rud"]

# CRSF sensors pre-declared so the HUD finds them by name from the first
# frame (EdgeTX would discover them too). (CRSF frame id, instance, label,
# unit, prec). The order matters: screen 2's stock widgets point at
# tele(13) = RxBt and tele(0) / tele(14), as on the Air75.
SENSORS = [
    (20, 0, "1RSS", 17, 0), (20, 1, "2RSS", 17, 0), (20, 2, "RQly", 13, 0),
    (20, 3, "RSNR", 17, 0), (20, 4, "ANT", 0, 0), (20, 5, "RFMD", 0, 0),
    (20, 6, "TPWR", 16, 0), (20, 7, "TRSS", 17, 0), (20, 8, "TQly", 13, 0),
    (20, 9, "TSNR", 17, 0),
    (30, 0, "Ptch", 21, 2), (30, 1, "Roll", 21, 2), (30, 2, "Yaw", 21, 2),
    (8, 0, "RxBt", 1, 1), (8, 1, "Curr", 2, 1), (8, 2, "Capa", 14, 0),
    (8, 3, "Bat%", 13, 0),
    (33, 0, "FM", 42, 0),
]


def mix(dest, src, name):
    return f""" -
   destCh: {dest}
   srcRaw: "{src}"
   carryTrim: 0
   mixWarn: 0
   mltpx: ADD
   delayPrec: 0
   speedPrec: 0
   flightModes: 000000000
   weight: 100
   offset: 0
   swtch: "NONE"
   delayUp: 0
   delayDown: 0
   speedUp: 0
   speedDown: 0
   name: "{name}"
"""


def expo(chn, src):
    return f""" -
   mode: 3
   scale: 0
   trimSource: 0
   srcRaw: "{src}"
   weight: 100
   offset: 0
   swtch: "NONE"
   curve:
      type: 1
      value: 0
   chn: {chn}
   flightModes: 000000000
   name: ""
"""


def sensor(i, fid, inst, label, unit, prec):
    cfg = ("         param: 0\n" if label == "FM" else
           "         custom: \n            ratio: 0\n            offset: 0\n")
    return f"""   {i}:
      id1:
         id: {fid}
      id2:
         instance: {inst}
      label: "{label}"
      subId: 0
      type: TYPE_CUSTOM
      unit: {unit}
      prec: {prec}
      autoOffset: 0
      filter: 0
      logs: 1
      persistent: 0
      onlyPositive: 0
      cfg:
{cfg}"""


def custom_switch(n):
    return f"""   SW{n}:
      name: ""
      type: GLOBAL
      group: 0
      start: START_PREVIOUS
      state: 0
      onColorLuaOverride: OFF
      offColorLuaOverride: OFF
      onColor:
         r: 255
         g: 255
         b: 255
      offColor:
         r: 0
         g: 0
         b: 0
"""


def build():
    out = [f"""semver: 3.0.0
header:
   name: "{NAME}"
   modelId:
      0:
         val: {RX_NUMBER}
   bitmap: "{BITMAP}"
   labels: "Robot"
telemetryProtocol: 0
thrTrim: 0
noGlobalFunctions: 0
displayTrims: 0
ignoreSensorIds: 0
trimInc: 0
disableThrottleWarning: 1
displayChecklist: 0
extendedLimits: 0
extendedTrims: 0
throttleReversed: 0
enableCustomThrottleWarning: 0
disableTelemetryWarning: 0
showInstanceIds: 0
checklistInteractive: 0
customThrottleWarningPosition: 0
beepANACenter: 0
mixData:
"""]
    out += [mix(*m) for m in MIXES]
    out.append("expoData: \n")
    out += [expo(i, s) for i, s in enumerate(INPUTS)]
    # Power-on check: every switch up. SD up is the one that matters (the
    # drive switch must not come up on); SF is momentary, so not listed.
    out.append("thrTraceSrc: Thr\nswitchWarning:\n")
    for sw in ("SA", "SB", "SC", "SD", "SE", "SW1", "SW2", "SW3", "SW4", "SW5", "SW6"):
        out.append(f"   {sw}:\n      pos: up\n")
    out.append("""rssiSource: none
rfAlarms:
   warning: 45
   critical: 42
thrTrimSw: 0
potsWarnMode: WARN_OFF
jitterFilter: OFF
moduleData:
   0:
      type: TYPE_CROSSFIRE
      subType: 0
      channelsStart: 0
      channelsCount: 16
      failsafeMode: NOT_SET
      mod:
         crsf:
            telemetryBaudrate: 0
            crsfArmingMode: 0
            crsfArmingTrigger: "NONE"
            spare3: 0
inputNames:
""")
    for i, n in enumerate(INPUTS):
        out.append(f"   {i}:\n      val: \"{n}\"\n")
    out.append("potsWarnEnabled: 0\ntelemetrySensors: \n")
    out += [sensor(i, *s) for i, s in enumerate(SENSORS)]
    out.append("""screenData:
   0:
      LayoutId: "Layout1x1"
      layoutData:
         zones:
            0:
               widgetName: "OMNI HUD"
               widgetData:
                  options:
                     0:
                        type: Bool
                        value:
                           boolValue: 1
                     1:
                        type: Bool
                        value:
                           boolValue: 1
         options:
            0:
               type: Bool
               value:
                  boolValue: 0
   1:
      LayoutId: "Layout2x1"
      layoutData:
         zones:
            0:
               widgetName: "BattAnalog"
               widgetData:
                  options:
                     0:
                        type: Source
                        value:
                           source: tele(13)
                     1:
                        type: Unsigned
                        value:
                           unsignedValue: 1
                     2:
                        type: Unsigned
                        value:
                           unsignedValue: 1
                     3:
                        type: Bool
                        value:
                           boolValue: 1
                     4:
                        type: Color
                        value:
                           color: COLIDX27
                     5:
                        type: Bool
                        value:
                           boolValue: 0
            1:
               widgetName: "Micro Values"
               widgetData:
                  options:
                     0:
                        type: Source
                        value:
                           source: tele(0)
                     1:
                        type: Source
                        value:
                           source: tele(14)
                     2:
                        type: Color
                        value:
                           color: COLIDX27
                     3:
                        type: Color
                        value:
                           color: COLIDX16
                     4:
                        type: Unsigned
                        value:
                           unsignedValue: 2
                     5:
                        type: Unsigned
                        value:
                           unsignedValue: 1
                     6:
                        type: Unsigned
                        value:
                           unsignedValue: 0
         options:
            0:
               type: Bool
               value:
                  boolValue: 1
            1:
               type: Bool
               value:
                  boolValue: 1
            2:
               type: Bool
               value:
                  boolValue: 1
            3:
               type: Bool
               value:
                  boolValue: 1
            4:
               type: Bool
               value:
                  boolValue: 0
topbarData:
   zones:
      4:
         widgetName: "Radio Info"
         widgetData:
            options:
               0:
                  type: Color
                  value:
                     color: 0xF04030
               1:
                  type: Color
                  value:
                     color: 0xF8C000
               2:
                  type: Color
                  value:
                     color: 0x48AC50
      5:
         widgetName: "Date Time"
         widgetData:
            options:
               0:
                  type: Color
                  value:
                     color: COLIDX1
topbarWidgetWidth:
""")
    for i in range(6):
        out.append(f"   {i}:\n      val: 1\n")
    out.append('view: 0\nmodelRegistrationID: ""\ncustomSwitches: \n')
    out += [custom_switch(n) for n in range(1, 7)]
    out.append("""cfsGroupOn:
   1:
      v: 0
   2:
      v: 0
   3:
      v: 0
usbJoystickExtMode: 0
usbJoystickIfMode: JOYSTICK
usbJoystickCircularCut: 0
radioThemesDisabled: GLOBAL
radioGFDisabled: GLOBAL
radioTrainerDisabled: GLOBAL
modelHeliDisabled: GLOBAL
modelFMDisabled: GLOBAL
modelCurvesDisabled: GLOBAL
modelGVDisabled: GLOBAL
modelLSDisabled: GLOBAL
modelSFDisabled: GLOBAL
modelCustomScriptsDisabled: GLOBAL
modelTelemetryDisabled: GLOBAL
""")
    return "".join(out)


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    text = build()
    OUT.write_bytes(text.replace("\n", "\r\n").encode("ascii"))   # CRLF, no BOM: as the radio writes its own
    print("wrote %s  (%d bytes, %d mixes, %d sensors, RX number %d)"
          % (OUT.relative_to(ROOT), len(text), len(MIXES), len(SENSORS), RX_NUMBER))
    return 0


if __name__ == "__main__":
    sys.exit(main())
