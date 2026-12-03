"""face_node: the robot's status -> the face and the voice (moments.Brain) -> the display (display.py) over TCP; what
the display's microphones heard -> a voice command (commands.py) -> the console (/console/command).

Subscribes /console/status      std_msgs/String JSON (the operator console, 10 Hz): mode, faults, battery, mission,
                                the catch game, the followed person, the localization's health
           /console/schema      std_msgs/String JSON: the map's places (for "go to the kitchen") and the Face tab's
                                settings (face.antics, face.humor, face.preset: the voice, face.voice: its commands)
           /console/events      std_msgs/String JSON: warnings become a short note on the face
           /mcu/state_10hz      omni_interfaces/McuState: the odometry pose (where the ball's track is, for the eyes)
                                and the body twist (the driving antics)
           /face/say            std_msgs/String: text for the robot to say (any node), or JSON {text, mood, act}
                                (the console's Say box: missions.py "say")
           /face/hear           std_msgs/String: text taken as heard by the microphones (the console's "hear": test a
                                voice command without a microphone)
           /face/clip           std_msgs/String JSON {path, caption}: a short WAV to play as it is (the console's Call
                                page: a caller's push-to-talk, saved by the supervisor); sent to the displays whole
Publishes  /face/state          std_msgs/String JSON, 2 Hz: what the face shows (for the console and logs)
           /face/affect         std_msgs/String JSON, 2 Hz: what it feels (affect.Affect.snapshot: its emotion, valence,
                                arousal, mood, the pace its mood allows its driving) and the levels; the console's
                                emotion.nav pace reads it
           /console/events      std_msgs/String JSON: what it heard and what it did about it (source "voice")
Calls      /console/command     omni_interfaces/ConsoleCommand: a voice command's verb, as if clicked on the page; a
                                feeling's body gesture (the console's `express`: it plays it only if that part is free)
Chat (Nov 21): a sentence after its name that isn't a command (or typed on the Face tab) goes to the display as
{"chat": {id, text, context}}; the display asks the PC's chat (chat.py) and sends back {"chat_reply": {...}}.
Serves     TCP port (9881): one JSON line per tick, {"face": {...}, "out": [{"kind": "say"|"sound"|"clip", ...}], "listen":
           bool, "voice": the voice preset (voice.PRESETS)}, plus {"grammar": [...]} when the phrases change, to every display connected (the panel's on the
           robot; the window on Windows in the sim); a display sends back {"heard": text, "conf": 0-1, "echo": bool}
Parameters port, bind (127.0.0.1; the sim: 0.0.0.0 so Windows reaches it through WSL), facing_deg (0: the screen
           faces forward, design.md 12.2), start_display ("auto": in the sim, start the Windows window through WSL's
           interop when ros/omni.sh says where it is; "none" on the robot, where systemd runs the display)
Wall time only (like the console's nodes: no 1 kHz /clock in Python).

Voice commands (the console's Face tab, face.voice): "off" (the microphones stay off), "chat only" (it answers and
stops, nothing else drives it), "on" (follow, catch, go to a place, explore too). A command needs the robot's name
first ("omni, follow me"), or comes within 6 s of the name alone. While it is speaking or playing a sound, only
"stop" is taken (what the microphones hear then is mostly itself; the mic array's echo cancelling does the rest).
"""

from __future__ import annotations

import json
import os
import socket
import subprocess
import time
from dataclasses import replace

CLIP_MAX = 2_000_000                # bytes: a push-to-talk WAV (16 kHz mono: about a minute)

import rclpy
from omni_interfaces.msg import McuState
from omni_interfaces.srv import ConsoleCommand
from omni_params import Params
from omni_params.spin import spin
from rclpy.node import Node
from std_msgs.msg import String

from omni_face.affect import Levels
from omni_face.commands import confirmation, decide, phrases, strip_wake
from omni_face.expression import SOUND_STYLES
from omni_face.moments import Brain, BrainConfig

VOICE_LEVELS = ("off", "chat only", "on")


class FaceNode(Node):
    def __init__(self):
        super().__init__("omni_face")
        p = Params(self)                                   # described parameters (omni_params; robot.yaml)
        self.port = p.number("port", 9881, "the display's TCP port", (1024, 65535))
        bind = p.text("bind", "127.0.0.1", "the address the display server listens on")
        self.brain = Brain(BrainConfig(facing_deg=p.number("facing_deg", 0.0, "deg: which way the face looks on the body",
                                                           (-180.0, 180.0))))
        self.status, self.t_status = None, 0.0
        self.pose, self.vel = None, None
        self.events, self.say = [], []
        self.clips: list = []                       # {"kind": "clip", "wav": base64, "caption"} for the next tick
        self.places: dict = {}
        self.voice = "on"
        self.cfg = dict(gfx=True, snd=True, mirror_gfx=False, mirror_snd=False)   # the Face tab: panel, speaker, mirror
        self.preset = ""                            # who it sounds like (the console's face.preset; "": the display's)
        self.grammar: list = phrases()
        self.n_tick = 0
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.srv.bind((bind, self.port))
            self.srv.listen(4)
            self.srv.setblocking(False)
        except OSError as e:                        # a second stack alongside (another ROS domain): no window of its own
            self.get_logger().warn(f"face: port {self.port} taken ({e}); this stack's face shows nowhere")
            self.srv.close()
            self.srv = None
        self.displays: list = []                    # [socket, bytes received so far]
        self.p_state = self.create_publisher(String, "/face/state", 5)
        self.p_affect = self.create_publisher(String, "/face/affect", 5)
        self.chat_n = 0
        self.chat_pending_until = -1e9              # the voice brain waits for "go" until then
        self.p_events = self.create_publisher(String, "/console/events", 20)
        self.console_cli = self.create_client(ConsoleCommand, "/console/command")
        self.create_subscription(String, "/console/status", self.on_status, 5)
        self.create_subscription(String, "/console/schema", self.on_schema, 2)
        self.create_subscription(String, "/console/events", self.on_event, 20)
        self.create_subscription(McuState, "/mcu/state_10hz", self.on_mcu, 5)
        self.create_subscription(String, "/face/say", self.on_say, 10)
        self.create_subscription(String, "/face/clip", self.on_clip, 5)
        self.create_subscription(String, "/face/hear", lambda m: self.on_heard(m.data, 1.0, False, "typed"), 10)
        self.create_timer(0.1, self.tick)
        self.proc = None
        if p.text("start_display", "auto", "auto: open the display window (Windows, the sim) | off") == "auto" \
                and self.srv is not None:
            self.start_windows_display()
        self.get_logger().info(f"face on tcp {bind}:{self.port}")

    def start_windows_display(self):
        """The sim: the face's window on Windows (native drawing and sound), like the MuJoCo view."""
        py, script = os.environ.get("OMNI_WIN_PY"), os.environ.get("OMNI_WIN_FACE")
        if not (py and script and os.path.exists(py)):
            self.get_logger().info("face: run ros/tools/face_view.py on Windows to see and hear it")
            return
        out = open("/tmp/omni_face_view.log", "w")
        extra = os.environ.get("OMNI_FACE_ARGS", "").split()          # e.g. "--scale 1.25 --mute --listen none"
        self.proc = subprocess.Popen([py, "-u", script, "--port", str(self.port), *extra], stdout=out,
                                     stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        self.get_logger().info("face window starting on Windows (log /tmp/omni_face_view.log)")

    # -- inputs ---------------------------------------------------------------------------------------------------
    def on_status(self, m: String):
        try:
            self.status, self.t_status = json.loads(m.data), time.monotonic()
        except ValueError:
            pass

    def on_schema(self, m: String):
        """The map's places and the Face tab's settings."""
        try:
            sc = json.loads(m.data)
        except ValueError:
            return
        self.places = dict(sc.get("places") or {})
        vals = {s["key"]: s.get("value") for s in sc.get("settings") or [] if isinstance(s, dict) and "key" in s}
        if vals.get("face.antics") and vals["face.antics"] != self.brain.c.antics:
            self.brain.c = replace(self.brain.c, antics=str(vals["face.antics"]))
        if isinstance(vals.get("face.humor"), (int, float)) and vals["face.humor"] != self.brain.c.humor:
            self.brain.c = replace(self.brain.c, humor=float(vals["face.humor"]))
        if vals.get("face.preset"):
            self.preset = str(vals["face.preset"])
        for k, key in (("gfx", "face.gfx"), ("snd", "face.snd"), ("mirror_gfx", "face.mirror_gfx"),
                       ("mirror_snd", "face.mirror_snd")):
            if isinstance(vals.get(key), bool):
                self.cfg[k] = vals[key]
        if vals.get("face.voice") in VOICE_LEVELS:
            self.voice = vals["face.voice"]
        self.brain.levels = Levels.from_settings(vals, self.brain.levels)     # the console's Emotion settings
        if vals.get("emotion.sound_style") in SOUND_STYLES:
            self.brain.sound_style = vals["emotion.sound_style"]
        g = phrases(self.places)
        if g != self.grammar:
            self.grammar = g
            self.send_all(dict(grammar=g))

    def on_event(self, m: String):
        try:
            ev = json.loads(m.data)
        except ValueError:
            return
        if ev.get("source") != "voice":             # our own
            self.events.append(ev)

    def on_mcu(self, m: McuState):
        self.pose = (m.x, m.y, m.yaw)
        self.vel = (m.vx, m.vy, m.wz)

    def on_say(self, m: String):
        d = m.data.strip()
        if d.startswith("{"):
            try:
                req = dict(json.loads(d))
                self._pending(req.pop("pending", None))   # the voice brain's plan, said later: it waits for "go"
                self.say.append(req)
                return
            except (ValueError, TypeError):
                pass
        self.say.append(d)

    def _pending(self, seconds):
        """The voice brain (brain.py) proposed a plan: for `seconds` a bare "go" / "no" goes to it."""
        try:
            s = float(seconds or 0.0)
        except (TypeError, ValueError):
            return
        if s > 0:
            self.chat_pending_until = time.monotonic() + min(60.0, s)

    def on_clip(self, m: String):
        """A caller's push-to-talk: the WAV file's bytes go to the displays (which may be another machine: the sim's
        window on Windows), played as they are, at a caller's priority."""
        import base64
        try:
            d = json.loads(m.data)
            path = str(d["path"])
            if not path.endswith(".wav") or os.path.getsize(path) > CLIP_MAX:
                raise ValueError("not a WAV, or too long")
            with open(path, "rb") as f:
                wav = base64.b64encode(f.read()).decode()
        except (ValueError, KeyError, OSError, TypeError) as e:
            self.get_logger().warn(f"/face/clip: {e}")
            return
        self.clips.append(dict(kind="clip", wav=wav, caption=str(d.get("caption", ""))[:80], prio=3))

    # -- what it heard ------------------------------------------------------------------------------------------
    def ask_chat(self, now: float, rest: str, source: str):
        """A sentence for the PC's chat / voice brain (chat.py, brain.py), through the display."""
        self.chat_n += 1
        self.brain.on_heard(now, rest)
        self.brain.thinking(now)
        ctx = dict(self.brain.chat_context(now), voice=self.voice)
        self.send_all(dict(chat=dict(id=self.chat_n, text=rest, context=ctx)))
        self.emit("info", f"Heard “{rest}” ({source}): asking my chat")

    def on_heard(self, text: str, conf: float, echo: bool, source: str = "mic"):
        now = time.monotonic()
        yn = confirmation(text) if now < self.chat_pending_until and not echo and conf >= 0.55 else None
        if yn is not None and self.displays:
            # the voice brain waits for an answer to its plan: "go" / "no", with or without the name ("stop" also
            # stops the robot below, as always)
            self.chat_pending_until = -1e9
            self.ask_chat(now, yn, source)
            if yn == "yes" or strip_wake(text)[1] not in ("stop",):
                return
        action, rest, intent = decide(text, conf, echo, self.brain.listening(now), self.places, self.voice)
        if action == "ignore":
            return                                  # not meant for it, or its own voice
        if action == "wake":
            self.brain.on_wake(now)
            return
        if action == "unknown" and rest and conf >= 0.55 and not echo and self.displays:
            self.ask_chat(now, rest, source)        # anything after its name it doesn't know: the voice brain (the PC)
            return
        if action == "unknown":
            self.brain.on_unknown(now, rest)
            self.emit("info", f"Heard “{rest}” ({source}): not a command I know")
            return
        self.brain.on_heard(now, rest)
        if action == "chat":
            self.brain.answer(now, intent)
            self.emit("info", f"Heard “{rest}” ({source}): {intent.name}")
            return
        if action == "refused":
            self.brain.answer(now, intent, False, "Voice driving is off in the console.")
            self.emit("info", f"Heard “{rest}” ({source}): {intent.name} not allowed (voice commands: chat only)")
            return
        args = dict(intent.args)
        if intent.verb == "goto":
            name = args.pop("place")
            x, y, yaw = (list(self.places.get(name) or [0.0, 0.0, 0.0]) + [0.0])[:3]
            args = dict(x=x, y=y, yaw=yaw, name=name)
        if not self.console_cli.service_is_ready():
            self.brain.answer(now, intent, False, "My console isn't running.")
            return
        args["by"] = "voice"                       # the console's activity history: who started it
        fut = self.console_cli.call_async(ConsoleCommand.Request(verb=intent.verb, args=json.dumps(args)))

        def done(f):
            r = f.result()
            ok, msg = (r.ok, r.message) if r is not None else (False, "no reply")
            self.brain.answer(time.monotonic(), intent, ok, "" if ok else msg)
            self.emit("info" if ok else "warn", f"Heard “{rest}” ({source}): {intent.verb}"
                      + (f" {json.dumps(intent.args)}" if intent.args else "") + f": {msg}")
        fut.add_done_callback(done)

    def emit(self, level: str, text: str):
        self.p_events.publish(String(data=json.dumps(dict(t=time.time(), level=level, text=text, source="voice"))))

    # -- the displays -------------------------------------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        status = self.status if now - self.t_status < 2.0 else None
        st, outs = self.brain.update(now, status, self.pose, self.events, self.say, self.vel)
        self.events, self.say = [], []
        d = st.as_dict()
        for o in outs:
            if o.kind == "say":
                self.get_logger().info(f"says: {o.value}")
            elif o.kind == "express":
                self.express(o.value)
        outs = [o for o in outs if o.kind != "express"]           # the body's: the console's, not the display's
        self.accept()
        self.read_displays()
        self.send_all(dict(face=d, out=[o.as_dict() for o in outs] + self.clips,
                           listen=self.voice != "off" and status is not None, voice=self.preset, cfg=self.cfg))
        self.clips = []
        self.n_tick += 1
        if self.n_tick % 5 == 0:
            self.p_state.publish(String(data=json.dumps(d)))
            if self.brain.affect is not None:
                a = dict(self.brain.affect.snapshot(now), on=self.brain.levels.on, levels={
                    k: self.brain.levels.level(k) for k in ("speech", "sounds", "face", "base", "arm")},
                    nav=self.brain.levels.nav_ok())
                self.p_affect.publish(String(data=json.dumps(a)))

    def express(self, value: str):
        """A feeling's body gesture: the console plays it if that part of the robot is free (its `express`)."""
        if not self.console_cli.service_is_ready():
            return
        try:
            args = dict(json.loads(value), by="face")
        except (ValueError, TypeError):
            return
        fut = self.console_cli.call_async(ConsoleCommand.Request(verb="express", args=json.dumps(args)))
        fut.add_done_callback(lambda f: f.result() is not None and f.result().ok and
                              self.get_logger().info(f"body: {f.result().message}"))

    def send_all(self, obj):
        line = (json.dumps(obj) + "\n").encode()
        for c in list(self.displays):
            try:
                c[0].sendall(line)
            except OSError:
                self.drop(c)

    def drop(self, c):
        if c in self.displays:
            self.displays.remove(c)
        c[0].close()

    def read_displays(self):
        """What the displays heard: {"heard": text, "conf": 0-1, "echo": bool}, one JSON line each."""
        for c in list(self.displays):
            try:
                c[0].setblocking(False)
                data = c[0].recv(65536)
                c[0].settimeout(0.2)
            except (BlockingIOError, socket.timeout):
                c[0].settimeout(0.2)
                continue
            except OSError:
                self.drop(c)
                continue
            if not data:
                self.drop(c)
                continue
            c[1] += data
            while b"\n" in c[1]:
                line, c[1] = c[1].split(b"\n", 1)
                try:
                    m = json.loads(line)
                    if "heard" in m:
                        self.get_logger().info(f"heard: {m['heard']} ({float(m.get('conf', 0)):.2f})")
                        self.on_heard(str(m["heard"]), float(m.get("conf", 0.0)), bool(m.get("echo")))
                    if isinstance(m.get("chat_reply"), dict):
                        r = m["chat_reply"]
                        self._pending(r.get("pending"))      # its plan waits for "go"
                        self.brain.chat_reply(time.monotonic(), r)
                        self.emit("warn" if r.get("error") else "info",
                                  f"Chat: “{r.get('say', '')}” ({r.get('emotion', '')})"
                                  + (f" [{r['error']}]" if r.get("error") else ""))
                except (ValueError, TypeError):
                    pass

    def accept(self):
        while self.srv is not None:
            try:
                c, addr = self.srv.accept()
            except BlockingIOError:
                return
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c.settimeout(0.2)                       # a stalled display is dropped, never the node
            self.displays.append([c, b""])
            c.sendall((json.dumps(dict(grammar=self.grammar)) + "\n").encode())
            self.get_logger().info(f"display connected from {addr[0]}")

    def destroy_node(self):
        for c in self.displays:
            c[0].close()
        if self.srv is not None:
            self.srv.close()                        # the window stays: it says the software stopped, then reconnects
        super().destroy_node()


def main():
    rclpy.init()
    node = FaceNode()
    try:
        spin(node)                                    # EventsExecutor (omni_params)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
