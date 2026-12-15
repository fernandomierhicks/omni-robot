"""realsense_node: the real D435 as the sim's bridge publishes it (Dec 1: the robot's depth; Dec 6: colour registered to
it, and the camera on another computer through a TCP bridge).

Publishes  /d435/depth/image_rect_raw   sensor_msgs/Image 16UC1, millimetres (the D435's 1 mm depth unit), the
                                        frame d435_depth_optical_frame, stamped when the frame arrives (system clock)
           /d435/depth/camera_info      sensor_msgs/CameraInfo: the stream's own intrinsics (fx, fy, cx, cy)
           /d435/color/image_raw        sensor_msgs/Image rgb8, only with color:=true: registered to the depth
                                        (librealsense's align: the depth's size, intrinsics and frame, black where the
                                        depth has no point), as every reader wants it (arm_brain's find, ball_track,
                                        height_map's catalog crops); until Dec 6 it was the colour camera's own 640x480
           /d435/status                 std_msgs/String JSON at 1 Hz: running, fps, frames, source, usb, last error

source "" (the camera on this computer): pyrealsense2 (PyPI's aarch64 wheel on the Pi, V4L backend: no librealsense
build, no udev rules) isn't in ROS's Python: on the Pi it is in ~/.venvs/rs, and the launch file adds that venv's
site-packages to PYTHONPATH. One process can hold the camera: the console's See > Cameras page (camera_snap) lets go 20 s
after its last request, and the robot's step wants it back for good.

source tcp:host:port (Dec 6, the arm bench): the frames of characterization/arm/d435_bridge.py, which reads the camera on
the computer it is plugged into (Windows: WSL there has no USB passthrough) and sends them as d435_link.py packs them,
already registered. Width, height, fps, serial and emitter are then the bridge's (its command line), not these.

Asleep (Dec 14, the Pi's CPU): with wake_topic set (std_msgs/Bool, latched: the console's /arm/awake) the camera is
closed until woken (no USB stream, no frames, no CPU); woken it opens in ~2 s, and closes again when the topic goes
false. depth_always (the height map's depth while driving): the depth streams asleep too and only the colour waits for
the wake (the pipeline reopens with or without it). wake_topic "" (the default): streaming always, as before.

Parameters  width, height, fps (depth stream: the D435 does 424x240 and 640x480 at 6 / 15 / 30 fps; the Pi 4 keeps up
            at 6 Hz, which is the height map's rate), color (false), serial ("" = the first D435), emitter (true: the
            IR dot pattern, which the depth wants indoors), source ("" | tcp:host:port), wake_topic (""),
            depth_always (false).
"""

from __future__ import annotations

import array
import json
import socket
import threading
import time

import rclpy
from omni_params import Params
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

from omni_arm import d435_link


def wanted(awake: bool, wake_topic: str, depth_always: bool, color: bool) -> tuple[bool, bool]:
    """(stream at all, with colour) for the wake state: no wake_topic = always, as configured."""
    if not wake_topic:
        return True, color
    return awake or depth_always, color and awake


class RealSenseNode(Node):
    def __init__(self):
        super().__init__("realsense")
        p = Params(self)
        self.w = int(p.number("width", 424, "depth width, px (424 | 640 | 848 | 1280)", (160, 1280)))
        self.h = int(p.number("height", 240, "depth height, px (240 for 424 wide, 480 for 640)", (90, 800)))
        self.fps = int(p.number("fps", 6, "depth frames per second (6 | 15 | 30)", (1, 90)))
        self.color = p.flag("color", False, "also publish the colour image (rgb8, registered to the depth)")
        self.serial = p.text("serial", "", "the camera's serial number (\"\": the first one found)")
        self.emitter = p.flag("emitter", True, "the IR dot projector (the depth needs it indoors)")
        self.frame = p.text("frame", "d435_depth_optical_frame", "the depth image's frame_id")
        self.source = p.text("source", "", "\"\": the D435 on this computer, tcp:host:port: d435_bridge.py's frames "
                             "(the camera on another computer)")
        self.wake_topic = p.text("wake_topic", "", "std_msgs/Bool (latched): the camera streams only while true "
                                 "(the console's /arm/awake), \"\" = always")
        self.depth_always = p.flag("depth_always", False, "with wake_topic: the depth streams asleep too (the height "
                                   "map), only the colour waits for the wake")
        self.awake = not self.wake_topic
        self.wake = threading.Event()                    # set on every change of awake: run() looks again
        if self.wake_topic:
            self.create_subscription(Bool, self.wake_topic, self.on_wake, QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.p_depth = self.create_publisher(Image, "/d435/depth/image_rect_raw", 2)
        # latched, as the sim's bridge has it: the height map subscribes transient-local and would hear nothing otherwise
        self.p_info = self.create_publisher(CameraInfo, "/d435/depth/camera_info", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.p_color = self.create_publisher(Image, "/d435/color/image_raw", 1) if self.color else None
        self.p_status = self.create_publisher(String, "/d435/status", 2)
        self.state = dict(running=False, fps=0.0, frames=0, source=self.source or "local", usb="", error="starting",
                          asleep=False)
        self.alive = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()
        self.create_timer(1.0, lambda: self.p_status.publish(String(data=json.dumps(self.state))))

    def on_wake(self, m: Bool):
        if bool(m.data) != self.awake:
            self.awake = bool(m.data)
            self.get_logger().info("D435 woken" if self.awake else "D435 asleep")
            self.wake.set()

    def want(self) -> tuple[bool, bool]:
        return wanted(self.awake, self.wake_topic, self.depth_always, self.color)

    # -- where the frames come from: each yields (meta, depth mm bytes, registered rgb8 bytes or None) ----------------
    def local_frames(self):
        import pyrealsense2 as rs                                    # ImportError: run() says why
        pipe = rs.pipeline()
        want = self.want()
        color = want[1]
        try:
            cfg = rs.config()
            if self.serial:
                cfg.enable_device(self.serial)
            cfg.enable_stream(rs.stream.depth, self.w, self.h, rs.format.z16, self.fps)
            if color:
                cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, self.fps)
            prof = pipe.start(cfg)
            dev = prof.get_device()
            try:
                dev.first_depth_sensor().set_option(rs.option.emitter_enabled, 1.0 if self.emitter else 0.0)
            except Exception as e:                                       # noqa: BLE001
                self.get_logger().warn(f"emitter option: {e}")
            align = rs.align(rs.stream.depth) if color else None
            intr = prof.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
            try:
                usb = dev.get_info(rs.camera_info.usb_type_descriptor)
            except Exception:                                            # noqa: BLE001
                usb = ""
            meta = dict(w=intr.width, h=intr.height, fx=intr.fx, fy=intr.fy, cx=intr.ppx, cy=intr.ppy, fps=self.fps,
                        serial=dev.get_info(rs.camera_info.serial_number), usb=usb, aligned=bool(color), n=0)
            while self.alive and self.want() == want:                # woken / asleep: run() reopens it
                fr = pipe.wait_for_frames(3000)
                if align is not None:
                    fr = align.process(fr)
                d = fr.get_depth_frame()
                if not d:
                    continue
                c = fr.get_color_frame() if color else None
                meta["n"] += 1
                yield meta, bytes(d.get_data()), (bytes(c.get_data()) if c else None)
        finally:
            try:
                pipe.stop()
            except Exception:                                            # noqa: BLE001
                pass

    def tcp_frames(self, host: str, port: int):
        with socket.create_connection((host, port), timeout=5.0) as s:
            s.settimeout(5.0)                                            # no frame in 5 s: the bridge or camera is gone
            want = self.want()
            while self.alive and self.want() == want:
                yield d435_link.read_frame(s.recv)

    def frames(self):
        if self.source.startswith("tcp:"):
            host, _, port = self.source[4:].rpartition(":")
            return self.tcp_frames(host or "127.0.0.1", int(port))
        if self.source:
            raise ValueError(f"source {self.source!r}: \"\" or tcp:host:port")
        return self.local_frames()

    # -- publishing ----------------------------------------------------------------------------------------------------
    def run(self):
        """Open the source, publish its frames; on any failure say why and try again in 3 s (a cable pulled, the camera
        in another process's hands, the bridge not started)."""
        while self.alive:
            if not self.want()[0]:                                   # asleep: the camera closed until woken
                self.state.update(running=False, fps=0.0, error="", asleep=True)
                self.wake.wait(1.0)
                self.wake.clear()
                continue
            self.state["asleep"] = False
            self.wake.clear()
            try:
                info, n, t0 = None, 0, time.monotonic()
                for meta, depth, color in self.frames():
                    if info is None:
                        info = CameraInfo()
                        info.header.frame_id = self.frame
                        info.width, info.height = int(meta["w"]), int(meta["h"])
                        fx, fy, cx, cy = (float(meta[k]) for k in ("fx", "fy", "cx", "cy"))
                        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
                        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
                        info.distortion_model = "plumb_bob"
                        info.d = [0.0] * 5
                        self.get_logger().info(f"D435 {meta.get('serial', '?')} ({self.state['source']}, USB "
                                               f"{meta.get('usb') or '?'}): depth {info.width}x{info.height} at "
                                               f"{meta.get('fps', '?')} Hz, fx {fx:.1f}"
                                               + (", colour registered" if color is not None else ""))
                        if str(meta.get("usb", "")).startswith("2"):
                            self.get_logger().warn("the D435 is on USB 2: fewer modes and frames; a USB 3 port and "
                                                   "cable give it all")
                        if self.want()[1] and color is None:
                            self.get_logger().warn("color:=true but the source sends no colour (the bridge's --no-color?)")
                        self.state.update(running=True, error="", usb=str(meta.get("usb", "")))
                    stamp = self.get_clock().now().to_msg()
                    m = Image()
                    m.header.stamp, m.header.frame_id = stamp, self.frame
                    m.height, m.width, m.encoding, m.step = info.height, info.width, "16UC1", info.width * 2
                    m.data = array.array("B", depth)          # rclpy's fast path: bytes are checked one by one
                    info.header.stamp = stamp
                    self.p_depth.publish(m)
                    self.p_info.publish(info)
                    if self.p_color is not None and color is not None:
                        cm = Image()
                        cm.header.stamp, cm.header.frame_id = stamp, self.frame      # registered: the depth's frame
                        cm.height, cm.width, cm.encoding, cm.step = info.height, info.width, "rgb8", info.width * 3
                        cm.data = array.array("B", color)
                        self.p_color.publish(cm)
                    n += 1
                    if n % 6 == 0:
                        now = time.monotonic()
                        self.state.update(fps=round(6 / max(now - t0, 1e-6), 2), frames=self.state["frames"] + 6)
                        t0 = now
            except ImportError as e:
                self.state.update(running=False, fps=0.0, error=f"pyrealsense2 isn't importable ({e}): PYTHONPATH?")
                self.get_logger().error(self.state["error"])
                time.sleep(7.0)
            except Exception as e:                                       # noqa: BLE001  (librealsense's RuntimeError, sockets)
                self.state.update(running=False, fps=0.0, error=str(e)[:160])
                self.get_logger().warn(f"D435 ({self.state['source']}): {e}; trying again in 3 s",
                                       throttle_duration_sec=30.0)
            self.wake.wait(3.0)                                      # a wake / sleep (the stream's end) goes on at once

    def destroy_node(self):
        self.alive = False
        super().destroy_node()


def main():
    rclpy.init()
    n = RealSenseNode()
    try:
        from omni_params.spin import spin
        spin(n)                                            # rclpy's EventsExecutor (AGENTS.md)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
