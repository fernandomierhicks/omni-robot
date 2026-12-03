"""realsense_node: the real D435 as the sim's bridge publishes it (Dec 1; the robot's depth, nothing else yet).

Publishes  /d435/depth/image_rect_raw   sensor_msgs/Image 16UC1, millimetres (the D435's 1 mm depth unit), the
                                        frame d435_depth_optical_frame, stamped when the frame arrives (system clock)
           /d435/depth/camera_info      sensor_msgs/CameraInfo: the stream's own intrinsics (fx, fy, cx, cy)
           /d435/color/image_raw        sensor_msgs/Image rgb8, only with color:=true (the height map's catalog crops;
                                        the colour is NOT registered to the depth here)
           /d435/status                 std_msgs/String JSON at 1 Hz: running, fps, frames, last error

What reads it: omni_arm's height_map (the fused height map, drops and speed limits for Nav2: design.md 4.5).

pyrealsense2 (PyPI's aarch64 wheel, V4L backend: no librealsense build, no udev rules) isn't in ROS's Python: on the Pi it
is in ~/.venvs/rs, and the launch file adds that venv's site-packages to PYTHONPATH (or pyrealsense2 is installed where
ROS's Python can see it). One process can hold the camera: the console's See > Cameras page (camera_snap) lets go 20 s
after its last request, and the robot's step wants it back for good.

Parameters  width, height, fps (depth stream: the D435 does 424x240 and 640x480 at 6 / 15 / 30 fps; the Pi 4 keeps up
            at 6 Hz, which is the height map's rate), color (false), serial ("" = the first D435), emitter (true: the
            IR dot pattern, which the depth wants indoors).
"""

from __future__ import annotations

import json
import threading
import time

import rclpy
from omni_params import Params
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


class RealSenseNode(Node):
    def __init__(self):
        super().__init__("realsense")
        p = Params(self)
        self.w = int(p.number("width", 424, "depth width, px (424 | 640 | 848 | 1280)", (160, 1280)))
        self.h = int(p.number("height", 240, "depth height, px (240 for 424 wide, 480 for 640)", (90, 800)))
        self.fps = int(p.number("fps", 6, "depth frames per second (6 | 15 | 30)", (1, 90)))
        self.color = p.flag("color", False, "also publish the colour image (rgb8, 640x480, not registered to depth)")
        self.serial = p.text("serial", "", "the camera's serial number (\"\": the first one found)")
        self.emitter = p.flag("emitter", True, "the IR dot projector (the depth needs it indoors)")
        self.frame = p.text("frame", "d435_depth_optical_frame", "the depth image's frame_id")
        self.p_depth = self.create_publisher(Image, "/d435/depth/image_rect_raw", 2)
        # latched, as the sim's bridge has it: the height map subscribes transient-local and would hear nothing otherwise
        self.p_info = self.create_publisher(CameraInfo, "/d435/depth/camera_info", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.p_color = self.create_publisher(Image, "/d435/color/image_raw", 1) if self.color else None
        self.p_status = self.create_publisher(String, "/d435/status", 2)
        self.state = dict(running=False, fps=0.0, frames=0, error="starting")
        self.alive = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()
        self.create_timer(1.0, lambda: self.p_status.publish(String(data=json.dumps(self.state))))

    def run(self):
        """Open the camera, publish its frames; on any failure say why and try again in 3 s (a cable pulled, the
        camera in another process's hands)."""
        while self.alive:
            try:
                import pyrealsense2 as rs
            except ImportError as e:
                self.state.update(running=False, error=f"pyrealsense2 isn't importable ({e}): PYTHONPATH?")
                self.get_logger().error(self.state["error"])
                time.sleep(10.0)
                continue
            pipe = rs.pipeline()
            try:
                cfg = rs.config()
                if self.serial:
                    cfg.enable_device(self.serial)
                cfg.enable_stream(rs.stream.depth, self.w, self.h, rs.format.z16, self.fps)
                if self.color:
                    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, self.fps)
                prof = pipe.start(cfg)
                dev = prof.get_device()
                try:
                    dev.first_depth_sensor().set_option(rs.option.emitter_enabled, 1.0 if self.emitter else 0.0)
                except Exception as e:                                       # noqa: BLE001
                    self.get_logger().warn(f"emitter option: {e}")
                intr = prof.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
                info = CameraInfo()
                info.header.frame_id = self.frame
                info.width, info.height = intr.width, intr.height
                info.k = [intr.fx, 0.0, intr.ppx, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 1.0]
                info.p = [intr.fx, 0.0, intr.ppx, 0.0, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
                info.distortion_model = "plumb_bob"
                info.d = [0.0] * 5
                self.get_logger().info(f"D435 {dev.get_info(rs.camera_info.serial_number)} depth {intr.width}x"
                                       f"{intr.height} at {self.fps} Hz, fx {intr.fx:.1f}")
                self.state.update(running=True, error="")
                n, t0 = 0, time.monotonic()
                while self.alive:
                    fr = pipe.wait_for_frames(3000)
                    d = fr.get_depth_frame()
                    if not d:
                        continue
                    stamp = self.get_clock().now().to_msg()
                    m = Image()
                    m.header.stamp, m.header.frame_id = stamp, self.frame
                    m.height, m.width, m.encoding, m.step = d.get_height(), d.get_width(), "16UC1", d.get_width() * 2
                    m.data = bytes(d.get_data())
                    info.header.stamp = stamp
                    self.p_depth.publish(m)
                    self.p_info.publish(info)
                    if self.p_color is not None:
                        c = fr.get_color_frame()
                        if c:
                            cm = Image()
                            cm.header.stamp, cm.header.frame_id = stamp, "d435_color_optical_frame"
                            cm.height, cm.width, cm.encoding = c.get_height(), c.get_width(), "rgb8"
                            cm.step = c.get_width() * 3
                            cm.data = bytes(c.get_data())
                            self.p_color.publish(cm)
                    n += 1
                    if n % 6 == 0:
                        now = time.monotonic()
                        self.state.update(fps=round(6 / max(now - t0, 1e-6), 2), frames=self.state["frames"] + 6)
                        t0 = now
            except Exception as e:                                           # noqa: BLE001  (librealsense's RuntimeError)
                self.state.update(running=False, fps=0.0, error=str(e)[:160])
                self.get_logger().warn(f"D435: {e}; trying again in 3 s")
            finally:
                try:
                    pipe.stop()
                except Exception:                                            # noqa: BLE001
                    pass
            time.sleep(3.0)

    def destroy_node(self):
        self.alive = False
        super().destroy_node()


def main():
    rclpy.init()
    n = RealSenseNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
