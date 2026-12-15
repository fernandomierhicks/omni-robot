"""vio_view (design.md 4.15, proposal; with vio:=true): the VIO pair's frames and their annotations for the console's
VIO page. Nothing runs while nobody watches: the cameras are subscribed only while /vio/view/overlay or one of the
frames has a subscriber (the page, web_video_server), and dropped 5 s after the last one leaves.

Each analysed pair (at most hz a second) goes out as two JPEGs and one JSON overlay published back to back, so the page
draws the overlay on the frame it belongs to; the overlay carries the frame's stamp and seq (omni_vio.view for what
is in it). The tracks, corners and stereo checks are this node's own look at the images (OpenCV), for troubleshooting;
OpenVINS's own features (points_msckf, points_slam) are projected from its pose (poseimu) through the robot's frames.

Subscribes  left_topic, right_topic (sensor_msgs/Image, mono8 | rgb8 | bgr8) and their camera_info, TF base_link ->
            both cameras and the IMU, /ov_msckf/poseimu, /ov_msckf/points_msckf, /ov_msckf/points_slam
Publishes   /vio/view/left/compressed, /vio/view/right/compressed (sensor_msgs/CompressedImage, JPEG, width px wide;
            web_video_server's ros_compressed passes them on as they are)
            /vio/view/overlay (std_msgs/String JSON: omni_vio.view.StereoView.frame + stamp, scale, ms)
"""
from __future__ import annotations

import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from omni_params import Params
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from omni_vio.frames import inv, transform
from omni_vio.view import Cam, StereoView, ViewConfig
from omni_vio.vio_node import IMUS, stamp_s

try:
    import cv2
except ImportError:
    cv2 = None


def to_grey(m: Image) -> np.ndarray | None:
    ch = {"mono8": 1, "rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(m.encoding)
    if ch is None:
        return None
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, : m.width * ch]
    if ch == 1:
        return a.copy()
    a = a.reshape(m.height, m.width, ch)
    code = {"rgb8": cv2.COLOR_RGB2GRAY, "bgr8": cv2.COLOR_BGR2GRAY, "rgba8": cv2.COLOR_RGBA2GRAY,
            "bgra8": cv2.COLOR_BGRA2GRAY}[m.encoding]
    return cv2.cvtColor(a, code)


class ViewNode(Node):
    def __init__(self):
        super().__init__("vio_view")
        p = Params(self)
        self.topics = (p.text("left_topic", "/vio_cam/left/image_raw", "the left camera's images"),
                       p.text("right_topic", "/vio_cam/right/image_raw", "the right camera's images"))
        imu = p.text("imu", "camera", "the IMU OpenVINS runs on (vio_monitor's imu): its frame carries VIO's pose")
        self.imu_frame = IMUS[imu][1] if imu in IMUS else "vio_imu"
        self.hz = p.number("hz", 10.0, "frame pairs analysed a second at most, while watched", (0.5, 60.0),
                           live=self, attr="hz")
        self.width = int(p.number("width", 640, "px: the JPEGs' width (the overlay stays in the camera's pixels)",
                                  (160, 2560)))
        self.quality = int(p.number("quality", 70, "JPEG quality", (10, 100), live=self, attr="quality"))
        c = ViewConfig()
        c.fast_threshold = int(p.number("fast_threshold", 20, "FAST's threshold (OpenVINS's: vio_monitor's)", (1, 100),
                                        live=c, attr="fast_threshold"))
        c.histogram = p.text("histogram", "HISTOGRAM", "OpenVINS's preprocessing (vio_monitor's): NONE | HISTOGRAM | CLAHE")
        c.max_tracks = int(p.number("max_tracks", 150, "the page's KLT tracks on the left image", (10, 1000),
                                    live=c, attr="max_tracks"))
        c.epi_px = p.number("epi_px", 2.0, "px off the epipolar line above which a stereo match is rejected",
                            (0.1, 50.0), live=c, attr="epi_px")
        self.cfg = c
        self.view = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.infos = [None, None]
        self.imgs = [None, None]           # the latest (stamp s, Image) of each camera
        self.T_l_imu = None
        self.poses = []                    # (stamp, T_g_imu)
        self.points = {"msckf": np.zeros((0, 3)), "slam": np.zeros((0, 3))}
        self.subs = []
        self.t_watched = 0.0
        self.t_last = 0.0
        for k, t in enumerate(self.topics):
            info = t.rsplit("/", 1)[0] + "/camera_info"
            self.create_subscription(CameraInfo, info, lambda m, k=k: self.infos.__setitem__(k, m), 2)
        self.create_subscription(PoseWithCovarianceStamped, "/ov_msckf/poseimu", self.on_pose, 10)
        self.create_subscription(PointCloud2, "/ov_msckf/points_msckf", lambda m: self.on_points("msckf", m), 2)
        self.create_subscription(PointCloud2, "/ov_msckf/points_slam", lambda m: self.on_points("slam", m), 2)
        self.p_img = [self.create_publisher(CompressedImage, f"/vio/view/{s}/compressed", 2) for s in ("left", "right")]
        self.p_overlay = self.create_publisher(String, "/vio/view/overlay", 2)
        self.create_timer(1.0, self.on_watch_tick)
        if cv2 is None:
            self.get_logger().error("vio_view needs OpenCV (python3-opencv): the VIO page gets no frames")

    # -- only while watched -----------------------------------------------------------------------------------------
    def watched(self) -> bool:
        return (self.p_overlay.get_subscription_count() + sum(p.get_subscription_count() for p in self.p_img)) > 0

    def on_watch_tick(self):
        now = time.monotonic()
        if cv2 is not None and self.watched():
            self.t_watched = now
            if not self.subs:
                self.subs = [self.create_subscription(Image, t, lambda m, k=k: self.on_image(k, m),
                                                      qos_profile_sensor_data) for k, t in enumerate(self.topics)]
                self.get_logger().info("vio_view: watched, analysing the pair")
        elif self.subs and now - self.t_watched > 5.0:
            for s in self.subs:
                self.destroy_subscription(s)
            self.subs = []
            self.imgs = [None, None]
            if self.view is not None:
                self.view.reset()
            self.get_logger().info("vio_view: nobody watching, the cameras dropped")

    # -- inputs -----------------------------------------------------------------------------------------------------
    def on_pose(self, m: PoseWithCovarianceStamped):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        self.poses.append((stamp_s(m.header.stamp), transform((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))))
        del self.poses[:-40]

    def on_points(self, name: str, m: PointCloud2):
        if not self.subs:
            return
        a = point_cloud2.read_points_numpy(m, field_names=("x", "y", "z"), skip_nans=True)
        self.points[name] = np.asarray(a, float).reshape(-1, 3)

    def on_image(self, k: int, m: Image):
        self.imgs[k] = (stamp_s(m.header.stamp), m)
        L, R = self.imgs
        if L is None or R is None or abs(L[0] - R[0]) > 1e-3:
            return
        now = time.monotonic()
        if now - self.t_last < 1.0 / self.hz:
            return
        if self.view is None and not self.make_view(L[1].header.frame_id, R[1].header.frame_id):
            return
        self.t_last = now
        self.process(L, R)

    def make_view(self, f_l: str, f_r: str) -> bool:
        if None in self.infos:
            return False
        try:
            tl = self.tf.lookup_transform("base_link", f_l or self.infos[0].header.frame_id, Time())
            tr = self.tf.lookup_transform("base_link", f_r or self.infos[1].header.frame_id, Time())
            ti = self.tf.lookup_transform("base_link", self.imu_frame, Time())
        except Exception:                                   # noqa: BLE001 (TF not there yet)
            return False
        T = [transform((x.transform.translation.x, x.transform.translation.y, x.transform.translation.z),
                       (x.transform.rotation.x, x.transform.rotation.y, x.transform.rotation.z, x.transform.rotation.w))
             for x in (tl, tr, ti)]
        T_b_l, T_b_r, T_b_imu = T
        cams = [Cam.from_info(i.k, list(i.d), i.width, i.height, i.distortion_model) for i in self.infos]
        self.view = StereoView(self.cfg, cams[0], cams[1], inv(T_b_r) @ T_b_l)
        self.T_l_imu = inv(T_b_l) @ T_b_imu
        return True

    def pose_at(self, st: float):
        best = min(self.poses, key=lambda e: abs(e[0] - st), default=None)
        return best[1] if best is not None and abs(best[0] - st) < 0.1 else None

    # -- one pair -----------------------------------------------------------------------------------------------------
    def process(self, L, R):
        t0 = time.perf_counter()
        gl, gr = to_grey(L[1]), to_grey(R[1])
        if gl is None or gr is None:
            return
        T_g_imu = self.pose_at(L[0])
        T_cl_g = None if T_g_imu is None else self.T_l_imu @ inv(T_g_imu)
        out = self.view.frame(gl, gr, T_cl_g, self.points if T_cl_g is not None else None)
        scale = self.width / gl.shape[1]
        for k, (g, m) in enumerate(((gl, L[1]), (gr, R[1]))):
            if not self.p_img[k].get_subscription_count():
                continue
            img = g if abs(scale - 1) < 1e-3 else cv2.resize(g, (self.width, round(g.shape[0] * scale)),
                                                              interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                c = CompressedImage()
                c.header, c.format, c.data = m.header, "jpeg", buf.tobytes()
                self.p_img[k].publish(c)
        out.update(stamp=round(L[0], 4), pose=T_cl_g is not None, ms=round((time.perf_counter() - t0) * 1e3, 1),
                   hz=self.hz)
        self.p_overlay.publish(String(data=json.dumps(out, separators=(",", ":"))))


def main():
    rclpy.init()
    node = ViewNode()
    try:
        from omni_params.spin import spin
        spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
