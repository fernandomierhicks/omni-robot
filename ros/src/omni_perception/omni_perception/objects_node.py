"""objects: what a camera sees, by name and place, for missions, the AI and the console (design.md 4.16; objects.py).

One node per camera (objects_<camera>: d435, front, ...). A pretrained detector (no training: the classes its model
ships with; default Open Images V7's 600 and COCO's 80, merged) names the things in the camera's frames; the depth
registered to them (the D435's) or the floor under them places each in the base frame; ObjectTracker keeps them in
odom with ids.

Where it runs (backend, live): "auto" (the PC's GPU while its detect_server is connected, else here), "pc" (the PC's
only: frames wait for it), "robot" (here, onnxruntime on the CPU). The PC dials this node (detect_link.py: port);
in the sim the node starts the PC's server on Windows itself (OMNI_WIN_DETECT_PY from ros/omni.sh).

Subscribes image_topic        sensor_msgs/Image (rgb8 / bgr8 / mono8) or, ending in /compressed, CompressedImage
           depth_topic        sensor_msgs/Image 16UC1 mm (or 32FC1 m), registered to the image ("" = none: the floor)
           scan_topic         sensor_msgs/LaserScan: ranges for boxes neither places (a person boxed to the hips)
           info_topic         sensor_msgs/CameraInfo of the image (the D435's colour shares its depth's)
           /tf                base_link -> the image's frame, fixed_frame -> base_link, map -> fixed_frame
Publishes  /objects/<camera>                 std_msgs/String JSON per frame searched: {t, camera, frame, objects:
                                             [ObjectTracker.report: id, label, kind, score, alts, x, y, z (odom), map_x,
                                             map_y, size, base_x, base_y, range, bearing_deg, in_view, box, ...],
                                             status: {backend in use, models, ms, rates, the PC link, labels seen}}
           /objects/<camera>/view/compressed  sensor_msgs/CompressedImage: the frame (JPEG, view_width wide), and
           /objects/<camera>/view/overlay     std_msgs/String JSON: its boxes (objects.overlay), both only while watched
           (the console's Objects page; never through rosbridge for the picture: web_video_server)

Parameters (omni_params; robot values in omni_bringup/config/robot.yaml objects_<camera>): see __init__.
"""

from __future__ import annotations

import collections
import json
import math
import os
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from omni_params import Params
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from omni_perception import objects as ob
from omni_perception.people_node import _matrix, _yaw, model_path
from omni_perception.people_vision import Camera

STALE_S = 1.0                   # an image older than this on arrival at the worker is not searched
DEPTH_SKEW_S = 0.12             # a depth frame used with an image at most this far apart
SCAN_SKEW_S = 0.5               # the lidar's returns (kept in odom, so the robot's motion is taken out) this far apart
WINDOW_S = 10.0                 # the status's rates and times: over the last this many seconds
HEARTBEAT_S = 1.0               # s without a frame searched: /objects/<camera> says why (off, no frames)
ERROR_S = 30.0                  # s an error stays in the status
MODELS = "yolov8s-oiv7,yolo11s"  # Open Images V7 (600 classes) and COCO (80), merged
IGNORE = ",".join(ob.IGNORE)


def to_rgb(m):
    """sensor_msgs Image (rgb8 / bgr8 / rgba8 / bgra8 / mono8) or CompressedImage -> H x W x 3 RGB uint8, or None"""
    import cv2
    if isinstance(m, CompressedImage):
        bgr = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        return None if bgr is None else np.ascontiguousarray(bgr[:, :, ::-1])
    ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(m.encoding)
    if ch is None:
        return None
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * ch].reshape(m.height, m.width, ch)
    if ch == 1:
        return np.repeat(a, 3, axis=2)
    a = a[:, :, :3]
    return np.ascontiguousarray(a[:, :, ::-1] if m.encoding.startswith("bgr") else a)


def to_depth(m: Image):
    """(depth array, metres per unit) from 16UC1 (mm) or 32FC1 (m), or None"""
    if m.encoding in ("16UC1", "mono16"):
        return np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.step // 2)[:, :m.width], 0.001
    if m.encoding == "32FC1":
        a = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        return np.nan_to_num(a, nan=0.0, posinf=0.0), 1.0
    return None


class ObjectsNode(Node):
    def __init__(self):
        super().__init__("objects")
        p = Params(self)
        self.camera = p.text("camera", "d435", "the camera's name: the topics are /objects/<camera>")
        self.image_topic = p.text("image_topic", "/d435/color/image_raw", "the camera's frames (/compressed: JPEG)")
        self.depth_topic = p.text("depth_topic", "/d435/depth/image_rect_raw",
                                  "depth registered to the frames (\"\" = none: things placed on the floor)")
        self.info_topic = p.text("info_topic", "/d435/depth/camera_info", "the frames' camera_info")
        self.scan_topic = p.text("scan_topic", "/scan", "the lidar: ranges for boxes the depth and the floor can't "
                                 "place (a person boxed to the hips; \"\" = none)")
        self.models = p.text("models", MODELS, "the detectors, merged (names in model_dir, or .onnx "
                             "paths): Open Images V7 (600 classes) and COCO (80)", live=self, attr="models")
        self.model_dir = p.text("model_dir", "", "where the models are (\"\" = $OMNI_MODEL_DIR or ~/.omni_robot/models)")
        self.backend = p.text("backend", "auto", "auto (the PC's GPU when connected, else here) | pc | robot",
                              live=self, attr="backend")
        port = p.number("port", 9886, "the TCP port the PC's detect_server dials (one per camera)", (1024, 65535))
        self.start_pc = p.flag("start_pc_server", True, "in the sim: start the PC's detect_server on Windows "
                               "(OMNI_WIN_DETECT_PY)")
        self.pc_timeout = p.number("pc_timeout", 0.5, "s: a frame the PC hasn't answered by then drops the link "
                                   "(it is detected here)", (0.05, 5.0))
        self.threads = p.number("threads", 2, "onnxruntime's threads here", (1, 16))
        self.dt = p.number("rate", 5.0, "Hz: frames searched at most", (0.2, 30.0), live=self, attr="dt",
                           convert=lambda hz: 1.0 / max(float(hz), 0.2))
        self.min_score = p.number("min_score", 0.3, "a box's least score", (0.05, 0.95), live=self)
        self.nms_iou = p.number("nms_iou", 0.5, "boxes overlapping more are one thing (across labels and models)",
                                (0.1, 0.95), live=self)
        self.allow = p.text("allow", "", "only these labels (comma-separated, case ignored; \"\" = all)", live=self)
        self.ignore = p.text("ignore", IGNORE, "never these labels (body parts, clothes, rooms)",
                             live=self)
        self.fixed = p.text("fixed_frame", "odom", "the frame things are tracked in")
        self.map_frame = p.text("map_frame", "map", "their places are also given in this frame when TF has it")
        self.enabled = p.flag("enabled", True, "search frames (off: the node idles)", live=self)
        self.view_w = p.number("view_width", 640, "px: the page's JPEG width", (160, 1920), live=self, attr="view_w")
        self.quality = p.number("view_quality", 75, "the page's JPEG quality", (10, 100), live=self, attr="quality")
        tr = ob.ObjectTracker()
        self.tracker = tr
        tr.memory_s = p.number("memory_s", 60.0, "s: a thing out of view is remembered this long", (1.0, 3600.0),
                               live=tr, attr="memory_s")
        tr.person_memory_s = p.number("person_memory_s", 4.0, "s: a person out of view (they walk off)",
                                      (0.5, 120.0), live=tr, attr="person_memory_s")
        tr.miss_frames = p.number("miss_frames", 4, "frames in view and not seen in a row that end a track", (1, 100),
                                  live=tr, attr="miss_frames")
        tr.small_h = p.number("small_h", 0.25, "m: a thing whose top is under this and ...", (0.05, 1.0), live=tr,
                              attr="small_h")
        tr.small_w = p.number("small_w", 0.3, "m: ... narrower than this is small (Pick)", (0.05, 1.0), live=tr,
                              attr="small_w")

        self.dets = {}                                   # model name -> ob.Detector (here)
        self.det_err = {}
        self.link = None
        try:
            from omni_perception.detect_link import DetectLink
            self.link = DetectLink(port, timeout=self.pc_timeout, log=self.get_logger().info,
                                   start_server=self.start_pc)
        except OSError as e:
            self.get_logger().warn(f"objects: no link for the PC's GPU (port {port}: {e}); detecting here")
        self.K, self.wh = None, None
        self.img, self.depths = None, collections.deque(maxlen=6)
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.T_cam, self.cam_frame = None, ""
        self.seq = 0
        self.hist = collections.deque()                  # (t, ms, backend, age, raw, kept)
        self.labels_seen = collections.Counter()
        self.last_backend, self.last_error, self.t_error = "", "", -math.inf
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        base = f"/objects/{self.camera}"
        self.p_obj = self.create_publisher(String, base, 5)
        self.p_view = self.create_publisher(CompressedImage, f"{base}/view/compressed", 2)
        self.p_overlay = self.create_publisher(String, f"{base}/view/overlay", 5)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, 5)
        if self.image_topic.endswith("/compressed"):
            self.create_subscription(CompressedImage, self.image_topic, self.on_image, qos_profile_sensor_data)
        else:
            self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        if self.depth_topic:
            self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)
        self.scan, self.laser = None, None               # (t, N x 2 returns in fixed_frame)
        if self.scan_topic:
            self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.t_next, self.t_pub, self.t_img = 0.0, time.monotonic(), -math.inf
        self.create_timer(0.02, self.tick)
        threading.Thread(target=self.worker, daemon=True).start()
        self.get_logger().info(f"objects ({self.camera}): {self.image_topic}"
                               + (f" + depth {self.depth_topic}" if self.depth_topic else " (no depth: floor points)")
                               + (f", lidar {self.scan_topic}" if self.scan_topic else "")
                               + f", models {self.models}, backend {self.backend}")

    # -- inputs ----------------------------------------------------------------------------------------------------------
    def on_info(self, m: CameraInfo):
        self.K, self.wh = (m.k[0], m.k[4], m.k[2], m.k[5]), (m.width, m.height)

    def on_image(self, m):
        with self.lock:
            self.img = (m, time.monotonic())
            self.t_img = self.img[1]

    def on_depth(self, m: Image):
        with self.lock:
            self.depths.append(m)

    def on_scan(self, m: LaserScan):
        """the returns, kept in fixed_frame (the frame's own pose brings them back to the base: the robot moves)"""
        if self.laser is None:
            tr = self._lookup("base_link", m.header.frame_id or "laser")
            if tr is None:
                return
            self.laser = (tr.translation.x, tr.translation.y, _yaw(tr.rotation))
        stamp = Time.from_msg(m.header.stamp)
        tr = self._lookup(self.fixed, "base_link", stamp)
        if tr is None:
            return
        pts = ob.scan_points(m.ranges, m.angle_min, m.angle_increment, self.laser, (m.range_min, m.range_max))
        x, y, yaw = tr.translation.x, tr.translation.y, _yaw(tr.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        odom = np.stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]], 1)
        with self.lock:
            self.scan = (stamp.nanoseconds * 1e-9, odom)

    def _scan_in_base(self, ts: float, pose):
        """the newest scan's returns in the base frame at the image's pose, if the scan is within SCAN_SKEW_S"""
        with self.lock:
            sc = self.scan
        if sc is None or pose is None or abs(sc[0] - ts) > SCAN_SKEW_S:
            return None
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = sc[1][:, 0] - x, sc[1][:, 1] - y
        return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)

    def tick(self):
        now = time.monotonic()
        if now - self.t_pub > HEARTBEAT_S:               # off, or no frames: still say so (the page, the console)
            self.t_pub = now
            if not self.enabled:
                why = "off"
            elif now - self.t_img > 2.0:
                why = f"no frames from {self.image_topic}"
            elif self.K is None:
                why = f"no camera_info on {self.info_topic}"
            else:
                why = self.last_error or "frames arrive but none was searched"
            self.p_obj.publish(String(data=json.dumps(dict(
                t=round(self.get_clock().now().nanoseconds * 1e-9, 3), camera=self.camera, frame=self.fixed,
                objects=[], idle=why, status=self.status({}, self.last_backend, False)))))
        if not self.enabled or now < self.t_next:
            return
        with self.lock:
            ready = self.img is not None
        if ready:
            self.t_next = now + self.dt
            self.wake.set()

    # -- the detectors ---------------------------------------------------------------------------------------------------
    def model_names(self) -> list:
        return [s.strip() for s in str(self.models).split(",") if s.strip()]

    def local(self, name: str):
        if name not in self.dets and name not in self.det_err:
            path = model_path(name, self.model_dir)
            try:
                self.dets[name] = ob.Detector(path, threads=self.threads)
                self.get_logger().info(f"objects: {name} loaded here ({len(self.dets[name].names)} classes)")
            except Exception as e:                       # noqa: BLE001 (no model, no onnxruntime: say so)
                self.det_err[name] = f"{type(e).__name__}: {e}"
                self.get_logger().warn(f"objects: no {name} here ({path}): {self.det_err[name]}; "
                                       "ros/tools/detect/export_models.py --wsl")
        return self.dets.get(name)

    def run_models(self, rgb: np.ndarray):
        """-> ([[Det] per model], {model: ms}, backend used, round-trip ms)"""
        import cv2
        names = self.model_names()
        want = str(self.backend)
        if want != "robot" and self.link is not None and self.link.ready:
            ok, jpg = cv2.imencode(".jpg", np.ascontiguousarray(rgb[:, :, ::-1]), [cv2.IMWRITE_JPEG_QUALITY, 92])
            try:
                per, ms, total = self.link.detect(jpg.tobytes(), names, self.min_score, self.nms_iou)
                return [per.get(n, []) for n in names], ms, "pc", total
            except OSError as e:
                self._error(str(e))
        if want == "pc":
            return None, {}, "pc (down)", 0.0
        per, ms = [], {}
        t = time.perf_counter()
        for n in names:
            det = self.local(n)
            if det is None:
                continue
            det.min_score, det.nms_iou = self.min_score, self.nms_iou
            per.append(det.detect(rgb))
            ms[n] = round(det.ms, 1)
        return per, ms, "robot", 1000.0 * (time.perf_counter() - t)

    # -- one frame -------------------------------------------------------------------------------------------------------
    def worker(self):
        while rclpy.ok():
            if not self.wake.wait(0.5):
                continue
            self.wake.clear()
            with self.lock:
                got, self.img = self.img, None
                depths = list(self.depths)
            if got is None:
                continue
            m, t_rx = got
            if time.monotonic() - t_rx > STALE_S:
                continue
            try:
                self.process(m, depths)
            except Exception as e:                       # noqa: BLE001 (one bad frame must not end the node)
                self._error(f"{type(e).__name__}: {e}")
                self.get_logger().warn(f"objects: frame failed: {self.last_error}", throttle_duration_sec=5.0)

    def _lookup(self, target: str, source: str, stamp=None):
        try:
            return self.tf.lookup_transform(target, source, stamp or Time()).transform
        except Exception:                                # noqa: BLE001
            if stamp is None:
                return None
            try:
                return self.tf.lookup_transform(target, source, Time()).transform
            except Exception:                            # noqa: BLE001
                return None

    def process(self, m, depths):
        t0 = time.perf_counter()
        rgb = to_rgb(m)
        if rgb is None or self.K is None:
            return
        h, w = rgb.shape[:2]
        frame = m.header.frame_id
        if self.T_cam is None or frame != self.cam_frame:
            tr = self._lookup("base_link", frame)
            if tr is None:
                self.get_logger().warn(f"objects: no TF base_link -> {frame}", throttle_duration_sec=10.0)
                return
            self.T_cam, self.cam_frame = _matrix(tr), frame
        K = self.K
        if self.wh is not None and tuple(self.wh) != (w, h):
            sx, sy = w / self.wh[0], h / self.wh[1]
            K = (K[0] * sx, K[1] * sy, K[2] * sx, K[3] * sy)
        cam = Camera(K, w, h, self.T_cam)
        stamp = Time.from_msg(m.header.stamp)
        ts = stamp.nanoseconds * 1e-9
        depth, scale = None, 0.001
        if depths:
            best = min(depths, key=lambda d: abs(Time.from_msg(d.header.stamp).nanoseconds * 1e-9 - ts))
            if abs(Time.from_msg(best.header.stamp).nanoseconds * 1e-9 - ts) <= DEPTH_SKEW_S:
                got = to_depth(best)
                if got is not None:
                    depth, scale = got
        per, ms, backend, run_ms = self.run_models(rgb)
        self.last_backend = backend
        if per is None:
            return
        raw = sum(len(x) for x in per)
        allow, ignore = ob.norm_labels(self.allow), ob.norm_labels(self.ignore)
        dets = [d for d in ob.merge(per, self.nms_iou) if ob.keep(d, allow, ignore)]
        tr = self._lookup(self.fixed, "base_link", stamp)
        pose = None if tr is None else (tr.translation.x, tr.translation.y, _yaw(tr.rotation))
        scan = self._scan_in_base(ts, pose) if dets else None
        for d in dets:
            ob.place(cam, d, depth, scale, scan)
        objs = []
        if pose is not None:
            self.tracker.update(ts, dets, pose, cam)
            objs = self.tracker.report(ts, pose, self._to_map())
        self.labels_seen.update(d.label for d in dets)
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        age = max(0.0, now_ros - ts)
        total_ms = 1000.0 * (time.perf_counter() - t0)
        tm = time.monotonic()
        self.hist.append((tm, total_ms, backend, age, raw, len(dets), run_ms))
        while self.hist and tm - self.hist[0][0] > WINDOW_S:
            self.hist.popleft()
        self.seq += 1
        self.t_pub = time.monotonic()
        self.p_obj.publish(String(data=json.dumps(dict(
            t=round(ts, 3), camera=self.camera, frame=self.fixed, objects=objs,
            frame_dets=dict(seq=self.seq, w=w, h=h, K=[round(v, 3) for v in K], cam_frame=self.cam_frame,
                            dets=[dict(b=[round(d.x0, 1), round(d.y0, 1), round(d.x1, 1), round(d.y1, 1)],
                                       s=round(d.score, 3), l=d.label, a=list(d.alts[:3]), id=d.track)
                                  for d in dets]),
            status=self.status(ms, backend, depth is not None)))))
        if self.p_view.get_subscription_count() or self.p_overlay.get_subscription_count():
            self.publish_view(m, rgb, dets, ms, backend, raw, ts, age, total_ms)

    def _to_map(self):
        tr = self._lookup(self.map_frame, self.fixed)
        if tr is None:
            return None
        x0, y0, yaw = tr.translation.x, tr.translation.y, _yaw(tr.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        return lambda x, y: (x0 + c * x - s * y, y0 + s * x + c * y)

    def publish_view(self, m, rgb, dets, ms, backend, raw, ts, age, total_ms):
        import cv2
        h, w = rgb.shape[:2]
        k = min(1.0, self.view_w / w)
        img = rgb if k >= 1.0 else cv2.resize(rgb, (int(w * k), int(h * k)), interpolation=cv2.INTER_AREA)
        if self.p_view.get_subscription_count():
            ok, buf = cv2.imencode(".jpg", np.ascontiguousarray(img[:, :, ::-1]),
                                   [cv2.IMWRITE_JPEG_QUALITY, int(self.quality)])
            if ok:
                c = CompressedImage()
                c.header = m.header
                c.format = "jpeg"
                c.data = buf.tobytes()
                self.p_view.publish(c)
        ov = ob.overlay(dets, raw, total_ms, w, h, self.seq, ts, backend, str(self.models), age)
        ov["model_ms"] = ms
        self.p_overlay.publish(String(data=json.dumps(ov)))

    def _error(self, text: str):
        self.last_error, self.t_error = text, time.monotonic()

    def available(self) -> list:
        """the model names this node could run: here (model_dir) and on the PC's server"""
        now = time.monotonic()
        if now - getattr(self, "t_have", -math.inf) > 10.0:
            d = Path(self.model_dir or os.environ.get("OMNI_MODEL_DIR") or Path.home() / ".omni_robot" / "models")
            self.have_here = {p.stem for p in d.glob("*.onnx")} if d.is_dir() else set()
            self.t_have = now
        have = set(self.have_here)
        if self.link is not None and self.link.ready:
            have |= set(self.link.status().get("models") or [])
        return sorted(have)

    def status(self, ms: dict, backend: str, depth: bool) -> dict:
        h = list(self.hist)
        span = (h[-1][0] - h[0][0]) if len(h) > 1 else 0.0
        q = lambda i, p: round(float(np.percentile([r[i] for r in h], p)), 1) if h else None   # noqa: E731
        return dict(enabled=bool(self.enabled), backend=backend, want=str(self.backend), models=self.model_names(),
                    model_ms=ms, hz=round((len(h) - 1) / span, 2) if span > 0 else 0.0,
                    ms_p50=q(1, 50), ms_p95=q(1, 95), run_ms_p50=q(6, 50), age_p50=round(float(np.median(
                        [r[3] for r in h])), 3) if h else None,
                    pc_share=round(sum(r[2] == "pc" for r in h) / len(h), 2) if h else 0.0,
                    raw_mean=round(float(np.mean([r[4] for r in h])), 1) if h else 0.0,
                    kept_mean=round(float(np.mean([r[5] for r in h])), 1) if h else 0.0,
                    depth=depth, image_topic=self.image_topic, depth_topic=self.depth_topic or None,
                    scan_topic=self.scan_topic or None,
                    min_score=self.min_score, nms_iou=self.nms_iou, allow=str(self.allow), ignore=str(self.ignore),
                    rate=round(1.0 / self.dt, 2), memory_s=self.tracker.memory_s,
                    person_memory_s=self.tracker.person_memory_s, view_width=self.view_w,
                    available=self.available(),
                    link=self.link.status() if self.link is not None else None,
                    local_errors=self.det_err or None,
                    error=self.last_error if time.monotonic() - self.t_error < ERROR_S else None,
                    labels=dict(self.labels_seen.most_common(30)), tracks=len(self.tracker.tracks))


def main():
    rclpy.init()
    n = ObjectsNode()
    try:
        from omni_params.spin import spin
        spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.link is not None:
            n.link.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
