"""The D435 on this Windows PC as a TCP stream, so the robot's own realsense node in WSL can publish it (the arm pen,
Dec 6). WSL has no USB passthrough here (no usbipd) and no pyrealsense2; this reads the camera with the realsense venv's
pyrealsense2, registers the colour to the depth (librealsense's align: the depth's size and intrinsics, as arm_brain's
find wants it), and sends each frame as ros/src/omni_arm/omni_arm/d435_link.py packs it. In WSL, realsense_node with
source:=tcp:127.0.0.1:5772 reads it (omni.sh arm-bench passes that). Listens on 127.0.0.1 only.

Run (Windows, the realsense venv):
    C:\\Users\\ferna\\.venvs\\realsense\\Scripts\\python.exe d435_bridge.py [--listen 5772] [--width 640 --height 480]
                                                                       [--fps 15] [--no-color] [--serial ...]
    ... d435_bridge.py --probe [--save C:/Users/ferna/throw_data/pen]   # the camera, its USB, the frame rate, and
                                                                        # the mount against robot_arm_d435.json; exit

The camera is opened when a client connects and let go when it leaves (realsense-viewer can have it in between). One
client at a time; realsense_node reconnects every 3 s.

The mount check (--probe): a plane fitted to the floor in the lower part of the depth image gives the camera's height
over it and its tilt. On the robot's geometry (robot_arm_d435.json, cad/v17 keeps it) the depth camera is 188.9 mm over
the floor, 30.0 deg down: the pen's surface must be that far under it (the vision looks for the floor within 3 cm of
z = 0, the arm plans its keep-outs from it), so a spacer under the riser that is off shows here first.
--probe --pen-config sets the floor where it measured it instead: robot_arm_pen.json, the robot's config lowered onto
the surface (pen_config.py), which arm_pen.cmd writes before each start.
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import threading
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "ros" / "src" / "omni_arm" / "omni_arm"))
import d435_link  # noqa: E402  (ROS-free: no package import)

# the robot's config, or this arm's calibrated one (tagcal.py writes robot_arm_cal.json here, at the robot's floor
# height): the probe lowers whichever onto the measured surface
CONFIG = Path(__file__).resolve().parent / "robot_arm_cal.json"
if not CONFIG.exists():
    CONFIG = REPO / "ros" / "src" / "omni_arm" / "omni_arm" / "config" / "robot_arm_d435.json"


def expected_mount() -> tuple[float, float]:
    """(height m, tilt deg down) of the depth camera in the robot's config (the floor is base_link's z = 0)."""
    c = next(c for c in json.loads(CONFIG.read_text())["cameras"] if c["name"] == "d435")
    R = np.array(c["R"])
    look = -R[:, 2]                                   # a MuJoCo camera looks along its -z
    return float(c["pos"][2]), math.degrees(math.asin(-look[2]))


# the colour as the sensor sees it (not registered), for the tag calibration (arm-pen tagcal, Dec 6): the frames loop
# keeps the newest here and the snapshot port (--snap-port, 5773) hands the next few out with the colour stream's own
# intrinsics, distortion and the factory depth -> colour extrinsic. Only while a client has the camera open (5772).
RAW = dict(cond=threading.Condition(), n=0, rgb=None, z=None, info=None)    # z: the raw depth (mm, the depth's frame)


def colour_info(prof) -> dict | None:
    """The colour stream's intrinsics (its model and coefficients as librealsense gives them) and the depth -> colour
    extrinsic (R row-major, t m), or None without colour."""
    import pyrealsense2 as rs
    try:
        cs = prof.get_stream(rs.stream.color).as_video_stream_profile()
    except RuntimeError:
        return None
    ds = prof.get_stream(rs.stream.depth).as_video_stream_profile()
    ci = cs.get_intrinsics()
    di = ds.get_intrinsics()
    ex = ds.get_extrinsics_to(cs)
    R = np.array(ex.rotation, float).reshape(3, 3).T          # librealsense stores it column-major
    return dict(w=ci.width, h=ci.height, fx=ci.fx, fy=ci.fy, cx=ci.ppx, cy=ci.ppy, model=str(ci.model),
                coeffs=[float(v) for v in ci.coeffs], depth_to_color=dict(R=R.ravel().tolist(),
                                                                      t=[float(v) for v in ex.translation]),
                depth=dict(w=di.width, h=di.height, fx=di.fx, fy=di.fy, cx=di.ppx, cy=di.ppy, model=str(di.model),
                           coeffs=[float(v) for v in di.coeffs]))


def snap_server(port: int):
    """One request per connection: a JSON line {"frames": k, "timeout": s, "depth": bool}; the answer a JSON line (the
    colour info, "n": frames sent, "shape", with depth "depth_shape") then k frames of h x w x 3 rgb8, each taken after
    the request arrived, each followed (depth) by the same moment's raw depth, uint16 mm in the depth's own frame
    (the info's "depth" intrinsics; not registered)."""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen(2)
    while True:
        conn, _ = srv.accept()
        try:
            conn.settimeout(10.0)
            line = b""
            while not line.endswith(b"\n") and len(line) < 4096:
                ch = conn.recv(1)
                if not ch:
                    break
                line += ch
            req = json.loads(line or b"{}")
            k, tmo = int(req.get("frames", 1)), float(req.get("timeout", 5.0))
            want_z = bool(req.get("depth", False))
            out, zs = [], []
            c = RAW["cond"]
            with c:
                n0 = RAW["n"]
                t_end = time.monotonic() + tmo
                while len(out) < k and time.monotonic() < t_end:
                    c.wait(timeout=max(0.01, t_end - time.monotonic()))
                    if RAW["n"] > n0 and RAW["rgb"] is not None and (not want_z or RAW["z"] is not None):
                        n0 = RAW["n"]
                        out.append(RAW["rgb"])
                        zs.append(RAW["z"])
                info = RAW["info"]
            if not out or info is None:
                conn.sendall((json.dumps(dict(error="no colour frames (is the realsense node connected on the "
                                                    "stream port?)")) + "\n").encode())
                continue
            hdr = dict(info, n=len(out), shape=list(out[0].shape), stamp=time.time())
            if want_z:
                hdr["depth_shape"] = list(zs[0].shape)
            conn.sendall((json.dumps(hdr) + "\n").encode())
            for im, z in zip(out, zs):
                conn.sendall(np.ascontiguousarray(im).tobytes())
                if want_z:
                    conn.sendall(np.ascontiguousarray(z, dtype=np.uint16).tobytes())
        except (OSError, ValueError) as e:
            print(f"  snapshot: {e}")
        finally:
            conn.close()


def open_camera(a):
    import pyrealsense2 as rs
    pipe = rs.pipeline()
    cfg = rs.config()
    if a.serial:
        cfg.enable_device(a.serial)
    cfg.enable_stream(rs.stream.depth, a.width, a.height, rs.format.z16, a.fps)
    if not a.no_color:
        cfg.enable_stream(rs.stream.color, a.color_width, a.color_height, rs.format.rgb8, a.fps)
    prof = pipe.start(cfg)
    dev = prof.get_device()
    ds = dev.first_depth_sensor()
    for opt, val in ((rs.option.emitter_enabled, 0.0 if a.no_emitter else 1.0), (rs.option.depth_units, 0.001)):
        try:
            ds.set_option(opt, val)
        except Exception as e:                        # noqa: BLE001
            print(f"  option {opt}: {e}")
    scale = ds.get_depth_scale()
    intr = prof.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
    try:
        usb = dev.get_info(rs.camera_info.usb_type_descriptor)
    except Exception:                                 # noqa: BLE001
        usb = ""
    meta = dict(w=intr.width, h=intr.height, fx=intr.fx, fy=intr.fy, cx=intr.ppx, cy=intr.ppy, fps=a.fps,
                serial=dev.get_info(rs.camera_info.serial_number), usb=usb, aligned=not a.no_color, n=0)
    align = None if a.no_color else rs.align(rs.stream.depth)
    with RAW["cond"]:
        RAW["info"] = None if a.no_color else colour_info(prof)
    return pipe, align, meta, scale


def frames(pipe, align, meta, scale):
    """(meta, depth uint16 mm array, rgb array or None) forever."""
    while True:
        fr = pipe.wait_for_frames(3000)
        if align is not None:
            raw = fr.get_color_frame()
            rz = fr.get_depth_frame()
            if raw:
                with RAW["cond"]:
                    if rz:
                        z0 = np.asanyarray(rz.get_data())
                        RAW["z"] = (z0.copy() if abs(scale - 0.001) <= 1e-6 else
                                    np.clip(z0.astype(np.float32) * (scale * 1000.0), 0, 65535).astype(np.uint16))
                    RAW["rgb"] = np.asanyarray(raw.get_data()).copy()
                    RAW["n"] += 1
                    RAW["cond"].notify_all()
            fr = align.process(fr)
        d = fr.get_depth_frame()
        if not d:
            continue
        z = np.asanyarray(d.get_data())
        if abs(scale - 0.001) > 1e-6:                 # the unit option refused: millimetres anyway
            z = np.clip(z.astype(np.float32) * (scale * 1000.0), 0, 65535).astype(np.uint16)
        c = fr.get_color_frame() if align is not None else None
        meta["n"] += 1
        yield meta, z, (np.asanyarray(c.get_data()) if c else None)


def floor_fit(z_mm: np.ndarray, meta: dict, rng=np.random.default_rng(0)):
    """(height m, tilt deg down, roll deg, inlier share) of the camera over the plane most of the lower image lies on;
    None if no plane."""
    H, W = z_mm.shape
    v, u = np.mgrid[H // 2:H:2, 0:W:2]
    z = z_mm[H // 2:H:2, 0:W:2].astype(np.float64) / 1000.0
    ok = (z > 0.15) & (z < 1.5)
    if ok.sum() < 200:
        return None
    P = np.stack([(u[ok] - meta["cx"]) / meta["fx"] * z[ok], (v[ok] - meta["cy"]) / meta["fy"] * z[ok], z[ok]], 1)
    best, best_n = None, 0
    for _ in range(300):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - s[0]) @ n) < 0.005
        if inl.sum() > best_n:
            best, best_n = inl, int(inl.sum())
    if best is None:
        return None
    Q = P[best]
    c = Q.mean(0)
    n = np.linalg.eigh((Q - c).T @ (Q - c))[1][:, 0]  # least squares over the inliers: the covariance's least axis
    if n @ c > 0:                                     # the normal toward the camera: up
        n = -n
    h = float(-(n @ c))
    # up in the optical frame (x right, y down, z forward), pitched theta down: (0, -cos theta, -sin theta)
    tilt = math.degrees(math.asin(max(-1.0, min(1.0, -n[2]))))
    roll = math.degrees(math.atan2(n[0], -n[1]))
    return h, tilt, roll, best_n / len(P)


def probe(a) -> int:
    try:
        pipe, align, meta, scale = open_camera(a)
    except Exception as e:                            # noqa: BLE001
        print(f"no D435: {e}")
        return 1
    try:
        print(f"D435 {meta['serial']}, USB {meta['usb'] or '?'}, depth {meta['w']}x{meta['h']} at {a.fps} Hz, "
              f"fx {meta['fx']:.1f}, depth scale {scale:g}" + ("" if a.no_color else ", colour registered"))
        if str(meta["usb"]).startswith("2"):
            print("  USB 2: plug it into a USB 3 port with a USB 3 cable (fewer modes and frames otherwise)")
        gen = frames(pipe, align, meta, scale)
        for _ in range(15):                           # auto exposure settles
            next(gen)
        t0, n, last = time.monotonic(), 0, None
        while n < 2 * a.fps:
            last = next(gen)
            n += 1
        fps = n / (time.monotonic() - t0)
        _, z, rgb = last
        H, W = z.shape
        centre = z[H // 2 - 5:H // 2 + 5, W // 2 - 5:W // 2 + 5]
        cz = float(np.median(centre[centre > 0])) / 1000 if (centre > 0).any() else float("nan")
        print(f"  {fps:.1f} frames/s; {100 * float((z > 0).mean()):.0f}% of pixels with depth; centre {cz:.3f} m")
        h0, t0_ = expected_mount()
        fit = floor_fit(z, meta)
        if fit is None:
            print("  mount: no floor plane in the lower image (nothing flat 0.15-1.5 m away?)")
        else:
            h, tilt, roll, share = fit
            print(f"  mount: camera {1000 * h:.1f} mm over the floor plane, {tilt:.1f} deg down, roll {roll:+.1f} deg "
                  f"({100 * share:.0f}% of the lower image on it)")
            print(f"  the robot's config: {1000 * h0:.1f} mm, {t0_:.1f} deg down, roll 0 "
                  f"({CONFIG.name}); off by {1000 * (h - h0):+.1f} mm, {tilt - t0_:+.1f} deg, {roll:+.1f} deg")
            if abs(h - h0) > 0.015 and not a.pen_config:
                print(f"  -> the pen's surface is {1000 * (h - h0):+.0f} mm from the robot's floor: "
                      f"{'raise' if h > h0 else 'lower'} the surface (or the riser) by that much")
            if abs(tilt - t0_) > 2.0 or abs(roll) > 2.0:
                print("  -> the camera sits askew of the drawing: check the riser stands level and the D435 is seated")
            if abs(h - h0) <= 0.015 and abs(tilt - t0_) <= 2.0 and abs(roll) <= 2.0:
                print("  -> the mount matches the robot's geometry")
            if a.pen_config:                          # the pen: the floor where the camera measured it
                import pen_config
                cfg = json.loads(CONFIG.read_text())
                Path(pen_config.OUT).write_text(json.dumps(pen_config.lowered(cfg, h0 - h), indent=2) + "\n")
                print(f"  -> {pen_config.OUT.name}: the floor set on the measured surface (the robot "
                      f"{1000 * (h0 - h):.1f} mm lower)")
        if a.pen_config and fit is None:
            print("  -> no surface measured: robot_arm_pen.json not written")
            return 1
        if a.save:
            import cv2
            out = Path(a.save)
            out.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            cv2.imwrite(str(out / f"d435_{stamp}_depth.png"), z)
            if rgb is not None:
                cv2.imwrite(str(out / f"d435_{stamp}_color.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            print(f"  saved {out / f'd435_{stamp}_*.png'}")
        return 0
    finally:
        pipe.stop()


def serve(a) -> int:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", a.listen))
    srv.listen(1)
    print(f"D435 bridge on 127.0.0.1:{a.listen} (WSL: realsense source:=tcp:127.0.0.1:{a.listen}); Ctrl+C ends it")
    if a.snap_port and not a.no_color:
        threading.Thread(target=snap_server, args=(a.snap_port,), daemon=True).start()
        print(f"  raw colour snapshots on 127.0.0.1:{a.snap_port} (arm-pen tagcal)")
    while True:
        conn, peer = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print(f"client {peer[0]}:{peer[1]}: opening the camera")
        try:
            pipe, align, meta, scale = open_camera(a)
        except Exception as e:                        # noqa: BLE001
            print(f"  no D435: {e} (the client tries again)")
            conn.close()
            time.sleep(1.0)
            continue
        print(f"  D435 {meta['serial']}, USB {meta['usb'] or '?'}, depth {meta['w']}x{meta['h']} at {a.fps} Hz"
              + ("" if a.no_color else ", colour registered"))
        t0, n = time.monotonic(), 0
        try:
            for m, z, rgb in frames(pipe, align, meta, scale):
                conn.sendall(d435_link.pack(m, z.tobytes(), None if rgb is None else rgb.tobytes()))
                n += 1
                if time.monotonic() - t0 > 10.0:
                    print(f"  {n / (time.monotonic() - t0):.1f} frames/s sent")
                    t0, n = time.monotonic(), 0
        except (OSError, ConnectionError) as e:
            print(f"  client gone ({e}): the camera let go")
        except RuntimeError as e:                     # librealsense: no frames (cable, power)
            print(f"  camera: {e}")
        finally:
            conn.close()
            try:
                pipe.stop()
            except Exception:                         # noqa: BLE001
                pass


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--listen", type=int, default=5772, help="TCP port on 127.0.0.1 (default 5772)")
    ap.add_argument("--width", type=int, default=640, help="depth width (424 | 640 | 848)")
    ap.add_argument("--height", type=int, default=480, help="depth height (240 | 480)")
    ap.add_argument("--fps", type=int, default=15, help="6 | 15 | 30")
    ap.add_argument("--color-width", type=int, default=1280, help="colour width (1280 since Dec 6: the tag "
                    "calibration's corners; the registered colour is the depth's size whatever this is)")
    ap.add_argument("--color-height", type=int, default=720)
    ap.add_argument("--snap-port", type=int, default=5773, help="raw colour snapshots for arm-pen tagcal (0: off)")
    ap.add_argument("--no-color", action="store_true", help="depth only")
    ap.add_argument("--no-emitter", action="store_true", help="the IR projector off")
    ap.add_argument("--serial", default="", help="the camera's serial (default: the first)")
    ap.add_argument("--probe", action="store_true", help="check the camera and its mount, then exit")
    ap.add_argument("--save", default="", help="with --probe: save a depth and a colour PNG in this folder")
    ap.add_argument("--pen-config", action="store_true", help="with --probe: write robot_arm_pen.json, the robot's "
                    "config with its floor on the measured surface (pen_config.py; omni.sh arm-bench --pen uses it)")
    a = ap.parse_args()
    try:
        return probe(a) if a.probe else serve(a)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
