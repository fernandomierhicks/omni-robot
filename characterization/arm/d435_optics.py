"""The arm pen's D435 optics (Dec 7): the colour lens from a printed ChArUco board, the depth against the colour on the
plate, and the camera's own depth self-calibration and tare. Windows, the realsense venv (OpenCV with ChArUco,
pyrealsense2 2.59); outputs to ~/omni_data/optics/ (C:/Users/ferna/omni_data/optics).

    $py = "C:\\Users\\ferna\\.venvs\\realsense\\Scripts\\python.exe"
    & $py d435_optics.py board                       # -> out/charuco_board.pdf (print at 100%, glue flat)
    & $py d435_optics.py intrinsics [--n 40] [--square-mm 25.4] [--write]   # the pen running (snapshot port 5773)
    & $py d435_optics.py depthcheck [--square-mm 25.4]                      # the board flat on the plate, arm high
    & $py d435_optics.py selfcal [--write]           # the bridge STOPPED: on-chip calibration (health; --write keeps it)
    & $py d435_optics.py tare --mm G [--write]       # the bridge STOPPED: G = depthcheck's ground truth
    & $py d435_optics.py restore FILE | factory      # a saved table back / the factory calibration

1. intrinsics: move the board in front of the camera (0.25-0.8 m, tilted up to ~45 deg, into every part of the image,
   corners too). A frame is taken when the board is still (two snapshots within 0.5 px), >= 20 corners are seen and its
   place / tilt is new. Calibrates fx, fy, cx, cy, k1, k2, p1, p2 (k3 fixed) and compares with the factory's: the
   pixel shift between the two models over the image, against the fit's own sigma. --write keeps the measured ones in
   d435_colour_intrinsics.json, which tagcal.py's camera_from_info then uses.
2. depthcheck: the board lying on the plate in view. The board's pose from the colour (known squares, the intrinsics:
   measured if written, else factory) carried into the depth frame by the factory extrinsic, against the depth at the
   same points: the depth's bias (mm and % of range) and its plane against the board's. Prints the tare ground truth:
   the board plane's depth on the depth camera's axis.
3. selfcal / tare: librealsense's auto-calibration on the device itself (256 x 144 @ 90 depth, the emitter on). The
   current table is saved first (restore puts it back). Nothing is written to the camera without --write.
   Intel's health guidance (on-chip): |health| < 0.25 fine, 0.25-0.75 could be better, > 0.75 recalibrate.
   Tare wants a flat target filling the image centre; Intel's procedure has it face-on. The pen's plate is seen 30 deg
   down: run depthcheck again after a tare and keep it only if the bias shrank.
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = Path.home() / "omni_data" / "optics"
MEASURED = HERE / "d435_colour_intrinsics.json"
SNAP = ("127.0.0.1", 5773)
SX, SY = 7, 9                        # squares (x across the page, y down it)
SQUARE_MM, MARKER_MM = 25.4, 19.05   # 600 / 450 px at 600 dpi: exact on the page
DICT = "DICT_5X5_100"


def cv():
    import cv2
    return cv2


def board(square_mm: float = SQUARE_MM):
    cv2 = cv()
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICT))
    return cv2.aruco.CharucoBoard((SX, SY), square_mm / 1000.0, square_mm * MARKER_MM / SQUARE_MM / 1000.0, d)


# -- the board's PDF ---------------------------------------------------------------------------------------------------

def make_pdf() -> Path:
    from PIL import Image, ImageDraw, ImageFont
    dpi = 600
    px = lambda mm: int(round(mm / 25.4 * dpi))                       # noqa: E731
    W, H = px(215.9), px(279.4)
    page = Image.new("L", (W, H), 255)
    im = board().generateImage((SX * px(SQUARE_MM), SY * px(SQUARE_MM)), marginSize=0, borderBits=1)
    x0, y0 = (W - im.shape[1]) // 2, px(12)
    page.paste(Image.fromarray(im), (x0, y0))
    dr = ImageDraw.Draw(page)
    try:
        font = ImageFont.truetype("arial.ttf", 60)
    except OSError:
        font = ImageFont.load_default()
    y_text = y0 + im.shape[0] + px(4)
    dr.text((x0, y_text), f"ChArUco {SX} x {SY}, squares {SQUARE_MM} mm, markers {MARKER_MM} mm, {DICT}. Print at 100% "
                          "(Actual size), laser.", fill=0, font=font)
    dr.text((x0, y_text + 80), f"Measure 6 squares across ({6 * SQUARE_MM:.1f} mm) with calipers and pass "
                               "--square-mm (that / 6). Glue flat on stiff board, no bubbles.", fill=0, font=font)
    # a 100 mm check bar under the text
    yb = y_text + px(12)
    dr.line([(x0, yb), (x0 + px(100), yb)], fill=0, width=4)
    for k in range(11):
        dr.line([(x0 + px(10 * k), yb), (x0 + px(10 * k), yb - px(3 if k % 5 else 5))], fill=0, width=4)
    dr.text((x0 + px(102), yb - 40), "100 mm", fill=0, font=font)
    out = HERE / "out"
    out.mkdir(exist_ok=True)
    p = out / "charuco_board.pdf"
    page.convert("1").save(p, resolution=dpi)
    page.resize((W // 6, H // 6)).save(out / "charuco_board_preview.png")
    print(f"wrote {p}")
    return p


# -- frames from the bridge --------------------------------------------------------------------------------------------

def snapshot(k: int = 1, depth: bool = False, timeout: float = 5.0):
    """(info, [rgb], [depth mm or None]) from d435_bridge.py's snapshot port (the pen running)."""
    s = socket.create_connection(SNAP, timeout=timeout + 5)
    try:
        s.sendall((json.dumps(dict(frames=k, timeout=timeout, depth=depth)) + "\n").encode())
        f = s.makefile("rb")
        hdr = json.loads(f.readline())
        if "error" in hdr:
            raise RuntimeError(hdr["error"])
        h, w, c = hdr["shape"]
        rgbs, zs = [], []
        for _ in range(hdr["n"]):
            rgbs.append(np.frombuffer(f.read(h * w * c), np.uint8).reshape(h, w, c))
            if depth:
                dh, dw = hdr["depth_shape"]
                zs.append(np.frombuffer(f.read(dh * dw * 2), np.uint16).reshape(dh, dw))
            else:
                zs.append(None)
        return hdr, rgbs, zs
    finally:
        s.close()


def factory_camera(info: dict):
    """(K, dist) of the colour stream as OpenCV takes them (forward Brown-Conrady; tagcal's fit for an inverse model)."""
    sys.path.insert(0, str(HERE))
    c = list(info["coeffs"])[:5] + [0.0] * max(0, 5 - len(info["coeffs"]))
    K = np.array([[info["fx"], 0, info["cx"]], [0, info["fy"], info["cy"]], [0, 0, 1.0]])
    if not any(abs(v) > 1e-9 for v in c):
        return K, np.zeros(5)
    if "inverse" not in info.get("model", "").lower():
        return K, np.array(c, float)
    from scipy.optimize import least_squares
    w, h = info["w"], info["h"]
    k1, k2, p1, p2, k3 = c
    u, v = np.meshgrid(np.linspace(0, w, 25), np.linspace(0, h, 19))
    xd, yd = (u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1]
    r2 = xd * xd + yd * yd
    f = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
    xu = xd * f + 2 * p1 * xd * yd + p2 * (r2 + 2 * xd * xd)
    yu = yd * f + 2 * p2 * xd * yd + p1 * (r2 + 2 * yd * yd)
    P = np.c_[xu, yu, np.ones_like(xu)]
    cv2 = cv()

    def res(d):
        uv = cv2.projectPoints(P, np.zeros(3), np.zeros(3), K, d)[0].reshape(-1, 2)
        return (uv - np.c_[u.ravel(), v.ravel()]).ravel()
    return K, least_squares(res, np.zeros(5)).x


def camera_now(info: dict):
    """(K, dist, source): the measured intrinsics when written for this size, else the factory's."""
    if MEASURED.exists():
        m = json.loads(MEASURED.read_text())
        if int(m["w"]) == int(info["w"]) and int(m["h"]) == int(info["h"]):
            return (np.array([[m["fx"], 0, m["cx"]], [0, m["fy"], m["cy"]], [0, 0, 1.0]]), np.array(m["dist"], float),
                    "measured")
    K, d = factory_camera(info)
    return K, d, "factory"


def detect(gray, b):
    """(object points n x 3, image points n x 2, ids) of the ChArUco corners seen, or None."""
    cv2 = cv()
    det = cv2.aruco.CharucoDetector(b)
    cc, ci, _, _ = det.detectBoard(gray)
    if ci is None or len(ci) < 6:
        return None
    obj, img = b.matchImagePoints(cc, ci)
    return obj.reshape(-1, 3), img.reshape(-1, 2), ci.ravel()


# -- 1. the colour lens ------------------------------------------------------------------------------------------------

def intrinsics(n: int, square_mm: float, write: bool, preview: bool = True) -> dict:
    cv2 = cv()
    b = board(square_mm)
    d = OUT / f"intr_{time.strftime('%Y%m%d_%H%M%S')}"
    d.mkdir(parents=True, exist_ok=True)
    info, _, _ = snapshot(1)
    w, h = info["w"], info["h"]
    K0, d0 = factory_camera(info)
    views, last, cells = [], None, set()
    print(f"  move the board through the image; {n} views wanted (q in the window to stop early)", flush=True)
    while len(views) < n:
        _, rgbs, _ = snapshot(1)
        rgb = rgbs[0]
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        r = detect(gray, b)
        show = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        why = "no board"
        if r is not None:
            obj, img, ids = r
            for p in img:
                cv2.circle(show, (int(p[0]), int(p[1])), 4, (0, 255, 0), -1)
            still = last is not None and len(set(ids) & set(last[2])) >= 6 and np.median(
                [np.linalg.norm(img[list(ids).index(i)] - last[1][list(last[2]).index(i)])
                 for i in set(ids) & set(last[2])]) < 0.5
            # what's new: the board's centre on a 4 x 3 grid of the image, its size, its tilt (a 3-way bin each)
            ok, rv, tv = cv2.solvePnP(obj, img, K0, d0)
            tilt = np.degrees(np.arccos(abs(cv2.Rodrigues(rv)[0][2, 2]))) if ok else 0.0
            c = img.mean(0)
            key = (int(4 * c[0] / w), int(3 * c[1] / h), min(2, int(np.ptp(img[:, 0]) / w * 4)), min(2, int(tilt / 18)))
            why = "hold still" if not still else ("seen that" if key in cells else "")
            if len(ids) < 20:
                why = f"{len(ids)} corners (20 wanted)"
            if still and len(ids) >= 20 and key not in cells:
                cells.add(key)
                views.append((obj, img))
                cv2.imwrite(str(d / f"view_{len(views):03d}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                why = f"TAKEN {len(views)}/{n}"
                print(f"  view {len(views)}: {len(ids)} corners, tilt {tilt:.0f} deg, at ({c[0]:.0f}, {c[1]:.0f})",
                      flush=True)
            last = (obj, img, ids)
        else:
            last = None
        if preview:
            for (o, im) in views:
                for p in im[::6]:
                    cv2.circle(show, (int(p[0]), int(p[1])), 2, (255, 160, 0), -1)
            cv2.putText(show, f"{len(views)}/{n} {why}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 255), 2)
            cv2.imshow("d435 intrinsics", cv2.resize(show, (w * 2 // 3, h * 2 // 3)))
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    if preview:
        cv2.destroyAllWindows()
    if len(views) < 12:
        raise SystemExit(f"  {len(views)} views: too few to calibrate (12+)")
    objs = [o.astype(np.float32) for o, _ in views]
    imgs = [i.astype(np.float32) for _, i in views]
    flags = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3
    rms, K, dist, rv, tv, std_i, _, per = cv2.calibrateCameraExtended(objs, imgs, (w, h), K0.copy(), d0.copy(),
                                                                      flags=flags)
    dist = dist.ravel()[:5]
    # the factory model on the same views: each board's pose refitted with the factory's intrinsics held
    e0 = []
    for o, i in zip(objs, imgs):
        ok, r_, t_ = cv2.solvePnP(o, i, K0, d0)
        e0.append(cv2.projectPoints(o, r_, t_, K0, d0)[0].reshape(-1, 2) - i)
    rms0 = float(np.sqrt(np.mean(np.sum(np.concatenate(e0) ** 2, 1))))      # per point, as OpenCV's rms
    # the two models' difference over the image: where a ray lands under each (rays through the factory's pixels)
    u, v = np.meshgrid(np.linspace(20, w - 20, 33), np.linspace(20, h - 20, 19))
    px = np.c_[u.ravel(), v.ravel()].astype(np.float32)
    rays = cv2.undistortPoints(px.reshape(-1, 1, 2), K0, d0).reshape(-1, 2)
    P = np.c_[rays, np.ones(len(rays))]
    moved = np.linalg.norm(cv2.projectPoints(P, np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2) - px, axis=1)
    low = px[:, 1] > h / 2                                             # the lower half: the pen's plate and the cube
    s = std_i.ravel()
    out = dict(
        when=time.strftime("%Y-%m-%d %H:%M"), w=w, h=h, views=len(views), square_mm=square_mm,
        fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]), dist=[float(x) for x in dist],
        sigma=dict(fx=float(s[0]), fy=float(s[1]), cx=float(s[2]), cy=float(s[3]), k=[float(x) for x in s[4:9]]),
        rms_px=float(rms), factory_rms_px=rms0,
        factory=dict(fx=float(K0[0, 0]), fy=float(K0[1, 1]), cx=float(K0[0, 2]), cy=float(K0[1, 2]),
                     dist=[float(x) for x in d0], model=info.get("model"), coeffs=info.get("coeffs")),
        vs_factory_pct=dict(fx=100 * (K[0, 0] / K0[0, 0] - 1), fy=100 * (K[1, 1] / K0[1, 1] - 1),
                            cx=100 * (K[0, 2] / K0[0, 2] - 1), cy=100 * (K[1, 2] / K0[1, 2] - 1)),
        shift_px=dict(max=float(moved.max()), mean=float(moved.mean()), lower_half_max=float(moved[low].max())),
        per_view_rms_px=[float(x) for x in np.ravel(per)], folder=str(d))
    (d / "intrinsics.json").write_text(json.dumps(out, indent=1))
    print(json.dumps({k: out[k] for k in ("views", "rms_px", "factory_rms_px", "vs_factory_pct", "shift_px",
                                          "sigma")}, indent=1))
    # the verdict. Not the residuals: each view's pose refitted under the factory's lens hides most of a lens error
    # (a focal length error looks like distance, an image centre like a turn), so both fit the views about as well.
    # Instead: is the measured lens clearly (3 sigma) somewhere else, and does that move pixels by more than 0.5?
    z = max(abs(K[0, 0] - K0[0, 0]) / s[0], abs(K[1, 1] - K0[1, 1]) / s[1], abs(K[0, 2] - K0[0, 2]) / s[2],
            abs(K[1, 2] - K0[1, 2]) / s[3])
    out["vs_factory_sigmas"] = float(z)
    worth = z > 3 and out["shift_px"]["lower_half_max"] > 0.5
    (d / "intrinsics.json").write_text(json.dumps(out, indent=1))
    print(f"  measured rms {rms:.3f} px (the factory's, poses refitted: {rms0:.3f}); the measured lens is "
          f"{z:.1f} sigma from the factory's and moves pixels up to {out['shift_px']['max']:.2f} px "
          f"({out['shift_px']['lower_half_max']:.2f} in the lower half). "
          + ("Worth using the measured lens (--write)." if worth else
             "Not clearly different from the factory's: no need to write."))
    if write:
        MEASURED.write_text(json.dumps(dict(out, source=f"d435_optics.py intrinsics {d.name}"), indent=1) + "\n")
        print(f"  wrote {MEASURED} (tagcal.py uses it from now; delete it to go back to the factory's)")
    return out


# -- 2. the depth against the colour on the plate ---------------------------------------------------------------------

def depthcheck(square_mm: float, k: int = 10) -> dict:
    cv2 = cv()
    b = board(square_mm)
    info, rgbs, zs = snapshot(k, depth=True)
    K, dist, src = camera_now(info)
    di = info["depth"]
    Kd = np.array([[di["fx"], 0, di["cx"]], [0, di["fy"], di["cy"]], [0, 0, 1.0]])
    dd = np.array(list(di["coeffs"])[:5], float) if "inverse" not in di.get("model", "").lower() else np.zeros(5)
    # the board's corners averaged over the frames (a still scene)
    acc = {}
    for rgb in rgbs:
        r = detect(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), b)
        if r is None:
            continue
        for o, i, idx in zip(*r):
            acc.setdefault(int(idx), (o, []))[1].append(i)
    if len(acc) < 12:
        raise SystemExit(f"  the board isn't seen well ({len(acc)} corners): flat on the plate, in view, arm out of it")
    obj = np.array([acc[i][0] for i in acc], np.float64)
    img = np.array([np.mean(acc[i][1], 0) for i in acc], np.float64)
    ok, rv, tv = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
    rv, tv = cv2.solvePnPRefineLM(obj, img, K, dist, rv, tv)
    Rcb = cv2.Rodrigues(rv)[0]
    e_px = float(np.sqrt(np.mean((cv2.projectPoints(obj, rv, tv, K, dist)[0].reshape(-1, 2) - img) ** 2)))
    # into the depth frame: p_c = R p_d + t (the factory depth -> colour)
    R = np.array(info["depth_to_color"]["R"], float).reshape(3, 3)
    t = np.array(info["depth_to_color"]["t"], float)
    # a dense grid inside the board (its squares' centres) so the depth's paper is sampled, not the marker edges
    gx, gy = np.meshgrid((np.arange(SX) + 0.5) * square_mm / 1000, (np.arange(SY) + 0.5) * square_mm / 1000)
    G = np.c_[gx.ravel(), gy.ravel(), np.zeros(gx.size)]
    Pc = G @ Rcb.T + tv.ravel()
    Pd = (Pc - t) @ R                                                   # R^T (p_c - t), row-wise
    uv = cv2.projectPoints(Pd, np.zeros(3), np.zeros(3), Kd, dd)[0].reshape(-1, 2)
    Z = np.stack([z.astype(float) / 1000.0 for z in zs])               # k x h x w, m
    Z[Z == 0] = np.nan
    zmed = np.nanmedian(Z, 0)
    H, W = zmed.shape
    meas, pred, used = [], [], []
    for (u, v), p in zip(uv, Pd):
        iu, iv = int(round(u)), int(round(v))
        if 3 <= iu < W - 3 and 3 <= iv < H - 3:
            patch = zmed[iv - 2:iv + 3, iu - 2:iu + 3]
            if np.isfinite(patch).sum() >= 15:
                meas.append(float(np.nanmedian(patch)))
                pred.append(float(p[2]))
                used.append((u, v))
    if len(meas) < 10:
        raise SystemExit("  too few depth samples on the board (holes?): check the emitter and the range")
    meas, pred = np.array(meas), np.array(pred)
    dz = meas - pred
    ratio = meas / pred - 1
    # the board's plane in the depth frame (from the colour) and the tare ground truth: its depth on the depth axis
    n_d = R.T @ Rcb[:, 2]
    p0 = (tv.ravel() - t) @ R
    z_axis = float(n_d @ p0 / n_d[2])
    # the depth's own plane over the board's pixels, against the colour's
    fit = np.linalg.lstsq(np.c_[pred, np.ones_like(pred)], meas, rcond=None)[0]
    out = dict(when=time.strftime("%Y-%m-%d %H:%M"), intrinsics=src, frames=k, corners=len(acc),
               pnp_rms_px=e_px, samples=len(meas),
               range_m=[float(pred.min()), float(pred.max())],
               bias_mm=dict(mean=float(1000 * dz.mean()), median=float(1000 * np.median(dz)),
                            std=float(1000 * dz.std())),
               bias_pct_of_range=dict(mean=float(100 * ratio.mean()), std=float(100 * ratio.std())),
               depth_vs_colour_fit=dict(scale=float(fit[0]), offset_mm=float(1000 * fit[1])),
               tare_ground_truth_mm=1000 * z_axis,
               depth_at_axis_mm=float(1000 * np.nanmedian(zmed[H // 2 - 10:H // 2 + 10, W // 2 - 10:W // 2 + 10])),
               square_mm=square_mm)
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / f"depthcheck_{time.strftime('%Y%m%d_%H%M%S')}.json"
    p.write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))
    print(f"  the depth reads {out['bias_mm']['mean']:+.1f} mm ({out['bias_pct_of_range']['mean']:+.2f}% of range) "
          f"against the board's colour pose ({src} intrinsics) at {pred.min():.2f}-{pred.max():.2f} m. "
          f"Tare ground truth {out['tare_ground_truth_mm']:.1f} mm (the depth reads "
          f"{out['depth_at_axis_mm']:.1f} on its axis; meaningful only if the board covers the image centre)")
    print(f"  {p}")
    return out


# -- 3. the camera's own calibration ----------------------------------------------------------------------------------

def _device():
    import pyrealsense2 as rs
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.depth, 256, 144, rs.format.z16, 90)
    try:
        prof = pipe.start(cfg)
    except RuntimeError as e:
        raise SystemExit(f"  the camera is busy or absent ({e}): stop arm_pen.cmd's D435 bridge first")
    dev = prof.get_device()
    ds = dev.first_depth_sensor()
    try:
        ds.set_option(rs.option.emitter_enabled, 1.0)
    except Exception:                                                  # noqa: BLE001
        pass
    return rs, pipe, dev, rs.auto_calibrated_device(dev)


def _save_table(ac, dev, rs, why: str) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / f"d435_table_{time.strftime('%Y%m%d_%H%M%S')}_{why}.json"
    p.write_text(json.dumps(dict(serial=dev.get_info(rs.camera_info.serial_number), why=why,
                                 table=list(ac.get_calibration_table()))))
    print(f"  the camera's table before: {p}")
    return p


def selfcal(write: bool) -> dict:
    rs, pipe, dev, ac = _device()
    try:
        for _ in range(30):                                              # let the exposure settle
            pipe.wait_for_frames(3000)
        _save_table(ac, dev, rs, "before_selfcal")
        js = json.dumps({"calib type": 0, "speed": 3, "scan parameter": 0, "adjust both sides": 0,
                         "white wall mode": 0, "host assistance": 0})
        print("  on-chip calibration (~15 s; keep the camera and the scene still) ...", flush=True)
        table, health = ac.run_on_chip_calibration(js, lambda p: None, 20000)
        h = health[0] if isinstance(health, (tuple, list)) else float(health)
        verdict = "fine" if abs(h) < 0.25 else ("could be better" if abs(h) < 0.75 else "recalibrate")
        print(f"  health {h:+.3f} ({verdict}, Intel's guidance); all values {health}")
        if write:
            ac.set_calibration_table(table)
            ac.write_calibration()
            print("  written to the camera")
        else:
            print("  not written (--write keeps it)")
        return dict(health=list(health) if isinstance(health, (tuple, list)) else [h], written=write)
    finally:
        pipe.stop()


def tare(mm: float, write: bool) -> dict:
    rs, pipe, dev, ac = _device()
    try:
        for _ in range(30):
            pipe.wait_for_frames(3000)
        _save_table(ac, dev, rs, "before_tare")
        js = json.dumps({"average step count": 20, "step count": 20, "accuracy": 2, "scan parameter": 0,
                         "data sampling": 0})
        print(f"  tare to {mm:.1f} mm (~20 s; still) ...", flush=True)
        table, health = ac.run_tare_calibration(float(mm), js, lambda p: None, 30000)
        print(f"  health {health}")
        if write:
            ac.set_calibration_table(table)
            ac.write_calibration()
            print("  written to the camera: run depthcheck again with the bridge back up; restore if it got worse")
        else:
            print("  not written (--write keeps it)")
        return dict(health=list(health) if isinstance(health, (tuple, list)) else [health], written=write)
    finally:
        pipe.stop()


def restore(arg: str) -> None:
    rs, pipe, dev, ac = _device()
    try:
        if arg == "factory":
            ac.reset_to_factory_calibration()
            print("  the factory calibration is back")
            return
        m = json.loads(Path(arg).read_text())
        if m["serial"] != dev.get_info(rs.camera_info.serial_number):
            raise SystemExit("  that table is another camera's")
        ac.set_calibration_table(m["table"])
        ac.write_calibration()
        print(f"  restored {arg}")
    finally:
        pipe.stop()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("cmd", choices=["board", "intrinsics", "depthcheck", "selfcal", "tare", "restore"])
    ap.add_argument("arg", nargs="?", help="restore: a saved table's JSON, or 'factory'")
    ap.add_argument("--n", type=int, default=40, help="intrinsics: views")
    ap.add_argument("--square-mm", type=float, default=SQUARE_MM, help="the printed square, measured (6 across / 6)")
    ap.add_argument("--mm", type=float, default=None, help="tare: the ground truth (depthcheck prints it)")
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--no-preview", action="store_true")
    a = ap.parse_args()
    if a.cmd == "board":
        make_pdf()
    elif a.cmd == "intrinsics":
        intrinsics(a.n, a.square_mm, a.write, not a.no_preview)
    elif a.cmd == "depthcheck":
        depthcheck(a.square_mm)
    elif a.cmd == "selfcal":
        selfcal(a.write)
    elif a.cmd == "tare":
        if a.mm is None:
            print("tare --mm G (depthcheck prints G)")
            return 2
        tare(a.mm, a.write)
    else:
        if not a.arg:
            print("restore FILE | restore factory")
            return 2
        restore(a.arg)
    return 0


if __name__ == "__main__":
    sys.exit(main())
