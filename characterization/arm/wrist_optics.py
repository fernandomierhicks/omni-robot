"""The wrist camera's optics (Dec 11): a cheap USB webcam ("PC Camera", Alcor 058F:3880, 640 x 480, hand-slid focus) on
the gripper. Windows, the realsense venv (OpenCV with ChArUco); outputs to ~/omni_data/optics/.

    $py = "C:\\Users\\ferna\\.venvs\\realsense\\Scripts\\python.exe"
    & $py wrist_optics.py board          # -> out/wrist_charuco_board.pdf (print at 100%, glue flat)
    & $py wrist_optics.py focus          # live: sharpness + corners found, while sliding the lens
    & $py wrist_optics.py intrinsics [--n 30] [--square-mm 12.7]   # the lens -> wrist_cam_intrinsics.json

The focus: the camera is on the official SO-101 hex-nut wrist mount (wrist_cam_nominal.json: beside the wrist servo,
~7 cm out, looking along the fingers 25 deg in toward them). At the pick's close look (fingertips 8 cm over the object's
top, pick.py hover_dz) it sees the object at ~19 cm along its axis and the floor beyond. Focus at ~19 cm (not on the
fingers: they are only masked out), lock the lens, then calibrate: sliding the lens changes the focal length and the
centre, so a refocus means a new calibration.

The board: 12.7 mm squares (~27 px at 19 cm, ~41 px at 13 cm, for a ~416 px focal length), 9.525 mm 4x4 markers (found
in a render down to 26 px squares); 12 x 16 squares (152 x 203 mm). ChArUco corners carry ids: a partial view is fine.
"""
from __future__ import annotations

import argparse
from pathlib import Path

HERE = Path(__file__).resolve().parent
SX, SY = 12, 16                       # squares (x across the page, y down it)
SQUARE_MM, MARKER_MM = 12.7, 9.525    # 300 / 225 px at 600 dpi: exact on the page
DICT = "DICT_4X4_100"                 # 96 markers; 4x4 bits: bigger cells, found smaller


def board(square_mm: float = SQUARE_MM):
    import cv2
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICT))
    return cv2.aruco.CharucoBoard((SX, SY), square_mm / 1000.0, square_mm * MARKER_MM / SQUARE_MM / 1000.0, d)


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
        font = ImageFont.truetype("arial.ttf", 50)
    except OSError:
        font = ImageFont.load_default()
    y_text = y0 + im.shape[0] + px(4)
    dr.text((x0, y_text), f"Wrist camera ChArUco {SX} x {SY}, squares {SQUARE_MM} mm, markers {MARKER_MM} mm, {DICT}.",
            fill=0, font=font)
    dr.text((x0, y_text + 70), "Print at 100% (Actual size). Measure 10 squares across "
                               f"({10 * SQUARE_MM:.1f} mm) with calipers; glue flat on stiff board, no bubbles.",
            fill=0, font=font)
    yb = y_text + px(14)                                                # a 100 mm check bar
    dr.line([(x0, yb), (x0 + px(100), yb)], fill=0, width=4)
    for k in range(11):
        dr.line([(x0 + px(10 * k), yb), (x0 + px(10 * k), yb - px(3 if k % 5 else 5))], fill=0, width=4)
    dr.text((x0 + px(102), yb - 40), "100 mm", fill=0, font=font)
    out = HERE / "out"
    out.mkdir(exist_ok=True)
    p = out / "wrist_charuco_board.pdf"
    page.convert("1").save(p, resolution=dpi)
    page.resize((W // 6, H // 6)).save(out / "wrist_charuco_board_preview.png")
    print(f"wrote {p}")
    return p


def detector(b=None):
    """ChArUco detection tuned for this soft, cheap lens (Dec 11): wider adaptive thresholds, smaller markers allowed,
    more bit errors corrected, markers refined from the board. On the first five hand-held views it found 71-139
    corners where the defaults found 17-56."""
    import cv2
    dp = cv2.aruco.DetectorParameters()
    dp.adaptiveThreshWinSizeMin, dp.adaptiveThreshWinSizeMax, dp.adaptiveThreshWinSizeStep = 3, 53, 4
    dp.minMarkerPerimeterRate = 0.01
    dp.polygonalApproxAccuracyRate = 0.06
    dp.errorCorrectionRate = 0.8
    dp.perspectiveRemovePixelPerCell = 8
    dp.minOtsuStdDev = 3.0
    cp = cv2.aruco.CharucoParameters()
    cp.tryRefineMarkers = True
    return cv2.aruco.CharucoDetector(b or board(), cp, dp)


def open_camera(index: int):
    import cv2
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        raise SystemExit(f"camera {index} doesn't open (another program has it?)")
    return cap


def focus(index: int) -> None:
    """A live window for setting the lens: the board at the working distance (~13 cm), slide the lens until the
    sharpness number peaks. Sharpness = the variance of the Laplacian in the centre half of the image; corners = the
    ChArUco corners found (all of them in view, sharp: the focus is right). q or Esc ends."""
    import cv2
    cap = open_camera(index)
    det = detector()
    best = 0.0
    while True:
        ok, f = cap.read()
        if not ok:
            continue
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        h, w = g.shape
        sharp = float(cv2.Laplacian(g[h // 4:3 * h // 4, w // 4:3 * w // 4], cv2.CV_64F).var())
        best = max(best, sharp)
        cc, ci, _, _ = det.detectBoard(g)
        n = 0 if ci is None else len(ci)
        if n:
            cv2.aruco.drawDetectedCornersCharuco(f, cc, ci, (0, 255, 0))
        cv2.rectangle(f, (w // 4, h // 4), (3 * w // 4, 3 * h // 4), (255, 200, 0), 1)
        cv2.putText(f, f"sharpness {sharp:6.0f}  (best {best:.0f})  corners {n}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        cv2.putText(f, f"mean {g.mean():.0f}  (dark under ~60: more light)", (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        cv2.imshow("wrist camera focus (q ends)", f)
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            break
    cap.release()
    cv2.destroyAllWindows()


MEASURED = HERE / "wrist_cam_intrinsics.json"
OUT = Path.home() / "omni_data" / "optics"


def detect(gray, b, det):
    """(object points n x 3, image points n x 2, ids) of the ChArUco corners seen, or None."""
    cc, ci, _, _ = det.detectBoard(gray)
    if ci is None or len(ci) < 6:
        return None
    obj, img = b.matchImagePoints(cc, ci)
    return obj.reshape(-1, 3), img.reshape(-1, 2), ci.ravel()


def intrinsics(index: int, n: int, square_mm: float) -> dict:
    """The lens from the board moved in front of the camera. The whole board needn't be in view: any 12+ corners
    count. Keep it at the distance where it is sharp (the lens has little depth of field) and vary where it is in
    the image and its tilt instead. A view is taken when the board is still (two frames within 1.5 px; the camera
    gives ~5-15 fps), 12+ corners are seen and its place / tilt is new (a 3 x 3 grid of the image, 3 tilts: 0-15,
    15-30, 30+ deg). Fits fx, fy, cx, cy, k1, k2, p1, p2 (k3 fixed; a k3-free fit is reported beside it), writes
    wrist_cam_intrinsics.json when the fit is good (rms < 1 px, 15+ views). q or Esc ends early."""
    import json
    import time
    import cv2
    import numpy as np
    b = board(square_mm)
    det = detector(b)
    d = OUT / f"wrist_intr_{time.strftime('%Y%m%d_%H%M%S')}"
    d.mkdir(parents=True, exist_ok=True)
    cap = open_camera(index)
    ok, f = cap.read()
    while not ok:
        ok, f = cap.read()
    h, w = f.shape[:2]
    K0 = np.array([[416.0, 0, w / 2], [0, 416.0, h / 2], [0, 0, 1]])     # a guess (60 deg vertical): only for the bins
    d0 = np.zeros(5)
    views, last, cells = [], None, set()
    print(f"  {w} x {h}; keep the board where it is sharp, part of it is enough; move it to every part of the image "
          f"(corners too) and tilt it 0-40 deg. {n} views wanted (q ends early)", flush=True)
    while len(views) < n:
        ok, f = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        r = detect(gray, b, det)
        show = f.copy()
        why = "no board"
        if r is not None:
            obj, img, ids = r
            for p in img:
                cv2.circle(show, (int(p[0]), int(p[1])), 3, (0, 255, 0), -1)
            common = set(ids) & set(last[2]) if last is not None else set()
            still = len(common) >= 6 and np.median(
                [np.linalg.norm(img[list(ids).index(i)] - last[1][list(last[2]).index(i)]) for i in common]) < 1.5
            okp, rv, tv = cv2.solvePnP(obj, img, K0, d0)
            tilt = np.degrees(np.arccos(abs(cv2.Rodrigues(rv)[0][2, 2]))) if okp else 0.0
            c = img.mean(0)
            key = (min(2, int(3 * c[0] / w)), min(2, int(3 * c[1] / h)), min(2, int(tilt / 15)))
            why = "hold still" if not still else ("seen that: move or tilt" if key in cells else "")
            if len(ids) < 12:
                why = f"{len(ids)} corners (12 wanted)"
            if still and len(ids) >= 12 and key not in cells:
                cells.add(key)
                views.append((obj, img))
                cv2.imwrite(str(d / f"view_{len(views):03d}.png"), f)
                why = f"TAKEN {len(views)}/{n}"
                print(f"  view {len(views)}: {len(ids)} corners, tilt {tilt:.0f} deg, at ({c[0]:.0f}, {c[1]:.0f})",
                      flush=True)
            last = (obj, img, ids)
        else:
            last = None
        for (_, im) in views:                                           # where views were taken: blue
            for p in im[::4]:
                cv2.circle(show, (int(p[0]), int(p[1])), 1, (255, 160, 0), -1)
        cv2.putText(show, f"{len(views)}/{n} {why}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        todo = 27 - len(cells)
        cv2.putText(show, f"sharpness {sharp:.0f}   corners {0 if r is None else len(r[2])}   "
                          f"place/tilt boxes left {todo}", (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        cv2.imshow("wrist camera lens calibration (q ends)", cv2.resize(show, (w * 3 // 2, h * 3 // 2)))
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            break
    cap.release()
    cv2.destroyAllWindows()
    if len(views) < 12:
        raise SystemExit(f"  {len(views)} views: too few to calibrate (12+); run it again")
    objs = [o.astype(np.float32) for o, _ in views]
    imgs = [i.astype(np.float32) for _, i in views]
    rms, K, dist, _, _, std_i, _, per = cv2.calibrateCameraExtended(objs, imgs, (w, h), None, None,
                                                                   flags=cv2.CALIB_FIX_K3)
    rms3, K3, dist3, *_ = cv2.calibrateCameraExtended(objs, imgs, (w, h), None, None)
    dist = dist.ravel()[:5]
    s = std_i.ravel()
    fovy = 2 * np.degrees(np.arctan(h / 2 / K[1, 1]))
    out = dict(
        when=time.strftime("%Y-%m-%d %H:%M"), camera="PC Camera (Alcor 058F:3880)", w=w, h=h, views=len(views),
        square_mm=square_mm, fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]),
        dist=[float(x) for x in dist], fovy_deg=float(fovy), fovx_deg=float(2 * np.degrees(np.arctan(w / 2 / K[0, 0]))),
        sigma=dict(fx=float(s[0]), fy=float(s[1]), cx=float(s[2]), cy=float(s[3]), k=[float(x) for x in s[4:9]]),
        rms_px=float(rms), per_view_rms_px=[float(x) for x in np.ravel(per)],
        k3_free=dict(rms_px=float(rms3), fx=float(K3[0, 0]), dist=[float(x) for x in dist3.ravel()[:5]]),
        folder=str(d), source=f"wrist_optics.py intrinsics {d.name}")
    (d / "intrinsics.json").write_text(json.dumps(out, indent=1))
    print(json.dumps({k: out[k] for k in ("views", "rms_px", "fx", "fy", "cx", "cy", "dist", "fovy_deg", "sigma",
                                          "k3_free")}, indent=1))
    worst = int(np.argmax(per)) + 1
    print(f"  rms {rms:.3f} px (k3 free: {rms3:.3f}); worst view {worst}: {np.max(per):.2f} px; "
          f"vertical field {fovy:.1f} deg", flush=True)
    if rms < 1.0 and len(views) >= 15:
        MEASURED.write_text(json.dumps(out, indent=1) + "\n")
        print(f"  wrote {MEASURED}")
    else:
        print("  not written: rms 1 px or more, or under 15 views (see the folder's views)")
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("board", help="the board's PDF")
    f = sub.add_parser("focus", help="a live window with sharpness and corners found, for setting the lens")
    f.add_argument("--camera", type=int, default=0)
    i = sub.add_parser("intrinsics", help="the lens from the board waved in front of the camera")
    i.add_argument("--camera", type=int, default=0)
    i.add_argument("--n", type=int, default=20, help="views wanted")
    i.add_argument("--square-mm", type=float, default=SQUARE_MM, help="the printed square: calipers over 10 / 10")
    a = ap.parse_args()
    if a.cmd == "board":
        make_pdf()
    elif a.cmd == "focus":
        focus(a.camera)
    elif a.cmd == "intrinsics":
        intrinsics(a.camera, a.n, a.square_mm)


if __name__ == "__main__":
    main()
