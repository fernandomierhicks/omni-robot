"""A video of a robustness Go To tour, rendered offline from its logs (no sim run): the arm step's home world (MuJoCo)
seen by a camera following the robot from above and behind, the robot at its logged true pose, the people where the
sim walked them and the dropped things where they lay (scene.jsonl, scene_log.py), the goal and the trail drawn in the
scene; an inset of the whole house; a banner at each encounter; a panel: the goal, goals reached, time, speed, the
closest person. Wheels and arm are not animated.

    python render_tour.py RUN_DIR [--out out.mp4] [--speed 3] [--fps 25] [--size 1280x720]

Windows (OpenGL); the sim venv (imageio-ffmpeg's ffmpeg)."""
import argparse
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[4]
SIM = ROOT / "simulation" / "v11 sil"
sys.path.insert(0, str(SIM))

ap = argparse.ArgumentParser()
ap.add_argument("run")
ap.add_argument("--out", default="")
ap.add_argument("--speed", type=float, default=3.0, help="sim seconds per video second")
ap.add_argument("--fps", type=int, default=25)
ap.add_argument("--size", default="1280x720")
ap.add_argument("--max-s", type=float, default=0.0, help="render only the first this many sim s (0: all)")
a = ap.parse_args()
R = Path(a.run)
W, H = (int(v) for v in a.size.split("x"))
out = Path(a.out) if a.out else SIM / "renders" / f"home_robust_tour_{R.name}.mp4"

import mujoco                                                     # noqa: E402
import floor                                                      # noqa: E402
import home                                                       # noqa: E402
import sim_world                                                  # noqa: E402
from bridge_core import CoreConfig, model_params                  # noqa: E402
from robot_model import build_model                               # noqa: E402

cfg = CoreConfig(base="drawn", payload="arm", objects="toys", n_objects=6, arm_camera="d435", arm_model="simple",
                 front_cam="none", live_world=True, world="home",
                 home_doors=(("den 1", 0.0), ("den 2", 0.0), ("den 3", 0.0), ("den 4", 0.0)), start=home.START)
params = model_params(cfg)
m = build_model(params)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
base = m.body("base").id
qa = m.jnt_qposadr[m.body_jntadr[base]]
z0 = float(d.qpos[qa + 2])
SX, SY, SYAW = home.START
c0, s0 = math.cos(math.radians(SYAW)), math.sin(math.radians(SYAW))
PEOPLE = [m.body(n).mocapid[0] for n in [f"person_{k + 1}" for k in range(1, sim_world.PEOPLE_MAX)] + ["person"]]
OBJ_ADR = {}
for k in range(64):
    try:
        OBJ_ADR[k] = m.jnt_qposadr[m.body_jntadr[m.body(f"obj{k}").id]]
    except KeyError:
        break
PARKED = {k: d.qpos[adr:adr + 7].copy() for k, adr in OBJ_ADR.items()}


def to_world(x, y):
    return SX + c0 * x - s0 * y, SY + s0 * x + c0 * y


# -- the run's logs ----------------------------------------------------------------------------------------------------
rows = list(csv.DictReader(open(R / "log.csv", encoding="utf-8")))
ev = json.load(open(R / "events.json"))["events"]
legs = [e for e in ev if "leg" in e]
T = np.array([float(r["t"]) for r in rows])
TX, TY = np.array([float(r["tx"]) for r in rows]), np.array([float(r["ty"]) for r in rows])
TYAW, V = np.array([float(r["tyaw"]) for r in rows]), np.array([float(r["v"]) for r in rows])
scene = [json.loads(s) for s in open(R / "scene.jsonl")]
ST = np.array([s["t"] for s in scene])
t_start = legs[0]["t0"] - 1.0
t_end = legs[-1]["t1"] + 2.0
if a.max_s:
    t_end = min(t_end, t_start + a.max_s)
EVENT_TEXT = {"headon": "A person walks head-on down its route", "cross": "A person crosses its route",
              "stand": "A person walks into its route and stands there 8 s",
              "drop_low": "A shoe dropped on its route (below the lidar: only the camera sees it)",
              "block": "A big box blocks its route for 25 s"}
banners = []
for e in ev:
    if "event" in e and e.get("ok"):
        k = e["event"]
        txt = EVENT_TEXT.get(k) or f"A {e['rep'].get('kind', 'thing').replace('_', ' ')} dropped on its route"
        banners.append((e["t"], txt, (200, 120, 30) if k in ("headon", "cross", "stand") else (40, 100, 170)))
    elif e["what"].startswith("block taken away"):
        banners.append((e["t"], "The box is taken away again", (60, 120, 70)))


def leg_at(t):
    for k, l in enumerate(legs):
        if t <= l["t1"]:
            return k, l
    return len(legs) - 1, legs[-1]


def font(size, bold=False):
    for name in (("segoeuib.ttf" if bold else "segoeui.ttf"), "arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


F_BIG, F_MED, F_SM, F_XS = font(int(H * 0.05), True), font(int(H * 0.03), True), font(int(H * 0.026)), font(int(H * 0.021))

# -- the inset: the whole house from above, rendered once ------------------------------------------------------------
IW = int(H * 0.40)
xs = [v for r in home.ROOMS.values() for v in (r[0], r[2])]
ys = [v for r in home.ROOMS.values() for v in (r[1], r[3])]
ICX, ICY = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
IEXT = max(max(xs) - min(xs), max(ys) - min(ys)) + 0.8
IPX = IW / IEXT
m.vis.global_.offwidth, m.vis.global_.offheight = max(W, IW), max(H, IW)
m.vis.global_.orthographic = 1
m.vis.global_.fovy = IEXT
ren_i = mujoco.Renderer(m, IW, IW)
cam_i = mujoco.MjvCamera()
cam_i.type = mujoco.mjtCamera.mjCAMERA_FREE
cam_i.lookat[:] = (ICX, ICY, 0.0)
cam_i.distance, cam_i.elevation, cam_i.azimuth = 40.0, -90.0, 90.0
d.qpos[qa:qa + 3] = (60.0, 60.0, z0)                              # the robot out of the inset's picture
mujoco.mj_kinematics(m, d)
ren_i.update_scene(d, camera=cam_i)
inset0 = Image.fromarray((ren_i.render().astype(np.float32) * 0.75).clip(0, 255).astype(np.uint8))
VIEW = 8.0                                                        # m: the main view's height, straight down
m.vis.global_.fovy = VIEW
m.vis.headlight.ambient[:] = (0.30, 0.30, 0.30)                  # the pale floors wash out under the full headlight
m.vis.headlight.diffuse[:] = (0.22, 0.22, 0.22)
m.vis.headlight.specular[:] = (0.0, 0.0, 0.0)
m.light_diffuse[:] *= 0.55
m.light_specular[:] = 0.0
ren = mujoco.Renderer(m, H, W)
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.distance, cam.elevation, cam.azimuth = 30.0, -90.0, 90.0


def ipx(wx, wy):
    return IW / 2 + (wx - ICX) * IPX, IW / 2 - (wy - ICY) * IPX


def add_geom(scn, gtype, size, pos, rgba, mat=None):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, gtype, np.asarray(size, float), np.asarray(pos, float),
                        np.eye(3).ravel() if mat is None else np.asarray(mat, float).ravel(), np.asarray(rgba, np.float32))
    scn.ngeom += 1


def add_line(scn, p0, p1, width, rgba):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(),
                        np.asarray(rgba, np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, np.asarray(p0, float), np.asarray(p1, float))
    scn.ngeom += 1


try:
    import imageio_ffmpeg
    ff = imageio_ffmpeg.get_ffmpeg_exe()
except ImportError:
    sys.exit("needs imageio-ffmpeg (the sim venv has it)")
out.parent.mkdir(parents=True, exist_ok=True)
enc = subprocess.Popen([ff, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                        "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "21",
                        "-preset", "medium", str(out)], stdin=subprocess.PIPE)
n = int((t_end - t_start) * a.fps / a.speed) + a.fps * 2
look = None
min_clear_leg, leg_k_seen = 9.0, -1
for f in range(n):
    t = min(t_start + f * a.speed / a.fps, t_end)
    i = min(int(np.searchsorted(T, t)), len(T) - 1)
    wx, wy = to_world(TX[i], TY[i])
    yaw = TYAW[i] + math.radians(SYAW)
    d.qpos[qa:qa + 3] = (wx, wy, z0 + floor.height_at(params, (wx, wy)))
    d.qpos[qa + 3:qa + 7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
    sc = scene[min(int(np.searchsorted(ST, t)), len(scene) - 1)]
    for k, mid in enumerate(PEOPLE):
        if k < len(sc["persons"]):
            px_, py_, pyaw, _ = sc["persons"][k]
            d.mocap_pos[mid] = (px_, py_, 0.0)
            d.mocap_quat[mid] = (math.cos(pyaw / 2), 0.0, 0.0, math.sin(pyaw / 2))
        else:
            d.mocap_pos[mid] = (50.0 + 3 * k, 50.0, 0.0)
    shown = {o[0]: o for o in sc["objs"]}
    for k, adr in OBJ_ADR.items():
        d.qpos[adr:adr + 7] = shown[k][2:9] if k in shown else PARKED[k]
    mujoco.mj_kinematics(m, d)
    # the camera follows the robot, smoothed
    target = np.array([wx, wy, 0.2])
    look = target if look is None else look + (target - look) * 0.12
    cam.lookat[:] = look
    ren.update_scene(d, camera=cam)
    scn = ren.scene
    k_leg, leg = leg_at(t)
    gx, gy = to_world(*leg["goal"][:2])
    add_geom(scn, mujoco.mjtGeom.mjGEOM_CYLINDER, (0.22, 0.004, 0), (gx, gy, 0.08), (0.2, 0.9, 0.4, 0.55))
    add_geom(scn, mujoco.mjtGeom.mjGEOM_CYLINDER, (0.015, 0.45, 0), (gx, gy, 0.5), (0.2, 0.9, 0.4, 0.9))
    i0 = int(np.searchsorted(T, max(leg["t0"], t - 40.0)))
    pts = [(*to_world(TX[q], TY[q]), 0.09) for q in range(i0, i + 1, 3)]
    for p0, p1 in zip(pts, pts[1:]):
        add_line(scn, p0, p1, 0.02, (1.0, 0.6, 0.15, 0.9))
    for p in sc["persons"]:                                       # a ring round each person, above the furniture
        add_geom(scn, mujoco.mjtGeom.mjGEOM_CYLINDER, (0.34, 0.003, 0), (p[0], p[1], 2.0), (1.0, 0.25, 0.15, 0.55))
    add_geom(scn, mujoco.mjtGeom.mjGEOM_CYLINDER, (0.30, 0.003, 0), (wx, wy, 2.0), (0.3, 0.85, 1.0, 0.22))
    img = ren.render()
    frame = Image.fromarray(img)
    dr = ImageDraw.Draw(frame, "RGBA")
    # the inset: the house, the trail of the tour so far, people, the goal, the robot
    ins = inset0.copy()
    di = ImageDraw.Draw(ins, "RGBA")
    j0 = int(np.searchsorted(T, t_start))
    tr = [ipx(*to_world(TX[q], TY[q])) for q in range(j0, i + 1, 6)]
    if len(tr) > 1:
        di.line(tr, fill=(255, 160, 40, 230), width=2)
    for p in sc["persons"]:
        x_, y_ = ipx(p[0], p[1])
        di.ellipse([x_ - 4, y_ - 4, x_ + 4, y_ + 4], fill=(255, 80, 60, 255))
    for o in sc["objs"]:
        x_, y_ = ipx(o[2], o[3])
        di.rectangle([x_ - 3, y_ - 3, x_ + 3, y_ + 3], fill=(90, 170, 255, 255))
    x_, y_ = ipx(gx, gy)
    di.ellipse([x_ - 5, y_ - 5, x_ + 5, y_ + 5], outline=(60, 240, 120, 255), width=2)
    x_, y_ = ipx(wx, wy)
    di.ellipse([x_ - 5, y_ - 5, x_ + 5, y_ + 5], fill=(90, 220, 255, 255), outline=(255, 255, 255, 255))
    frame.paste(ins, (16, H - IW - 16))
    dr.rectangle([16, H - IW - 16, 16 + IW, H - 16], outline=(230, 230, 230, 200), width=1)
    # the panel
    if k_leg != leg_k_seen:
        leg_k_seen, min_clear_leg = k_leg, 9.0
    for p in sc["persons"]:
        min_clear_leg = min(min_clear_leg, math.hypot(p[0] - wx, p[1] - wy) - 0.225 - 0.16)
    done = sum(1 for l in legs if l["t1"] <= t and l["task"].startswith("Arrived"))
    pw, ph = int(W * 0.30), int(H * 0.27)
    x0p, y0p = W - pw - 16, 16
    dr.rounded_rectangle([x0p, y0p, x0p + pw, y0p + ph], 12, fill=(16, 20, 28, 215))
    dr.text((x0p + 16, y0p + 10), f"GO TO {k_leg + 1}/{len(legs)}", font=F_XS, fill=(170, 180, 195))
    dr.text((x0p + 16, y0p + 30), leg["leg"], font=F_BIG, fill=(110, 230, 140))
    mm, ss = divmod(t - t_start, 60.0)
    dr.text((x0p + 16, y0p + 30 + int(H * 0.07)), f"time {int(mm)}:{ss:04.1f}   speed {V[i]:.2f} m/s",
            font=F_SM, fill=(225, 230, 240))
    dr.text((x0p + 16, y0p + 30 + int(H * 0.11)), f"goals reached {done}", font=F_SM, fill=(225, 230, 240))
    near = "-" if min_clear_leg > 8 else f"{max(min_clear_leg, 0) * 100:.0f} cm"
    dr.text((x0p + 16, y0p + 30 + int(H * 0.15)), f"closest person this leg: {near}", font=F_SM,
            fill=(255, 140, 110) if min_clear_leg < 0.10 else (225, 230, 240))
    # the banner
    live = [b for b in banners if 0 <= t - b[0] < 3.0 * a.speed]
    if live:
        tb, txt, col = live[-1]
        tw = dr.textlength(txt, font=F_MED)
        dr.rounded_rectangle([W / 2 - tw / 2 - 18, H * 0.06, W / 2 + tw / 2 + 18, H * 0.06 + int(H * 0.065)], 10,
                             fill=(*col, 230))
        dr.text((W / 2 - tw / 2, H * 0.06 + 6), txt, font=F_MED, fill=(255, 255, 255))
    if t >= t_end - 1.0:
        msg = f"Tour done: {done} of {len(legs)} goals reached"
        tw = dr.textlength(msg, font=F_BIG)
        dr.rounded_rectangle([W / 2 - tw / 2 - 20, H * 0.42, W / 2 + tw / 2 + 20, H * 0.42 + int(H * 0.09)], 12,
                             fill=(20, 90, 50, 235))
        dr.text((W / 2 - tw / 2, H * 0.42 + 8), msg, font=F_BIG, fill=(255, 255, 255))
    foot = (f"{a.speed:g}x  ·  robustness Go To tour, sim world:=home, run {R.name}  ·  red rings: people (sim)  ·  "
            f"orange: the robot's path  ·  green: the goal")
    fw = dr.textlength(foot, font=F_XS)
    dr.rounded_rectangle([W - fw - 28, H - 36, W - 12, H - 8], 8, fill=(16, 20, 28, 210))
    dr.text((W - fw - 20, H - 33), foot, font=F_XS, fill=(225, 230, 240))
    enc.stdin.write(frame.tobytes())
    if f % 250 == 0:
        print(f"frame {f}/{n}  t {t - t_start:5.1f} s", flush=True)
enc.stdin.close()
enc.wait()
print("wrote", out)
