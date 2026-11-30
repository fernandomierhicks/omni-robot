"""A top-down video of a finished home Explore run, rendered offline from its logs (no sim run): the arm step's home world
(MuJoCo, orthographic from above; the house never moves) with the robot at its logged true pose each frame, and over it
what the map hadn't seen yet (dark, from the run's recorded maps/), the trail, the follower's current line, each room
the explorer finished ("Room explored", the console's events) and a panel: mapped area, time, speed, the room. Wheels
and arm are not animated; the live world's toys are not drawn (their places aren't logged).
python render_run.py RUN_DIR [--out out.mp4] [--speed 4] [--fps 25] [--size 1280x720] [--gif out.gif]
Needs a run logged by follow_log.py with maps/ (fx2 on). Windows (OpenGL); the sim venv (imageio-ffmpeg's ffmpeg)."""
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
sys.path.insert(0, str(SIM / "studies"))

ap = argparse.ArgumentParser()
ap.add_argument("run")
ap.add_argument("--out", default="")
ap.add_argument("--speed", type=float, default=4.0, help="sim seconds per video second")
ap.add_argument("--fps", type=int, default=25)
ap.add_argument("--size", default="1280x720")
ap.add_argument("--gif", default="", help="also a GIF (every 3rd frame, half size)")
ap.add_argument("--title", default="Explore from scratch: the room explorer, Fast mode")
a = ap.parse_args()
R = Path(a.run)
W, H = (int(v) for v in a.size.split("x"))
out = Path(a.out) if a.out else SIM / "renders" / f"home_explore_{R.name}.mp4"

import mujoco                                                     # noqa: E402
import floor                                                      # noqa: E402
import home                                                       # noqa: E402
from bridge_core import CoreConfig, model_params                  # noqa: E402
from matplotlib.path import Path as MPath                         # noqa: E402
from robot_model import build_model                               # noqa: E402

# the arm step's home world as run_explore.sh launches it (stack.py's arm defaults, den doors shut)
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
SX, SY, SYAW = home.START                                         # the map frame's origin in the world
c0, s0 = math.cos(math.radians(SYAW)), math.sin(math.radians(SYAW))


def to_world(x, y):
    return SX + c0 * x - s0 * y, SY + s0 * x + c0 * y


# the camera: orthographic straight down over the house's rooms
xs = [v for r in home.ROOMS.values() for v in (r[0], r[2])]
ys = [v for r in home.ROOMS.values() for v in (r[1], r[3])]
CX, CY = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
EXT = max(max(ys) - min(ys), (max(xs) - min(xs)) * H / W) + 1.2   # m: the view's height
PX = H / EXT                                                      # px per m
m.vis.global_.offwidth, m.vis.global_.offheight = W, H
m.vis.global_.orthographic = 1
m.vis.global_.fovy = EXT
m.vis.headlight.ambient[:] = (0.30, 0.30, 0.30)          # the house's pale floors wash out under the full headlight
m.vis.headlight.diffuse[:] = (0.22, 0.22, 0.22)
m.vis.headlight.specular[:] = (0.0, 0.0, 0.0)
m.light_diffuse[:] *= 0.55
m.light_specular[:] = 0.0
ren = mujoco.Renderer(m, H, W)
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = (CX, CY, 0.0)
cam.distance, cam.elevation, cam.azimuth = 40.0, -90.0, 90.0


def px(wx, wy):
    return W / 2 + (wx - CX) * PX, H / 2 - (wy - CY) * PX


# every pixel's point in the map frame (for the unseen overlay)
gx, gy = np.meshgrid(CX + (np.arange(W) + 0.5 - W / 2) / PX, CY - (np.arange(H) + 0.5 - H / 2) / PX)
mxp, myp = c0 * (gx - SX) + s0 * (gy - SY), -s0 * (gx - SX) + c0 * (gy - SY)
house_px = np.zeros((H, W), bool)                                 # inside the house's rooms (the rest: the ground)
for r in home.ROOMS.values():
    house_px |= (gx >= r[0] - 0.15) & (gx <= r[2] + 0.15) & (gy >= r[1] - 0.15) & (gy <= r[3] + 0.15)

# the run's logs
rows = [r for r in csv.DictReader(open(R / "log.csv", encoding="utf-8")) if r["mission"] == "EXPLORE"]
T = np.array([float(r["t"]) for r in rows])
TX = np.array([float(r["tx"]) for r in rows])
TY = np.array([float(r["ty"]) for r in rows])
TYAW = np.array([float(r["tyaw"]) for r in rows])
V = np.array([float(r["v"]) for r in rows])
TASK = [r["task"] for r in rows]
maps = sorted((R / "maps").glob("*.npz"))
MT = np.array([float(np.load(f)["t"]) for f in maps])
lines = json.load(open(R / "lines.json")) if (R / "lines.json").exists() else []
LT = np.array([L["t"] for L in lines])
evs = [json.loads(s) for s in open(R / "console_events.jsonl")] if (R / "console_events.jsonl").exists() else []
DONE = [(e["t"], e["ev"]["text"]) for e in evs if "Room explored" in e["ev"].get("text", "")]
places = json.load(open(ROOT / "ros/maps/home.places.json"))["rooms"]
polys = {k: MPath(np.array(v)) for k, v in places.items()}       # the map (truth) frame


def room(x, y):
    for k, P in polys.items():
        if P.contains_point((x, y)):
            return k
    return ""


def font(size, bold=False):
    for name in (("segoeuib.ttf" if bold else "segoeui.ttf"), "arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


F_BIG, F_MED, F_SM, F_XS = font(int(H * 0.06), True), font(int(H * 0.028), True), font(int(H * 0.025)), font(int(H * 0.021))

# the room each "Room explored" left: where the robot was then
done_rooms = []
for td, _ in DONE:
    i = min(np.searchsorted(T, td), len(T) - 1)
    done_rooms.append((td, room(TX[i], TY[i]) or "a room"))

ff = None
try:
    import imageio_ffmpeg
    ff = imageio_ffmpeg.get_ffmpeg_exe()
except ImportError:
    sys.exit("needs imageio-ffmpeg (the sim venv has it)")
out.parent.mkdir(parents=True, exist_ok=True)
enc = subprocess.Popen([ff, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                        "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                        "-preset", "medium", str(out)], stdin=subprocess.PIPE)
gif_frames = []
t_start, t_end = T[0], T[-1]
n = int((t_end - t_start) * a.fps / a.speed) + a.fps * 3          # 3 s held on the last frame
peak, last_map_i, unseen = 0.0, -1, None
known_m2 = 0.0
for k in range(n):
    t = min(t_start + k * a.speed / a.fps, t_end)
    i = min(np.searchsorted(T, t), len(T) - 1)
    x, y, yaw = TX[i], TY[i], TYAW[i]
    wx, wy = to_world(x, y)
    d.qpos[qa:qa + 3] = (wx, wy, z0 + floor.height_at(params, (wx, wy)))
    h = 0.5 * (yaw + math.radians(SYAW))
    d.qpos[qa + 3:qa + 7] = (math.cos(h), 0.0, 0.0, math.sin(h))
    mujoco.mj_kinematics(m, d)
    ren.update_scene(d, camera=cam)
    img = ren.render().astype(np.float32)
    img[~house_px] = img[~house_px] * 0.28 + np.array([38, 34, 30]) * 0.72      # the ground outside, dark
    # what the map hadn't seen yet: dark
    j = int(np.searchsorted(MT, t, side="right")) - 1
    if j != last_map_i:
        last_map_i = j
        if j >= 0:
            z = np.load(maps[j])
            g, res, ox, oy = z["data"], float(z["res"]), float(z["ox"]), float(z["oy"])
            known_m2 = float(np.count_nonzero(g >= 0)) * res * res
            ci = np.floor((mxp - ox) / res).astype(int)
            ri = np.floor((myp - oy) / res).astype(int)
            ok = (ci >= 0) & (ri >= 0) & (ci < g.shape[1]) & (ri < g.shape[0])
            seen = np.zeros((H, W), bool)
            seen[ok] = g[ri[ok], ci[ok]] >= 0
            unseen = house_px & ~seen
        else:
            unseen = house_px.copy()
    if unseen is not None:
        img[unseen] = img[unseen] * 0.33 + np.array([20, 22, 30]) * 0.67
    frame = Image.fromarray(img.clip(0, 255).astype(np.uint8))
    dr = ImageDraw.Draw(frame, "RGBA")
    # the trail (older: fainter), the current line (white)
    i0 = 0
    pts = [px(*to_world(TX[q], TY[q])) for q in range(i0, i + 1, 4)]
    for q in range(1, len(pts)):
        f = q / max(len(pts) - 1, 1)
        dr.line([pts[q - 1], pts[q]], fill=(255, 170, 60, int(70 + 150 * f)), width=2)
    if len(LT):
        li = int(np.searchsorted(LT, t, side="right")) - 1
        if li >= 0 and t - LT[li] < 30 and TASK[i].startswith("Exploring:"):
            lp = [px(*to_world(*p)) for p in lines[li]["pts"]]
            if len(lp) > 1:
                dr.line(lp, fill=(255, 255, 255, 200), width=2)
                dr.ellipse([lp[-1][0] - 5, lp[-1][1] - 5, lp[-1][0] + 5, lp[-1][1] + 5], outline=(120, 230, 255, 255), width=2)
    rx, ry = px(wx, wy)                                           # the robot, ringed (it is small from up here)
    rr = 0.42 * PX
    dr.ellipse([rx - rr, ry - rr, rx + rr, ry + rr], outline=(90, 220, 255, 255), width=3)
    sx, sy = px(SX, SY)
    dr.rectangle([sx - 6, sy - 6, sx + 6, sy + 6], outline=(255, 255, 255, 230), width=2)
    # the panel
    peak = max(peak, V[i])
    done_now = [r for td, r in done_rooms if td <= t]
    pw, ph = int(W * 0.25), int(H * 0.31)
    x0p, y0p = W - pw - 16, 16
    dr.rounded_rectangle([x0p, y0p, x0p + pw, y0p + ph], 12, fill=(16, 20, 28, 220))
    dr.text((x0p + 16, y0p + 12), "MAPPED", font=F_XS, fill=(170, 180, 195))
    dr.text((x0p + 16, y0p + 32), f"{known_m2:.0f} m²", font=F_BIG, fill=(110, 230, 140))
    dr.text((x0p + 16, y0p + 32 + int(H * 0.075)), f"speed {V[i]:.2f} m/s   peak {peak:.1f}", font=F_SM, fill=(220, 225, 235))
    mm, ss = divmod(t - t_start, 60.0)
    dr.text((x0p + 16, y0p + 32 + int(H * 0.115)), f"time {int(mm)}:{ss:04.1f}", font=F_MED, fill=(255, 255, 255))
    task = TASK[i]
    rm = room(x, y)
    state = ("done: back at the start" if t >= t_end else "driving home" if "driving back" in task
             else f"exploring: {rm}" if rm else "exploring")
    dr.text((x0p + 16, y0p + 32 + int(H * 0.165)), state, font=F_SM, fill=(255, 215, 120))
    recent = [(td, r) for td, r in done_rooms if 0 <= t - td < 3.0 * a.speed]
    if recent:
        td, r = recent[-1]
        msg = f"{r} explored: on to the next room"
        tw = dr.textlength(msg, font=F_MED)
        dr.rounded_rectangle([W / 2 - tw / 2 - 16, 14, W / 2 + tw / 2 + 16, 14 + int(H * 0.06)], 10,
                             fill=(30, 110, 60, 225))
        dr.text((W / 2 - tw / 2, 18), msg, font=F_MED, fill=(255, 255, 255))
    # footer and scale
    foot = (f"{a.speed:g}x time-lapse  ·  {a.title}  ·  sim world:=home, run {R.name}  ·  dark = not yet seen  ·  "
            f"orange = path, white = its line")
    fw = dr.textlength(foot, font=F_XS)
    dr.rounded_rectangle([W - fw - 28, H - 36, W - 12, H - 8], 8, fill=(16, 20, 28, 210))
    dr.text((W - fw - 20, H - 33), foot, font=F_XS, fill=(225, 230, 240))
    bx, by = 20, H - 30
    dr.rounded_rectangle([bx - 8, by - 26, bx + 2 * PX + 10, by + 14], 8, fill=(16, 20, 28, 210))
    dr.text((bx, by - 24), "2 m", font=F_XS, fill=(240, 240, 240))
    dr.rectangle([bx, by, bx + 2 * PX, by + 5], fill=(240, 240, 240, 255))
    enc.stdin.write(frame.tobytes())
    if a.gif and k % 3 == 0:
        gif_frames.append(frame.resize((W // 2, H // 2)))
    if k % 200 == 0:
        print(f"frame {k}/{n}  t {t - t_start:5.1f} s", flush=True)
enc.stdin.close()
enc.wait()
print("wrote", out)
if a.gif:
    gif_frames[0].save(a.gif, save_all=True, append_images=gif_frames[1:], duration=int(3000 / a.fps), loop=0,
                       optimize=True)
    print("wrote", a.gif)
