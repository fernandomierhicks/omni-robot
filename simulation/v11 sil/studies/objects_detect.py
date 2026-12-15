"""What a pretrained detector names in the sim's home (design.md 4.16; omni_perception objects, Dec 14 2026, study).

The robot's objects node runs Ultralytics' YOLOv8 on Open Images V7 (600 classes) or a COCO model on a camera's
frames. This renders the home (world:=home, the v11 engine's arm robot with the D435 on the riser and the proposed
forward IMX662) at its named places, four headings each, with the sim's person standing 2-3.5 m ahead and the arm
world's toys on the family room's floor, and runs the robot's own code (omni_perception.objects: Detector, filter,
place) on both cameras.

What it answers: which of the sim's things a model names at all (MuJoCo's furniture is boxes and cylinders, its person
capsules and spheres, its toys plain cubes, balls and bricks), how sure, how fast; and whether the place from the
D435's depth lands on the person (the only thing whose truth is one point). Sim renders are not real images: a model's
recall here says little about the real house, its misses on primitives say less.

    python studies/objects_detect.py [--models yolov8s-oiv7,yolo11s] [--quick] [--textures]
Models: ros/tools/detect/export_models.py (omni-detect venv). Results: studies/results/objects_detect/.
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT.parents[1] / "ros" / "src" / "omni_perception"))

from omni_perception import objects as ob  # noqa: E402
from omni_perception.people_vision import Camera  # noqa: E402

OUT = HERE / "results" / "objects_detect"
FRONT_WH = (960, 540)                     # the bridge's front_wh


def model_dir() -> Path:
    return Path(os.environ.get("OMNI_MODEL_DIR") or Path.home() / ".omni_robot" / "models")


def build(textures: bool):
    from bridge_core import CoreConfig, model_params
    from robot_model import build_model
    from sil_pick import PickCameras
    c = CoreConfig(payload="arm", arm_camera="d435", front_cam="imx662", world="home", person=True,
                   objects="toys", n_objects=6, textures=textures)
    p = model_params(c)
    m = build_model(p)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    cams = PickCameras(m, d, p, seed=0)
    return m, d, p, cams


def optical(m, d, cam_id: int, xy, yaw, floor_h: float = 0.0) -> np.ndarray:
    """camera cam_id's optical frame (x right, y down, z along) in the base frame (the floor under the robot, x ahead;
    floor_h: that floor's height in the world: the family room is raised 68 mm)"""
    R = d.cam_xmat[cam_id].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
    c, s = math.cos(yaw), math.sin(yaw)
    Rb = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])
    T = np.eye(4)
    T[:3, :3] = Rb @ R
    p = d.cam_xpos[cam_id] - np.array([xy[0], xy[1], floor_h])
    T[:3, 3] = Rb @ p
    return T


def draw(rgb, dets, path):
    import cv2
    img = np.ascontiguousarray(rgb[:, :, ::-1])
    for k in dets:
        col = (0, 200, 255) if k.label.lower() in ob.PERSON else (80, 220, 80)
        cv2.rectangle(img, (int(k.x0), int(k.y0)), (int(k.x1), int(k.y1)), col, 2)
        txt = f"{k.label} {k.score:.2f}" + (f" {math.hypot(*k.xyz[:2]):.1f}m" if k.xyz else "")
        cv2.putText(img, txt, (int(k.x0) + 2, max(12, int(k.y0) - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1)
    cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, 80])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--models", default="yolov8s-oiv7,yolo11s")
    ap.add_argument("--min-score", type=float, default=0.25)
    ap.add_argument("--quick", action="store_true", help="four places")
    ap.add_argument("--textures", action="store_true", help="the home's procedural textures (home_textures)")
    a = ap.parse_args()
    import home
    from floor import height_at
    m, d, p, cams = build(a.textures)
    base_adr = m.joint("base").qposadr[0]
    z0 = float(d.qpos[base_adr + 2])                # the base's height over a floor at 0 (as built, unsettled)
    person = m.body("person").mocapid[0]
    front_id = m.camera("imx662").id
    fw, fh = FRONT_WH
    m.vis.global_.offwidth = max(m.vis.global_.offwidth, fw)
    m.vis.global_.offheight = max(m.vis.global_.offheight, fh)
    ren_f = mujoco.Renderer(m, fh, fw)
    fy_f = fh / 2 / math.tan(math.radians(float(m.cam_fovy[front_id])) / 2)
    dets_by = {n: ob.Detector(model_dir() / f"{n}.onnx", threads=4, min_score=a.min_score)
               for n in a.models.split(",")}
    ignore = ob.norm_labels(ob.IGNORE)
    (ax, ay), _ = home.ARM_AREA                     # the toys: the D435 sees the floor 0.3-1.3 m ahead
    places = [("toys", (ax - 0.8, ay, 0.0))]
    places += list(home.PLACES.items())[:4] if a.quick else list(home.PLACES.items())
    rng = np.random.default_rng(3)
    out = OUT / ("textured" if a.textures else "plain")
    (out / "frames").mkdir(parents=True, exist_ok=True)
    rows = []
    counts = {f"{n}/{cam}": collections.Counter() for n in dets_by for cam in ("d435", "front")}
    for name, (x, y, yaw_deg) in places:
        for k in range(4):
            yaw = math.radians(yaw_deg + 90 * k)
            h = height_at(p, (x, y))
            d.qpos[base_adr:base_adr + 3] = (x, y, z0 + h)
            d.qpos[base_adr + 3:base_adr + 7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
            r_p, lat = rng.uniform(2.0, 3.5), rng.uniform(-0.6, 0.6)
            px = x + r_p * math.cos(yaw) - lat * math.sin(yaw)
            py = y + r_p * math.sin(yaw) + lat * math.cos(yaw)
            d.mocap_pos[person] = (px, py, height_at(p, (px, py)))
            mujoco.mj_forward(m, d)
            frames = {}
            rgb = cams.color()
            z = cams.depth()
            frames["d435"] = (rgb, np.nan_to_num(z * 1000.0).astype(np.uint16),
                              Camera(cams.Kd, rgb.shape[1], rgb.shape[0], optical(m, d, cams.cl, (x, y), yaw, h)))
            ren_f.update_scene(d, camera=front_id)
            fr = ren_f.render()
            frames["front"] = (fr, None, Camera((fy_f, fy_f, fw / 2, fh / 2), fw, fh,
                                                optical(m, d, front_id, (x, y), yaw, h)))
            pb = (math.cos(yaw) * (px - x) + math.sin(yaw) * (py - y), -math.sin(yaw) * (px - x)
                  + math.cos(yaw) * (py - y))
            row = dict(place=name, heading=k, person_base=[round(pb[0], 2), round(pb[1], 2)], floor_h=round(h, 3),
                       front_cam=[round(v, 3) for v in frames["front"][2].T[:3, 3]],
                       d435=[round(v, 3) for v in frames["d435"][2].T[:3, 3]])
            for n, det in dets_by.items():
                for cam_name, (im, dep, cam) in frames.items():
                    ds = [q for q in det.detect(im) if ob.keep(q, frozenset(), ignore)]
                    for q in ds:
                        ob.place(cam, q, dep)
                    counts[f"{n}/{cam_name}"].update(q.label for q in ds)
                    pers = [q for q in ds if q.label.lower() in ob.PERSON or set(map(str.lower, q.alts)) & ob.PERSON]
                    err = [round(math.hypot(q.xyz[0] - pb[0], q.xyz[1] - pb[1]), 2) for q in pers if q.xyz]
                    row[f"{n}/{cam_name}"] = dict(n=len(ds), ms=round(det.ms, 1),
                                                  labels=[f"{q.label} {q.score:.2f}" for q in ds][:12],
                                                  person=len(pers), person_place_err_m=err)
                    draw(im, ds, out / "frames" / f"{name.replace(' ', '_')}_{k}_{n}_{cam_name}.jpg")
            rows.append(row)
            print(json.dumps(row), flush=True)
    summary = {}
    for key, cnt in counts.items():
        n, cam_name = key.split("/")
        rs = [r[key] for r in rows]
        errs = [e for r in rs for e in r["person_place_err_m"]]
        summary[key] = dict(frames=len(rs), with_person_box=sum(r["person"] > 0 for r in rs),
                            person_place_err_median_m=round(float(np.median(errs)), 2) if errs else None,
                            ms_median=round(float(np.median([r["ms"] for r in rs])), 1),
                            boxes=sum(cnt.values()), labels=dict(cnt.most_common(25)))
    (out / "rows.json").write_text(json.dumps(rows, indent=1))
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(json.dumps(summary, indent=1))


if __name__ == "__main__":
    t = time.time()
    main()
    print(f"{time.time() - t:.0f} s")
