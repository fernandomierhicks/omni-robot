"""The arm <-> D435 touch target (Dec 8): one white PLA print that lies on the floor in front of the arm. The camera
measures it (its tags in the colour, its flat tops and faces in the depth) and the arm touches it (the fixed fingertip
seated in a cone socket on each of its four posts), so camera and arm are tied to the same physical thing with no
model of either in between. Fernando (Dec 8): "3d print something ... a known surface at a known distance and we can
calibrate both systems"; floor heights and distances too.

    C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe cal_target.py      # build, check, write out/

The target (its frame: the plate's bottom face, centred; x away from the camera when it lies in front of the arm, y left,
z up; mm):
  * a plate 170 x 120 x 5;
  * four posts 26 x 26 of different heights (tops at z 15, 20, 35 and 50: the depth's heights and range checked at four
    levels), each with a 90 deg cone socket in its top (16 mm across, the apex 8 mm down): the fixed finger's tip,
    straight down, sits in it at one point (SEAT, from the official finger's mesh: its tip is a 3.7 x 2.5 mm flat
    that meets the cone's wall 1-2 mm up);
  * the tag cube's three tags (tag36h11 ids 101-103, 30 mm; the tag sheet has a spare set) on paper in 0.4 mm recesses
    on the plate's top, each with its top edge (the notch) toward the camera (TAG_TOP; as Fernando glued them, Dec 8):
    the cube and the target are never in view together;
  * labels engraved 0.4 mm: each post's height, each tag's id, CAMERA at the near edge.
Print: the plate's bottom on the bed, no supports (the sockets open upward; their 45 deg walls face up). 0.4 mm chamfer
round the bed face. White PLA (the depth sees it best).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from build123d import (Align, Box, Color, Cone, Face, Location, Plane, Text, chamfer, export_step, export_stl,
                       extrude)

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
CUBE_DIR = HERE.parent / "tag_cube"
sys.path.insert(0, str(CUBE_DIR))
from tag_cube import PAPER, RECESS, RECESS_D, T_G_J, TAG  # noqa: E402

PLATE = (170.0, 120.0, 5.0)              # x, y, z
POST = 26.0
POSTS = {"P20": (-66.0, 36.0, 20.0),      # name: x, y, top z (the floor at z 0); P20 near but to the side:
         # straight in front of the tags it hid a third of tag 103 from the pen camera (Dec 8)
         "P35": (66.0, 36.0, 35.0),
         "P50": (66.0, -36.0, 50.0),
         # Dec 8: a fourth, the lowest (apex 7 mm up, nearer the grasps' height), in the free near corner. Not lower: the
         # moving jaw, 0-20 deg open, hangs beside the post only 0.1-2 mm above the apex (its mesh), so an apex under
         # ~6 mm would put it on the plate unless opened past 30 deg
         "P15": (-66.0, -36.0, 15.0)}
CONE_D, CONE_H = 16.0, 8.0               # the socket: 90 deg, 16 across at the top, the apex 8 down
TAGS = {103: (-25.0, 0.0), 101: (20.0, 30.0), 102: (20.0, -30.0)}   # each tag's centre on the plate's top
# each tag's top edge: -1 toward the camera (-x; the printed target's tags were glued so, Dec 8: the first look fitted
# 95 px with them drawn the other way, 0.55 px turned), +1 away from it (the drawing before)
TAG_TOP = -1
BED_CHAMFER = 0.4
LABEL_H, LABEL_D = 4.0, 0.4
FINGER = CUBE_DIR / "reference" / "wrist_roll_follower_so101_v1.stl"


def build(labels: bool = True):
    X, Y, Z = PLATE
    body = Box(X, Y, Z, align=(Align.CENTER, Align.CENTER, Align.MIN))
    body = chamfer([e for e in body.edges() if abs(e.center().Z) < 1e-6], BED_CHAMFER)
    for name, (x, y, top) in POSTS.items():
        body = body.fuse(Box(POST, POST, top - Z + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN))
                         .moved(Location((x, y, Z - 0.01))))
    for name, (x, y, top) in POSTS.items():
        cone = Cone(0.0, CONE_D / 2 + 0.01, CONE_H + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN))
        body -= cone.moved(Location((x, y, top - CONE_H)))
    for i, (x, y) in TAGS.items():
        body -= Box(RECESS, RECESS, RECESS_D + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Location((x, y, Z - RECESS_D)))
        body -= Box(1.6, 1.6, RECESS_D + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(   # the top's notch
            Location((x + TAG_TOP * (RECESS / 2 + 0.8 - 0.01), y, Z - RECESS_D)))
    if not labels:
        return body
    labels = {"CAMERA": (-PLATE[0] / 2 + 5.0, 0.0, 90.0)}
    for name, (x, y, top) in POSTS.items():
        labels[name[1:]] = (x - POST / 2 - 5.0 if x > 0 else x + POST / 2 + 5.0, y, 90.0)
    for i, (x, y) in TAGS.items():
        labels[str(i)] = (x - RECESS / 2 - 4.5, y, 90.0)
    for s, (x, y, rot) in labels.items():
        a = math.radians(rot)
        pl = Plane(origin=(x, y, Z), x_dir=(math.cos(a), math.sin(a), 0), z_dir=(0, 0, 1))
        body -= extrude(pl * Text(s, LABEL_H, align=(Align.CENTER, Align.CENTER)), -LABEL_D)
    return body


def tag_pose(x, y) -> np.ndarray:
    """T_target_tag (m): the solver's tag frame (z out of the face, x right, y up as the image is read), its top edge
    toward TAG_TOP * x (-1: toward the camera), the paper's face RECESS_D - PAPER below the plate's top."""
    n, up = np.array([0.0, 0.0, 1.0]), np.array([float(TAG_TOP), 0.0, 0.0])
    M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2] = np.cross(up, n), up, n
    M[:3, 3] = np.array([x, y, PLATE[2] - (RECESS_D - PAPER)]) / 1000.0
    return M


def seat() -> dict:
    """Where the fixed finger, straight down, sits in a 90 deg cone: the point S of the gripper's frame G (mm) that lies
    on the cone's apex when seated (the finger lowered until it meets the wall, then moved sideways to where it sinks
    furthest: the cone centres it). The finger's last 8 mm, from the official mesh (J frame), into G (T_G_J)."""
    m = trimesh.load(FINGER)
    s = m.sample(300000) * 1000.0
    s = s[s[:, 2] > s[:, 2].max() - 8.0]
    G = (T_G_J[:3, :3] @ s.T).T + T_G_J[:3, 3]       # the tip toward G's -z
    r_axis = np.array([0.0, 0.0, -1.0])               # the cone's axis points up out of the socket: G's +z; the finger
    best = None                                       # comes down along -z
    tip = G[np.argmin(G[:, 2])]
    for dx in np.arange(-4.0, 4.01, 0.05):
        for dy in np.arange(-4.0, 4.01, 0.05):
            a = tip[:2] + (dx, dy)
            # the apex's height when the finger rests on the wall: every point at least its radial distance above it
            az = float(np.min(G[:, 2] - np.hypot(G[:, 0] - a[0], G[:, 1] - a[1])))
            if best is None or az > best[0]:
                best = (az, a[0], a[1])
    az, ax, ay = best
    contact = G[np.abs((G[:, 2] - az) - np.hypot(G[:, 0] - ax, G[:, 1] - ay)) < 0.15]
    return dict(S_G_mm=[round(ax, 3), round(ay, 3), round(az, 3)], tip_G_mm=[round(float(v), 3) for v in tip],
                tip_above_apex_mm=round(float(tip[2] - az), 3),
                contact_ring_mm=[round(float(contact[:, 2].min() - az), 2), round(float(contact[:, 2].max() - az), 2)],
                note="the finger straight down (G's z vertical); a tilt of t deg moves the seat ~ 2 mm x sin(t)")


def geometry_json(st: dict) -> dict:
    return dict(
        frame="the plate's bottom face, centred; x away from the camera, y left, z up (m)",
        plate_m=[v / 1000 for v in PLATE], post_m=POST / 1000,
        sockets={n: dict(apex=[x / 1000, y / 1000, (top - CONE_H) / 1000], top=[x / 1000, y / 1000, top / 1000])
                 for n, (x, y, top) in POSTS.items()},
        cone=dict(d_m=CONE_D / 1000, h_m=CONE_H / 1000, angle_deg=90.0),
        family="tag36h11", tags={str(i): dict(T_target_tag=tag_pose(x, y).tolist(), size_m=TAG / 1000)
                                 for i, (x, y) in TAGS.items()},
        seat=st, mesh="cal_target.stl (mm, the target's frame)")


def main():
    OUT.mkdir(exist_ok=True)
    body = build()
    solids = body.solids()
    bb = body.bounding_box()
    st = seat()
    verts, tris = build(labels=False).tessellate(0.02, 0.2)    # the labels' letters tessellate into slivers
    m = trimesh.Trimesh(np.array([(v.X, v.Y, v.Z) for v in verts]), np.array(tris), process=True)
    d = m.face_normals[:, 2]
    zc = m.triangles_center[:, 2]
    overhang = float(m.area_faces[(d < -math.cos(math.radians(46))) & (zc > BED_CHAMFER + 0.05)].sum())   # the bed chamfer is 45
    report = dict(solids=len(solids), valid=bool(body.is_valid), volume_mm3=round(body.volume),
                  mass_g_est=[round(body.volume * 1.24e-3 * f) for f in (0.45, 0.7)],
                  size_mm=[round(bb.size.X, 1), round(bb.size.Y, 1), round(bb.size.Z, 1)],
                  fits_252=bool(max(bb.size.X, bb.size.Y) <= 252.0), overhang_mm2=round(overhang, 1), seat=st)
    print(json.dumps(report, indent=1))
    (OUT / "check.json").write_text(json.dumps(report, indent=1))
    (OUT / "cal_target_geometry.json").write_text(json.dumps(geometry_json(st), indent=1))
    body.label, body.color = "cal_target", Color(0.97, 0.97, 0.95)
    export_step(body, str(OUT / "cal_target.step"))
    export_stl(body, str(OUT / "cal_target.stl"))
    print("wrote", OUT / "cal_target.step", OUT / "cal_target.stl", OUT / "cal_target_geometry.json")
    fails = [k for k, ok in (("solid", len(solids) == 1 and body.is_valid), ("bed", report["fits_252"]),
                             ("overhang", overhang < 5.0)) if not ok]
    if fails:
        print("CHECK FAIL:", fails)
        sys.exit(1)
    print("checks ok")


if __name__ == "__main__":
    main()
