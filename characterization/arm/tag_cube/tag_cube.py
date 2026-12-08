"""The SO-101 <-> D435 calibration cube (omni_calib item 9, keyed): a 40 mm white PLA cube that slides over the tip of the
arm's fixed finger, three tag36h11 30 mm tags (ids 101-103) on paper in 0.4 mm recesses, held by the moving jaw.

    C:/Users/ferna/.venvs/omni-robot-sim/Scripts/python.exe tag_cube.py          # build, check, write out/

How it sits (the finger's own geometry, `reference/Wrist_Roll_Follower_SO101.step`: the official SO-101 part, the same
as Fernando's printed Ender_Follower_SO101 plate: volume 56 618 vs 56 639 mm^3, surfaces within the 0.34 mm sampling
noise, checked Dec 6). The finger has no holes to bolt to, so:
  * a socket the shape of the finger's last 37 mm (1 mm slabs, each the convex hull of the finger in it, so the grip
    ridges' tips and the outer lattice's windows don't matter), slid on from the tip; its shape keys the turn;
  * datums: the finger's last inner flat (x -7.9 in the part's frame, z 96-105, parallel to the finger: the flats
    behind it stand back 2 and 3.7 mm and sit clear, since the socket must pass the tip) bears on the socket's inner
    wall at zero clearance, and the fingertip bottoms on the socket's end;
    0.15 mm each side across the finger, 0.4 mm on the outer (sloped) side;
  * the clamp is the moving jaw: closed (goal past where it meets the cube), it presses the cube's plain jaw-side face,
    which pushes the socket's inner wall onto the finger's inner flats: no wedge (the flats run along the finger). Push
    the cube on until the tip bottoms, then close the jaw. No screw: it comes off by hand.

Which faces carry tags: the riser D435 looks 30 deg down at a thin wedge over the floor, so with the cube in its view
(and inside pen.PEN_BOX) the faces turned to it are the entry face (no room: the socket), the outer face and the two
sides (a 60 000-pose count, Dec 6: entry 311, outer 306, -y 186, +y 152 of 554 views; the end and jaw-side faces
never). Tags: 101 +y side, 102 -y side, 103 outer face.

Frames: J = the fixed jaw part's STEP frame (x toward the moving jaw, z along the finger to its tip). The robot's
arm_gripper frame G is J turned 180 deg about x and shifted (the sim's geom: pos (0, -0.218, 0.950) mm, quat 0 1 0 0),
so the config's tool point, G (-7.9, -0.218, -98.13) mm, is J (-7.9, 0, 99.08): on the inner face 6.3 mm from the tip.
The block frame is the cube's centre with J's axes; each tag's frame is the solver's (z out of the face, x right, y up
as the official image is read). out/tag_cube_geometry.json holds T_gripper_block and each T_block_tag for
omni_calib.arm_calib.

Print: the end face on the bed, the entry face up, no supports: the socket opens upward and narrows down (its walls
lean 0-20 deg, no overhang), the three tag faces are vertical sides. 0.4 mm chamfer round the bed face (elephant's
foot). White PLA.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from build123d import (Align, Box, Color, Compound, Face, Location, Plane, Polyline, Pos, Rot, Text, chamfer,
                       export_step, export_stl, extrude, import_step, loft, make_face)
from shapely import set_precision
from shapely.geometry import LineString, MultiPoint, Polygon

HERE = Path(__file__).resolve().parent
REF = HERE / "reference"
OUT = HERE / "out"

# -- dimensions (mm, J frame) -----------------------------------------------------------------------------------------
CUBE = 40.0
X0, X1 = -40.0, 0.0               # across the finger: the jaw-side face at x 0 (the inner flats at -7.9 .. -11.6)
Y0, Y1 = -20.0, 20.0
TIP_Z = 105.375                    # the fingertip (the part's max z)
END_WALL = 3.3                     # past the tip
Z1 = TIP_Z + END_WALL              # 108.675: the end face (on the bed)
Z0 = Z1 - CUBE                     # 68.675: the entry face (up)
SLAB = 1.0
CLR_INNER, CLR_Y, CLR_OUTER = 0.0, 0.15, 0.40
LEAD_IN = 0.8                      # entry flare, mm
BED_CHAMFER = 0.4
TAG = 30.0                         # tag36h11 black square incl. its black border (8 cells of 3.75)
TAG_PAPER = 37.5                   # with the white 1-cell margin: the cut line
RECESS = 37.9                      # 0.2 mm round the paper
RECESS_D = 0.4
PAPER = 0.1                        # 80 g/m^2 office paper + glue: the tag's plane is RECESS_D - PAPER below the face

# tags: id -> (face centre, outward normal, the tag's up (y) direction), J frame; every top toward the entry face (up
# as printed and as he holds it to glue)
CX, CY, CZ = (X0 + X1) / 2, 0.0, (Z0 + Z1) / 2
TAGS = {
    101: ((CX, Y1, CZ), (0, 1, 0), (0, 0, -1)),      # +y side
    102: ((CX, Y0, CZ), (0, -1, 0), (0, 0, -1)),     # -y side
    103: ((X0, CY, CZ), (-1, 0, 0), (0, 0, -1)),     # the outer face (away from the moving jaw)
}
# the official tag36h11 bit grids (black border included; 1 = white), read from OpenCV's DICT_APRILTAG_36h11 turned
# 180 deg (omni_calib README: OpenCV's are the official images turned) and checked by pupil_apriltags: right id, corners
# bottom-left first counter-clockwise; id 0 equals omni_calib/test/test_detect.py's TAG36H11_0 (Dec 6)
TAG_BITS = {
    101: ["00000000", "00110010", "01011100", "00111010", "01101010", "00100110", "01011110", "00000000"],
    102: ["00000000", "01001010", "01010100", "01101010", "01000110", "00011110", "00011100", "00000000"],
    103: ["00000000", "01001100", "01001010", "00110010", "00100110", "01001100", "00100110", "00000000"],
}
FACE_WORDS = {101: "+y side", 102: "-y side", 103: "outer face (away from the moving jaw)"}

# the robot's arm_gripper frame from J (simulation/v11 sil/arm_so101.py, the wrist_roll_follower geom)
T_G_J = np.array([[1, 0, 0, 0.0], [0, -1, 0, -0.218214], [0, 0, -1, 0.949706], [0, 0, 0, 1]])
# the moving jaw in G (arm_so101.py: body pos/quat, joint about its z, geom pos (0, 0, 18.9) mm)
JAW_BODY = (np.array([20.2, 18.8, -23.4]), (0.707107, 0.707107, -1.85362e-08, 1.85362e-08))
PRINT_UP_J = (0, 0, -1)            # the entry face up


def quat_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def Tm(R, p):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, p
    return M


# -- the finger's sections --------------------------------------------------------------------------------------------

def finger_points(jaw, z: float) -> np.ndarray:
    """The finger's outline points (x, y) in the plane z (J)."""
    sec = jaw.intersect(Face.make_rect(300, 300, Plane.XY.offset(z)))
    pts = []
    for f in (sec.faces() if sec else []):
        for e in f.edges():
            for t in np.linspace(0, 1, 24):
                v = e @ t
                pts.append((v.X, v.Y))
    return np.array(pts)


def socket_slabs(jaw):
    """[(z_lo, z_hi, polygon)]: each 1 mm slab of the socket, the convex hull of the finger in it and in every slab
    nearer the tip (so it slides on: near the tip the inner flat stands 3.7 mm proud of the ones behind it, which then
    sit clear; the datum is the last flat, x -7.9, z 96-105, where the jaw presses), grown by the clearances (a Minkowski sum with the rectangle x [-CLR_OUTER, CLR_INNER], y +-CLR_Y)."""
    edges = list(np.arange(Z0, TIP_Z, SLAB)) + [TIP_Z]
    cache = {}

    def pts(z):
        z = round(float(min(z, TIP_Z - 0.02)), 3)
        if z not in cache:
            cache[z] = finger_points(jaw, z)
        return cache[z]
    out = []
    acc = np.zeros((0, 2))
    # from the tip toward the entry, each slab keeps everything nearer the tip: what passes through it as it slides on
    for a, b in reversed(list(zip(edges[:-1], edges[1:]))):
        acc = np.vstack([acc] + [p for p in (pts(a), pts((a + b) / 2), pts(b)) if len(p)])
        acc = np.array(MultiPoint([tuple(p) for p in acc]).convex_hull.exterior.coords)
        hull = Polygon(acc)
        corners = [(dx, dy) for dx in (-CLR_OUTER, CLR_INNER) for dy in (-CLR_Y, CLR_Y)]
        grown = MultiPoint([(x + dx, y + dy) for x, y in hull.exterior.coords for dx, dy in corners]).convex_hull
        out.append((a, b, set_precision(grown, 0.01)))
    return out[::-1]


def prism(poly: Polygon, z0: float, z1: float):
    pts = [(x, y, z0) for x, y in list(poly.exterior.coords)[:-1]]
    return extrude(make_face(Polyline(*pts, close=True)), z1 - z0, dir=(0, 0, 1))


def lead_in(poly: Polygon):
    """A flare at the entry: the first slab's outline grown LEAD_IN at the face, lofted to itself LEAD_IN inside."""
    c = poly.centroid
    r = max(poly.bounds[2] - poly.bounds[0], poly.bounds[3] - poly.bounds[1]) / 2
    s = 1 + LEAD_IN / r
    big = [(c.x + (x - c.x) * s, c.y + (y - c.y) * s) for x, y in list(poly.exterior.coords)[:-1]]
    small = list(poly.exterior.coords)[:-1]
    f0 = make_face(Polyline(*[(x, y, Z0 - 0.01) for x, y in big], close=True))
    f1 = make_face(Polyline(*[(x, y, Z0 + LEAD_IN) for x, y in small], close=True))
    return loft([f0, f1], ruled=True)


# -- the cube -----------------------------------------------------------------------------------------------------------

def tag_frame(i):
    c, n, up = (np.array(v, float) for v in TAGS[i])
    x = np.cross(up, n)
    return x, up, n, c


def build(jaw):
    cube = Box(X1 - X0, Y1 - Y0, Z1 - Z0, align=(Align.MIN, Align.MIN, Align.MIN)).moved(Location((X0, Y0, Z0)))
    bed_edges = [e for e in cube.edges() if abs(e.center().Z - Z1) < 1e-6]
    cube = chamfer(bed_edges, BED_CHAMFER)
    slabs = socket_slabs(jaw)
    sock = [prism(p, a - (0.01 if k == 0 else 0), b + (0 if k == len(slabs) - 1 else 0.01))
            for k, (a, b, p) in enumerate(slabs)]
    sock.append(lead_in(slabs[0][2]))
    body = cube - sock[0].fuse(*sock[1:])
    # tag recesses, each with a 1.6 mm notch at its top edge's centre (the tag's top goes there)
    for i in TAGS:
        x, up, n, c = tag_frame(i)
        body -= extrude(Plane(origin=tuple(c), x_dir=tuple(x), z_dir=tuple(n)) * Face.make_rect(RECESS, RECESS),
                        -RECESS_D)
        nc = c + up * (RECESS / 2)
        body -= extrude(Plane(origin=tuple(nc), x_dir=tuple(x), z_dir=tuple(n)) * Face.make_rect(1.6, 1.6), -RECESS_D)
    # labels on the entry face (no tag there; it faces up as printed): each id beside its face, "JAW" by the jaw's face
    labels = {"101": (CX, Y1 - 4.5, 0), "102": (CX, Y0 + 4.5, 180), "103": (X0 + 4.0, CY, -90),
              "JAW": (X1 - 4.0, CY, 90)}
    for s, (lx, ly, rot) in labels.items():
        t = Text(s, 3.6, align=(Align.CENTER, Align.CENTER))
        a = math.radians(rot)
        # read from outside the entry face (looking along +z J): its normal is -z
        pl = Plane(origin=(lx, ly, Z0), x_dir=(math.cos(a), math.sin(a), 0), z_dir=(0, 0, -1))
        body -= extrude(pl * t, -0.4)
    return body, slabs


# -- checks -----------------------------------------------------------------------------------------------------------

def mesh_of(shape, tol=0.02):
    verts, tris = shape.tessellate(tol, 0.2)
    return trimesh.Trimesh(np.array([(v.X, v.Y, v.Z) for v in verts]), np.array(tris), process=True)


def overhang_mm2(m: trimesh.Trimesh, up) -> float:
    """Area facing down more than 45 deg off vertical, as printed (up = the print's up), the bed face left out."""
    up = np.asarray(up, float)
    d = m.face_normals @ up
    z = m.triangles_center @ up
    down = (d < -math.cos(math.radians(45))) & (z > z.min() + 0.05)
    return float(m.area_faces[down].sum())


def bed_fit(m: trimesh.Trimesh, up) -> dict:
    up = np.asarray(up, float)
    a = np.cross(up, [1, 0, 0]) if abs(up[0]) < 0.9 else np.cross(up, [0, 1, 0])
    a /= np.linalg.norm(a)
    b = np.cross(up, a)
    P = np.c_[m.vertices @ a, m.vertices @ b]
    best = None
    for t in np.arange(0, 90, 0.5):
        c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
        Q = P @ np.array([[c, -s], [s, c]])
        e = Q.max(0) - Q.min(0)
        if best is None or e.max() < best[0]:
            best = (float(e.max()), t, e.tolist())
    return dict(footprint_mm=[round(v, 2) for v in best[2]], angle_deg=best[1], fits=best[0] <= 252.0,
                spare_mm=round(252.0 - best[0], 1))


def jaw_vertices(deg: float) -> np.ndarray:
    jm = trimesh.load(REF / "moving_jaw_so101_v1.stl", force="mesh")
    jm.apply_scale(1000)
    V = jm.vertices + [0, 0, 18.9]
    p, q = JAW_BODY
    a = math.radians(deg)
    Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    M = np.linalg.inv(T_G_J) @ Tm(quat_R(q), p) @ Tm(Rz, [0, 0, 0])
    return V @ M[:3, :3].T + M[:3, 3]


def jaw_on_cube() -> dict:
    """The moving jaw closing on the cube (the drawing's jaw; model degrees): where it first meets the jaw-side face
    (x 0), and that the meeting points are on the face (inside its y, z), not on an edge."""
    lo, hi = np.array([X0, Y0, Z0]), np.array([X1, Y1, Z1])
    rows = []
    for deg10 in range(200, -101, -2):
        deg = deg10 / 10
        W = jaw_vertices(deg)
        inside = np.all((W > lo) & (W < hi), axis=1)
        outside = np.linalg.norm(np.maximum(np.maximum(lo - W, W - hi), 0), axis=1)
        dmin = float(outside.min()) if not inside.any() else -float(np.min(np.minimum(W - lo, hi - W), axis=1)[inside].max())
        rows.append((deg, dmin))
        if inside.any():
            hit = W[inside]
            return dict(contact_model_deg=deg, contact_real_deg_est=round(deg + 8.0, 1),
                        contact_x=[round(float(hit[:, 0].min()), 2), round(float(hit[:, 0].max()), 2)],
                        contact_y=[round(float(hit[:, 1].min()), 2), round(float(hit[:, 1].max()), 2)],
                        contact_z=[round(float(hit[:, 2].min()), 2), round(float(hit[:, 2].max()), 2)],
                        on_jaw_face=bool(hit[:, 0].min() > X1 - 1.0 and hit[:, 1].min() > Y0 + 1 and
                                         hit[:, 1].max() < Y1 - 1 and hit[:, 2].min() > Z0 + 1 and
                                         hit[:, 2].max() < Z1 - 1),
                        clear_mm_at_model_deg={d: round(v, 1) for d, v in rows[::10]})
    return dict(contact_model_deg=None)


def geometry_json() -> dict:
    T_G_block = T_G_J @ Tm(np.eye(3), [CX, CY, CZ])
    tags = {}
    for i in TAGS:
        x, up, n, c = tag_frame(i)
        origin = c - n * (RECESS_D - PAPER) - np.array([CX, CY, CZ])
        tags[str(i)] = dict(T_block_tag=(Tm(np.column_stack([x, up, n]), origin / 1000)).tolist(), size_m=TAG / 1000,
                            face=FACE_WORDS[i])
    T = T_G_block.copy()
    T[:3, 3] /= 1000
    tool_J = (np.linalg.inv(T_G_J) @ [-7.9, -0.218121, -98.1274, 1])[:3]
    return dict(
        about="the keyed tag cube on the SO-101's fixed finger (characterization/arm/tag_cube), held by the closed "
              "moving jaw: poses in m; T_gripper_block = arm_gripper -> the cube's centre; T_block_tag = the cube -> "
              "each tag (z out of the face, x right, y up as the official image reads), the tag plane 0.3 mm under "
              "the face (paper in a 0.4 mm recess). The config's tool point in the jaw part's frame, mm: " +
              ", ".join(f"{v:.2f}" for v in tool_J),
        family="tag36h11", T_gripper_block=T.tolist(), tags=tags,
        seat=dict(inner_clearance_mm=CLR_INNER, side_clearance_mm=CLR_Y, outer_clearance_mm=CLR_OUTER,
                  tip_clearance_mm=0.0, clamp="the moving jaw closed on the jaw-side face"))


def main():
    OUT.mkdir(exist_ok=True)
    jaw = import_step(REF / "Wrist_Roll_Follower_SO101.step")
    body, slabs = build(jaw)
    solids = body.solids()
    print(f"solids {len(solids)}, valid {body.is_valid}, volume {body.volume:.0f} mm^3")
    m = mesh_of(body)
    oh = overhang_mm2(m, PRINT_UP_J)
    fit = bed_fit(m, PRINT_UP_J)
    finger = jaw.intersect(Box(80, 80, 60, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, Z0 - 5))))
    finger = Compound(list(finger.solids()))
    inter = body.intersect(finger)
    clash = sum(s.volume for s in inter.solids()) if inter else 0.0
    jc = jaw_on_cube()
    report = dict(solids=len(solids), valid=bool(body.is_valid), volume_mm3=round(body.volume),
                  mass_g_est=[round(body.volume * 1.24e-3 * f) for f in (0.45, 0.7)], bed=fit,
                  print_up="the entry face up (J -z), the end face on the bed",
                  overhang_mm2=round(oh, 1), finger_clash_mm3=round(clash, 3), jaw=jc, slabs=len(slabs))
    print(json.dumps(report, indent=1))
    (OUT / "check.json").write_text(json.dumps(report, indent=1))
    (OUT / "tag_cube_geometry.json").write_text(json.dumps(geometry_json(), indent=1))
    # print STEP / STL: the cube alone as printed (the end face down at z 0)
    pr = Rot(180, 0, 0) * body                    # J -z -> world +z
    bb = pr.bounding_box()
    pr = Pos(-bb.min.X, -bb.min.Y, -bb.min.Z) * pr
    pr.label, pr.color = "tag_cube", Color(0.97, 0.97, 0.95)
    export_step(pr, str(OUT / "tag_cube_print.step"))
    export_stl(pr, str(OUT / "tag_cube_print.stl"))
    # assembly STEP in J: the fixed jaw (reference), the cube, the moving jaw where it meets the cube (a mesh: not in
    # the STEP; its contact is in check.json)
    jaw_ref = jaw.moved(Location((0, 0, 0)))
    jaw_ref.label, jaw_ref.color = "SO-101 fixed jaw (reference)", Color(0.35, 0.35, 0.37)
    body.label, body.color = "tag_cube", Color(0.97, 0.97, 0.95)
    export_step(Compound(children=[jaw_ref, body], label="tag_cube_on_fixed_jaw"), str(OUT / "tag_cube_assembly.step"))
    for old in ("tag_cube_assembly_screw.step",):
        (OUT / old).unlink(missing_ok=True)
    print("wrote", OUT / "tag_cube_print.step", OUT / "tag_cube_assembly.step", OUT / "tag_cube_geometry.json")
    fails = []
    if len(solids) != 1 or not body.is_valid:
        fails.append("solid")
    if not fit["fits"]:
        fails.append("bed")
    if clash > 0.5:
        fails.append(f"finger clash {clash:.2f} mm^3")
    if oh > 60.0:                          # the recesses' 0.4 mm roofs and notches are ~50 mm^2
        fails.append(f"overhang {oh:.1f} mm^2")
    if not jc.get("on_jaw_face"):
        fails.append(f"the moving jaw doesn't meet the jaw-side face cleanly: {jc}")
    if fails:
        print("CHECK FAIL:", fails)
        sys.exit(1)
    print("checks ok")


if __name__ == "__main__":
    main()
