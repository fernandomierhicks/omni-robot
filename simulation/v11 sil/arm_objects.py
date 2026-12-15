"""Loose things on the floor for the arm to pick up (design.md 11, Oct 24): params.floor_objects.

Each object is a free body: kind "box" (size = full x, y, z), "cylinder" (lying along its x: size = (length, d, d)),
"puck" (a cylinder standing on its end: size = (d, d, h)), "sphere" (size = (d, d, d)), at (x, y) on the floor in the
world frame, turned yaw deg. Shapes of more than one part (Dec 9, the grasp planner's study: studies/grasp_bench.py):
"ell" (two 20 mm bars at a right angle: size = the L's (x, y, z)), "mug" (a cup with a handle on its +x side: size =
(d, d, h)), "hammer" (a 14 mm handle along x with a head at its +x end: size = (length, head's width, head's height);
its centre of mass toward the head). Contacts: the floor, walls,
the robot's structure (bumper, bin) and each other (bit 1), and the arm's finger pads (bit 8: conaffinity 9). The
wheels' rollers only touch the floor, so the robot could drive through an object below the bumper (bottom ~50 mm):
the pick task stops short of them. Stiff contacts (solref 4 ms) so a grasped toy doesn't sink into the pads.

SETS are the object sets the pick studies and the ROS world use: small toys and household clutter, 12-60 mm across
(the gripper opens to ~84 mm, its fingers are 15 mm wide), 6-60 g (est, printed or moulded plastic).
"""

from __future__ import annotations

import math

import numpy as np

KINDS = ("box", "cylinder", "puck", "sphere", "ell", "mug", "hammer")
CONTYPE, CONAFFINITY = 1, 9
PARKED_X = 30.0                   # m: an object this far out is parked (sim_world.World): no contacts, no weight

# name: (kind, size xyz m, rgba, kg)
CATALOG = {
    "cube30": ("box", (0.03, 0.03, 0.03), (0.85, 0.15, 0.12, 1), 0.020),
    "cube40": ("box", (0.04, 0.04, 0.04), (0.12, 0.35, 0.85, 1), 0.035),
    "brick": ("box", (0.048, 0.024, 0.015), (0.95, 0.75, 0.1, 1), 0.012),       # a large building brick
    "crayon": ("cylinder", (0.09, 0.012, 0.012), (0.2, 0.7, 0.25, 1), 0.008),
    "marker": ("cylinder", (0.13, 0.018, 0.018), (0.1, 0.1, 0.1, 1), 0.015),
    "ball40": ("sphere", (0.04, 0.04, 0.04), (0.95, 0.45, 0.1, 1), 0.025),
    "cap": ("puck", (0.03, 0.03, 0.012), (0.9, 0.9, 0.95, 1), 0.004),          # a bottle cap
    "block": ("box", (0.06, 0.03, 0.03), (0.55, 0.2, 0.7, 1), 0.040),
    # ai_robot_architecture.md 5.2: "go get the purple square object" (block is the same purple, the wrong shape;
    # cube30 the right shape, red)
    "cube40_purple": ("box", (0.04, 0.04, 0.04), (0.55, 0.2, 0.75, 1), 0.035),
    # larger things left on a floor (the Launcher's clutter, sim_world.py; est sizes and masses): the boxes, bag,
    # basket and stool reach the lidar's 15 cm plane, the shoes don't (the bumper finds them), the play ball rolls
    "box_big": ("box", (0.55, 0.40, 0.40), (0.72, 0.56, 0.38, 1), 3.0),       # a moving box
    "box_small": ("box", (0.40, 0.30, 0.30), (0.78, 0.62, 0.42, 1), 1.5),
    "bag": ("box", (0.42, 0.22, 0.34), (0.15, 0.22, 0.32, 1), 2.0),            # a backpack
    "shoe": ("box", (0.28, 0.10, 0.11), (0.3, 0.2, 0.15, 1), 0.4),
    "basket": ("puck", (0.45, 0.45, 0.35), (0.85, 0.85, 0.8, 1), 1.5),         # a laundry basket
    "stool": ("puck", (0.32, 0.32, 0.45), (0.45, 0.3, 0.2, 1), 3.0),
    "ball_big": ("sphere", (0.22, 0.22, 0.22), (0.9, 0.2, 0.25, 1), 0.3),      # a play ball
    # shapes a footprint's box misreads (Dec 9; est sizes and masses): an L-shaped toy, a plastic mug, a toy hammer
    "ell": ("ell", (0.08, 0.06, 0.025), (0.2, 0.6, 0.85, 1), 0.030),
    "mug": ("mug", (0.05, 0.05, 0.06), (0.9, 0.85, 0.7, 1), 0.080),
    "hammer": ("hammer", (0.13, 0.04, 0.025), (0.8, 0.3, 0.1, 1), 0.060),
}
SETS = {
    "toys": ("cube30", "cube40", "brick", "crayon", "ball40", "block"),
    "clutter": ("marker", "cap", "brick", "cube30", "crayon", "cube40"),
    "obstacles": ("box_big", "box_small", "bag", "shoe", "shoe", "basket", "stool", "ball_big"),
    # the AI's find-by-colour-and-shape scene: one purple cube among a purple block, a red cube, a blue cube, an orange
    # ball and a green crayon (n_objects 6 takes each once; more repeat them)
    "colours": ("cube40_purple", "block", "cube30", "cube40", "ball40", "crayon"),
    # building blocks for the Block tower (studies/arm_carry.py): 40 mm cubes in two colours
    "blocks": ("cube40", "cube40_purple", "cube40", "cube40_purple"),
    "shapes": ("ell", "mug", "hammer"),
}
EXACT = ("colours", "blocks")               # sets taken in order (each thing once), not drawn at random


def name_of(o) -> str | None:
    """The catalog name of a params.floor_objects entry (kind, size, x, y, yaw, rgba, kg), or None."""
    for n, (kind, size, rgba, kg) in CATALOG.items():
        if kind == o[0] and tuple(size) == tuple(o[1]) and tuple(rgba) == tuple(o[5]):
            return n
    return None


def objects_for(names, xy, yaw_deg) -> tuple:
    """params.floor_objects entries for catalog names at positions (world) and yaws."""
    out = []
    for n, (x, y), a in zip(names, xy, yaw_deg):
        kind, size, rgba, kg = CATALOG[n]
        out.append((kind, size, float(x), float(y), float(a), rgba, kg))
    return tuple(out)


def scatter(names, centre, radius: float, seed: int = 0, min_gap: float = 0.25, keep_out=None) -> tuple:
    """Catalog objects scattered in a disc around centre (world), at least min_gap apart (and outside keep_out =
    ((x, y), r))."""
    rng = np.random.default_rng(seed)
    pts = []
    while len(pts) < len(names):
        r, a = radius * math.sqrt(rng.random()), rng.uniform(0, 2 * math.pi)
        p = (centre[0] + r * math.cos(a), centre[1] + r * math.sin(a))
        if any(math.hypot(p[0] - q[0], p[1] - q[1]) < min_gap for q in pts):
            continue
        if keep_out is not None and math.hypot(p[0] - keep_out[0][0], p[1] - keep_out[0][1]) < keep_out[1]:
            continue
        pts.append(p)
    return objects_for(names, pts, rng.uniform(0, 180, len(names)))


def floor_height(p, xy) -> float:
    """The floor under a thing (floor.height_at; parked things, far outside every room, get 0)."""
    from floor import height_at
    return height_at(p, xy)


def height(o) -> float:
    kind, size = o[0], o[1]
    return size[2] if kind in ("box", "puck", "ell", "mug", "hammer") else size[1]


def _parts(kind: str, size) -> tuple:
    """(geoms' MuJoCo attributes (type, size, pos, quat), the centre of mass (body frame)) of a shape: its middle at the
    body's origin, half its height up."""
    L, W, H = size
    if kind == "ell":                                   # bars 20 mm wide: along x on the -y side, along y on the +x side
        a, b = (L * 0.02, 0.02 * W)
        parts = ((f'type="box" size="{L / 2:.5g} 0.01 {H / 2:.5g}"', (0.0, -W / 2 + 0.01, 0.0), None),
                 (f'type="box" size="0.01 {W / 2:.5g} {H / 2:.5g}"', (L / 2 - 0.01, 0.0, 0.0), None))
        com = ((b * (L / 2 - 0.01)) / (a + b), (a * (-W / 2 + 0.01)) / (a + b), 0.0)
        return parts, com
    if kind == "mug":                                   # the cup, a handle on its +x side half way up
        parts = ((f'type="cylinder" size="{L / 2:.5g} {H / 2:.5g}"', (0.0, 0.0, 0.0), None),
                 (f'type="box" size="0.005 0.005 {0.3 * H:.5g}"', (L / 2 + 0.005, 0.0, 0.0), None))
        return parts, (0.0, 0.0, -0.1 * H)
    if kind == "hammer":                                # a 14 mm handle on the floor, a 25 mm head at the +x end
        hl = L - 0.025
        parts = ((f'type="cylinder" size="0.007 {hl / 2:.5g}"', (-L / 2 + hl / 2, 0.0, -H / 2 + 0.007),
                  "0.7071068 0 0.7071068 0"),
                 (f'type="box" size="0.0125 {W / 2:.5g} {H / 2:.5g}"', (L / 2 - 0.0125, 0.0, 0.0), None))
        return parts, (0.25 * L, 0.0, 0.0)              # most of its mass in the head
    raise ValueError(kind)


def world_xml(p) -> str:
    out = []
    for k, (kind, size, x, y, yaw, rgba, kg) in enumerate(p.floor_objects):
        if kind not in KINDS:
            raise ValueError(f"floor object {k}: kind {kind!r}")
        h = height((kind, size))
        a = math.radians(yaw) / 2
        if kind == "box":
            geom = f'type="box" size="{size[0] / 2:.5g} {size[1] / 2:.5g} {size[2] / 2:.5g}"'
        elif kind == "cylinder":                        # lying: its axis along the body's x
            geom = f'type="cylinder" size="{size[1] / 2:.5g} {size[0] / 2:.5g}" quat="0.7071068 0 0.7071068 0"'
        elif kind == "puck":
            geom = f'type="cylinder" size="{size[0] / 2:.5g} {size[2] / 2:.5g}"'
        else:
            geom = f'type="sphere" size="{size[0] / 2:.5g}"'
        inertia = kg * (max(size) ** 2) / 10
        parked = x >= PARKED_X           # floats where it is, touching nothing, until sim_world puts it in the house
        ct, ca = (0, 0) if parked else (CONTYPE, CONAFFINITY)
        gc = ' gravcomp="1"' if parked else ""
        z0 = floor_height(p, (x, y))                    # on a rug or a raised floor (the home's family room)
        if kind in ("ell", "mug", "hammer"):
            parts, com = _parts(kind, size)
            geoms = "".join(
                f'<geom name="{f"obj{k}" if n == 0 else f"obj{k}_{n}"}" {g} pos="{px:.5g} {py:.5g} {pz:.5g}"' + (f' quat="{qt}"' if qt else "")
                + f' contype="{ct}" conaffinity="{ca}" condim="4" friction="0.8 0.01 0.0002" solref="0.004 1" '
                f'solimp="0.95 0.99 0.001" density="0" rgba="{" ".join(f"{c:.3g}" for c in rgba)}"/>'
                for n, (g, (px, py, pz), qt) in enumerate(parts))
            out.append(f'<body name="obj{k}" pos="{x:.5g} {y:.5g} {z0 + h / 2 + 0.0005:.5g}" quat="{math.cos(a):.7g} 0 0 {math.sin(a):.7g}"{gc}>'
                       f'<freejoint name="obj{k}"/><inertial pos="{com[0]:.5g} {com[1]:.5g} {com[2]:.5g}" mass="{kg:.5g}" '
                       f'diaginertia="{inertia:.3g} {inertia:.3g} {inertia:.3g}"/>{geoms}</body>')
            continue
        out.append(f'<body name="obj{k}" pos="{x:.5g} {y:.5g} {z0 + h / 2 + 0.0005:.5g}" quat="{math.cos(a):.7g} 0 0 {math.sin(a):.7g}"{gc}>'
                   f'<freejoint name="obj{k}"/><inertial pos="0 0 0" mass="{kg:.5g}" diaginertia="{inertia:.3g} {inertia:.3g} {inertia:.3g}"/>'
                   f'<geom name="obj{k}" {geom} contype="{ct}" conaffinity="{ca}" condim="4" friction="0.8 0.01 0.0002" '
                   f'solref="0.004 1" solimp="0.95 0.99 0.001" density="0" rgba="{" ".join(f"{c:.3g}" for c in rgba)}"/></body>')
    return "".join(out)


def positions(m, d) -> np.ndarray:
    """(n, 3) world positions of the floor objects (the sim's truth: scoring only)."""
    out = []
    k = 0
    while True:
        try:
            out.append(d.xpos[m.body(f"obj{k}").id].copy())
        except KeyError:
            break
        k += 1
    return np.array(out).reshape(-1, 3)
