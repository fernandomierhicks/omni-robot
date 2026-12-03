"""v15 second-floor fins, lidar and pedestal (Nov 14 2026, PROPOSAL; replaces v14's chassis.py fins, which were patched onto the mid deck).

Library: chassis_mid.py builds the fins (build_fins) once it knows the deck's free plan and the heights of everything that stands on the deck;
upper.py reads the fins' top interface (FINS, FIN_DIMS, fin_xy, floor_pts, FIN_FLANGE).

What stays from v14 (the second floor's interface and the lidar's view, unchanged):
 * five fins, each in a vertical plane through the lidar's axis (x LIDAR_X): the spine behind it (bearing 180), two side fins (+-136.7, the
   rays under the arm riser's rear corners), two front fins (+-36). At the scan plane the lidar sees only a web edge-on: only a 5 mm web
   (a wedge as wide as its own shadow) crosses SUPPORT_PLANE_BAND; a 16 mm flange the fin's whole length under the second floor (z 176.5);
   the floor's M3 x 12 come down into it at the same points (floor_pts).
 * the fins print upside down on their flange, without supports.
What is new (Fernando's review, Nov 14: "redesign the fins"):
 * the lower edge is GENERATED, not drawn: a height map of everything above the deck (the pods' moving parts in five poses from droop to
   bump with the wheel's revolved envelope, plungers and springs; the towers, their bolts and nuts; the pedestal and the lidar; the battery
   straps over the deck) gives, along each fin, the lowest z its lower edge may come down to (+3 mm to moving parts, +2 to static, then
   R_EDGE all round). Where nothing stands and the deck is solid underneath, the fin stands on the deck (a foot); where the deck is open,
   its edge stays NOFOOT over the deck plane; long feet get lightening arches. Change the pods, the deck or what stands on it and the fins
   follow on the next build.
 * every foot is held by M3 x 25 pan heads up from under the deck (counterbored) into Ø2.8 pilots along the fin's print axis, placed where
   screw_ok (chassis_mid: off the seams, other screws, the battery, the stand pads, the bumper tabs) allows. No long bolts (v14's front fins
   had an M3 x 130, then x 90, from the floor's top: longer than any M3 Fernando has), no studs on the pods' columns (v14's side fins sat
   on pod_lean's spring column, which v15's pods no longer have).
 * the front fins get one floor screw (at the old long bolt's place, so the floor's hole is where it was).
"""
import math
import sys
from pathlib import Path

import numpy as np
import build123d as b
from shapely import affinity, union_all
from shapely.geometry import Point, Polygon, box as sbox

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))
import base as B                                                       # noqa: E402
import pod as P                                                        # noqa: E402
import wheel_motor as W                                                # noqa: E402
from dims import R_WHEEL, M3_PILOT, M3_CLR, TIE_SLOT_L, TIE_SLOT_W     # noqa: E402

U_ = lambda a: np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])   # noqa: E731
cyl, box = W.cyl, P.box

# ---- the deck's height (pod_mid.DECK_Z + R_WHEEL; repeated here so upper.py need not build the pod) ---------------------------------------
Z0, Z1 = 80.0, 100.0                       # the deck's underside and top (robot z)

# ---- lidar (RPLIDAR A2M8) and its pedestal ---------------------------------------------------------------------------------------------------
# Nov 30 (Fernando: "update cad/v16 with components/lidar/RPLIDAR A2.STEP, change mount too, the current mount doesn't fit the lidar"): the
# numbers below are read off that STEP (reference/parts/RPLIDAR A2.STEP; part frame Y up, base at Y -9.3, the front (+Z) robot +x):
# base Ø76 x 18.6, the turning head Ø72.5 over it, 41 tall in all; 4 x M3 threaded holes in the base's underside (Fernando; Ø2.5 in the
# STEP, the tap drill), 4 deep (0.75 countersunk), on a 41.72 mm square (r 29.5, at 45 deg); a Ø3 x 2 locating hole at the front on r 29.5
# (not used: no pins). Its lead leaves from one of the base's side edges (Fernando): no cut-outs for it. v15's pedestal had the holes on
# r 26 (a placeholder) and a Ø73 top.
LIDAR = dict(d=76.0, h=41.0, plane=163.0, plane_above_base=31.3)        # Nov 4: 31.3 from the vendor RPLIDAR model's Laser_link; VERIFY on the unit
LIDAR_BASE_Z = LIDAR['plane'] - LIDAR['plane_above_base']               # 131.7
LIDAR_X = 120.0                            # forward, where the scans matter
LIDAR_HOLE_XY = 20.86                      # the A2's M3 holes at (+-20.86, +-20.86) from its axis (r 29.5), 4 deep
LIDAR_HOLES_R = LIDAR_HOLE_XY * math.sqrt(2.0)
LIDAR_SCREW_L = 8.0                        # M3 x 8 pan heads up through the 5 mm top plate: 3 mm into the A2's 4 mm holes
# The pedestal (Nov 30): the lidar is screwed to it on the bench (a driver up through the open tube), then the pedestal goes on the deck
# with four M3 x 14 down through ears outside the lidar's footprint (a straight driver from above clears the lidar's base by 1.5 mm)
PED_TOP_R = LIDAR['d'] / 2                 # the top plate: flush with the A2's base
PED_TOP_T = 5.0
PED_TOP_IN = 24.0                          # the top plate is a ring (the screws' heads, Ø6.5, on r 26.25..32.75 under it)
PED_R = 34.0                               # the tube: the front wheels' rollers come up through their deck openings to r ~37.4 at
                                           # +-55..75 deg (at r 36.5 they came within 1.47 mm, at 34.5 2.93; the A2's own base keeps 5.9)
PED_BORE_R = 30.0                          # its bore, open below; plus a Ø7.2 lobe up the whole tube to each M3 head (Ø6.5) for the
PED_LOBE_R = 3.6                           # head and a driver from below, in a boss r 5.2 (1.6 wall) that stands out of the tube to r 34.7
PED_BOSS_R = 5.2                           # at +-45 / +-135 deg (the wall is 4.0 elsewhere)
PED_FLANGE_T = 4.0                         # the flange on the deck: the tube's outline plus an arm out to an ear round each deck screw
PED_EAR_R = 6.5
# Nov 30 (Fernando: the first floor - decks, suspensions, pods, fins - is printed; find a pedestal that works with the decks' existing holes, it
# may be asymmetric with its mounts spread): the four M3 x 14 go down into accessory pilots the printed decks already have (Ø2.8 through),
# outside the lidar's footprint for a straight driver from above, clear of the front wheels' openings (+-45..105 deg) and the fins
PED_EARS = ((157.5, 22.5), (165.0, -30.0), (82.5, 37.5), (85.0, -40.0))   # FL r 43.7 at 31 deg, FR r 54.1 at -34, FL r 53.0 at 135, FR r 53.2 at -131
# The printed decks were cut round v15's pedestal: four Ø2.8 pilots on r 25.5 at +-45 / +-135 deg (now unused, inside the A2 pedestal's bore)
# and nothing else within r 37 of the lidar's axis. The deck and the fins are still generated from those (deck_pedestal_pilots,
# DECK_PED_KEEP_R, v15_pedestal in the height map), so they come out as printed
DECK_PED_PILOTS_R, DECK_PED_KEEP_R = 25.5, 37.0

# ---- the second floor (upper.py) ------------------------------------------------------------------------------------------------------------
FLOOR2_UNDER = 176.5                       # second floor underside (layout F; v14's height, kept)
FLOOR2_TOP = FLOOR2_UNDER + 5.0            # its top (upper.Z_TOP)

# ---- fins ------------------------------------------------------------------------------------------------------------------------------------
SUPPORT_PLANE_BAND = (148.0, 170.0)        # only the web crosses this band (robot z); the scan plane is 163
FIN_WEB, FIN_FLANGE = 5.0, 16.0            # web in the scan band; top flange under the floor
FIN_LEG = dict(spine=(4.0, 7.0), side=(4.0, 4.5), front=(4.0, 4.5))   # the lower body's half width from z 120 up / at the deck (it flares)
SPINE = dict(bearing=180.0, top=(44.0, 336.0),   # Nov 15 evening: from u 44 (was 50; the lidar's body is at u 38), so its nose reaches the deck as a foot
 floor=(80.0, 182.0, 230.0, 275.0, 328.0), web_from=54.3)   # web_from: no web in the
                                           # band nearer the lidar than this (v14's nose cove: the spine's shadow 5.3 deg, not 5.7)
SIDE = dict(bearing=136.7, top=(78.0, 238.0), floor=(86.0, 119.0, 155.0, 205.0, 232.0))   # the nose (u 78) under the arm riser's rear corner
FRONT = dict(bearing=36.0, top=(84.0, 109.0), floor=(105.0,), web=6.0)   # floor screw at u 105: v14's long bolt's place
FINS = (('support_spine', 'spine', 1), ('support_side_L', 'side', 1), ('support_side_R', 'side', -1),
        ('support_front_L', 'front', 1), ('support_front_R', 'front', -1))
FIN_DIMS = dict(spine=SPINE, side=SIDE, front=FRONT)
TIE_FIN_U = dict(side=(150.0, 185.0, 215.0), spine=(110.0, 140.0, 200.0, 230.0, 260.0, 290.0), front=(97.0,))   # zip-tie slots (u)
TIE_FIN_ABOVE = 6.0                        # a tie slot this far over the fin's lower edge (the tie goes through it and round that edge)
TIE_SCREW_KEEP = 7.0                       # no tie slot within this (along the fin) of a foot's screw
# the generated lower edge
CLR_MOVING, CLR_STATIC = 3.0, 2.0          # to the pods' moving parts (every pose) / to what stands still; in plan and in z
R_EDGE = 3.0                               # the cut-out round the forbidden region is rounded this much (and adds this much clearance)
NOFOOT = 8.0                               # over open deck the edge stays this far over the deck plane
FOOT_MIN = 12.0                            # a contact run shorter than this is not a foot
ARCH = dict(foot=18.0, span_max=64.0, span_min=26.0, h=22.0)   # lightening arches in long feet: feet this long, arches this wide and high
FIN_SCREW_L, FIN_PILOT_DEPTH = 25.0, 10.0  # feet: M3 x 25 up through the 20 mm deck (head counterbored 2.9): 7.9 of thread, a short
                                           # regular thread for a Ø2.8 pilot (cad/solidworks.md 18); the pilot runs on 2 mm past the tip
FLOOR_PILOT_DEPTH = 7.0                    # the floor's M3 x 12 down into the flange
SCREW_PITCH = 34.0                         # feet longer than 2 x this get a screw near each end and more between
FOOT_TWO = 22.0                            # Nov 15 evening: feet at least this long get two screws (one near each end), shorter ones one


def fin_axis(kind, side=1):
    bearing = side * FIN_DIMS[kind]['bearing']
    return np.array([LIDAR_X, 0.0]), U_(bearing), bearing


def fin_xy(kind, u, side=1):
    lc, d, _ = fin_axis(kind, side)
    return lc + d * u


def floor_pts(kind, side=1):
    """the second floor's screws down into a fin's flange (plan)"""
    return [tuple(fin_xy(kind, u, side)) for u in FIN_DIMS[kind]['floor']]


def fin_cross_section(kind):
    """across the fin against z: the lower body flaring toward the deck, only the web through the scan band, the flange under the floor"""
    (w_up, w_deck), w, f, (b0, b1) = FIN_LEG[kind], FIN_WEB / 2, FIN_FLANGE / 2, SUPPORT_PLANE_BAND
    half = [(w_deck, Z1 - 2.0), (w_up, 120.0), (w_up, b0 - 8.0), (w, b0), (w, b1), (f, b1 + 2.5), (f, FLOOR2_UNDER + 1.0)]
    return Polygon([(x, z) for x, z in half] + [(-x, z) for x, z in reversed(half)])


def wedge(u_near, web, u_far):
    """the fin's plan in the scan band (fin frame: u from the lidar's axis, v across): the cone of its own lidar shadow (web wide at u_near,
    so no wider a shadow than the plain web's), capped at the flange's width"""
    t = web / 2 / u_near
    return Polygon([(0.0, 0.0), (u_far, -u_far * t), (u_far, u_far * t)]).intersection(sbox(0.0, -FIN_FLANGE / 2, u_far, FIN_FLANGE / 2))


def lidar_env():
    return cyl(LIDAR['d'] / 2, LIDAR['h'], (LIDAR_X, 0, LIDAR_BASE_Z + LIDAR['h'] / 2))


def pedestal_screws():
    """the pedestal's four M3 x 14 down into the deck's existing accessory pilots (plan)"""
    return [tuple(map(float, p)) for p in PED_EARS]


def deck_pedestal_pilots():
    """the printed decks' four pilots for v15's pedestal (plan; unused since Nov 30, kept so the deck comes out as printed)"""
    return [tuple(np.array([LIDAR_X, 0.0]) + U_(a) * DECK_PED_PILOTS_R) for a in (45, 135, 225, 315)]


def v15_pedestal():
    """v15's pedestal exactly as the printed fins were generated round it (the height map only; all of it inside the lidar's Ø76 envelope)"""
    z0, z1 = Z1, LIDAR_BASE_Z
    c = (LIDAR_X, 0.0)
    fr, r, wall, tr = 31.0, 20.0, 3.0, 36.5
    p = cyl(fr, 4.0, (*c, z0 + 2.0)) + cyl(r, z1 - z0, (*c, (z0 + z1) / 2)) + cyl(tr, 5.0, (*c, z1 - 2.5))
    h = tr - r
    p = p + b.Solid.make_cone(r, tr, h, b.Plane(origin=(*c, z1 - 5.0 - h), z_dir=(0, 0, 1)))
    p = p - cyl(r - wall, z1 - z0 - 5.0 + 0.1, (*c, (z0 + z1 - 5.0) / 2))
    for x, y in deck_pedestal_pilots():
        p = p - cyl(M3_CLR / 2, 4.2, (x, y, z0 + 2.0))
    for a in (45, 135, 225, 315):
        x, y = np.array(c) + U_(a) * 26.0
        p = p - cyl(1.35, 5.2, (x, y, z1 - 2.5))
    p = p - box(c[0] - tr - 1, c[0] - r + wall + 1, -6, 6, z1 - 30, z1 - 5)
    p = p - cyl(8.0, 5.2, (*c, z1 - 2.5))
    return p


def lidar_screws():
    """the A2's four M3 holes (plan, robot frame: the STEP's part X is robot y, its Z robot x; the square is symmetric either way)"""
    return [(LIDAR_X + sx * LIDAR_HOLE_XY, sy * LIDAR_HOLE_XY) for sx in (1, -1) for sy in (1, -1)]


def pedestal_plan():
    """the pedestal's footprint on the deck (the flange with its four arms and ears; the top plate is inside it), shapely"""
    c = Point(LIDAR_X, 0.0)
    ears = []
    for x, y in pedestal_screws():                                     # each ear joined to the tube by an arm (the hull with a circle inside it)
        u = (np.array([x, y]) - (LIDAR_X, 0.0)) / math.hypot(x - LIDAR_X, y)
        e = Point(x, y).buffer(PED_EAR_R, 64)
        i = Point(*(np.array([LIDAR_X, 0.0]) + u * (PED_R - 4.0))).buffer(4.0, 64)
        ears.append(union_all([e, i]).convex_hull)
    bosses = [Point(x, y).buffer(PED_BOSS_R, 64) for x, y in lidar_screws()]
    return union_all([c.buffer(PED_R, 128)] + ears + bosses).buffer(2.0, 64).buffer(-2.0, 64)   # rounded where the ears join


def build_pedestal():
    """Nov 30, for the RPLIDAR A2 (fit to its STEP): a flange with four arms out to ears on the deck (4 x M3 x 14 down from above into
    accessory pilots the printed decks already have, PED_EARS: outside the lidar's footprint, clear of the front wheels and the fins), a tube (r 34, bore r 30 with a Ø7.2
    lobe up to each M3 head, in a boss), a ring top plate flush with the A2's Ø76 base (4 x Ø3.4 for the M3 x 8 that come up into the A2; a
    45 deg cone carries the ring over the bore, a 45 deg chamfer out to the plate's rim). No cut-outs for the lead: it leaves the A2 from a
    side edge of its base (Fernando). Prints on its flange, no supports"""
    z0, z1 = Z1, LIDAR_BASE_Z
    c = (LIDAR_X, 0.0)
    zt = z1 - PED_TOP_T                                                # the top plate's underside
    p = B.prism(pedestal_plan(), z0, z0 + PED_FLANGE_T)
    p = p + cyl(PED_R, zt - z0, (*c, (z0 + zt) / 2)) + cyl(PED_TOP_R, PED_TOP_T, (*c, z1 - PED_TOP_T / 2))
    for x, y in lidar_screws():                                        # the bosses round the head lobes
        p = p + cyl(PED_BOSS_R, zt - z0, (x, y, (z0 + zt) / 2))
    h = PED_TOP_R - PED_R                                              # the plate's 4 mm overhang outside the tube: a 45 deg chamfer
    p = p + b.Solid.make_cone(PED_R, PED_TOP_R, h, b.Plane(origin=(*c, zt - h), z_dir=(0, 0, 1)))
    hc = PED_BORE_R - PED_TOP_IN                                       # the ring over the bore: a 45 deg cone under it (Nov 14 audit rule)
    p = p - cyl(PED_BORE_R, zt - hc - z0 + 0.2, (*c, (z0 + zt - hc) / 2))   # the bore (open below)
    p = p - b.Solid.make_cone(PED_BORE_R, PED_TOP_IN, hc, b.Plane(origin=(*c, zt - hc), z_dir=(0, 0, 1)))
    p = p - cyl(PED_TOP_IN, PED_TOP_T + 0.2, (*c, z1 - PED_TOP_T / 2))  # the ring's middle
    for x, y in pedestal_screws():
        p = p - cyl(M3_CLR / 2, PED_FLANGE_T + 0.2, (x, y, z0 + PED_FLANGE_T / 2))
    for x, y in lidar_screws():                                        # M3 clearance + the head's lobe, open below
        p = p - cyl(M3_CLR / 2, PED_TOP_T + 0.2, (x, y, z1 - PED_TOP_T / 2)) - cyl(PED_LOBE_R, zt - z0 + 0.2, (x, y, (z0 + zt) / 2))
    return p


def lidar_screw_solids():
    """{name: solid}: the M3 x 8 pan heads up through the top plate into the A2's threaded holes"""
    import hardware as H
    return {f'bolt_lidar_{k}': H.solid(H.pan((x, y, LIDAR_BASE_Z - PED_TOP_T), (0, 0, 1), LIDAR_SCREW_L, f'bolt_lidar_{k}'))
            for k, (x, y) in enumerate(lidar_screws())}


# ---- height map: the top of everything that stands on the deck, on a 1 mm grid ------------------------------------------------------------
class HeightMap:
    """two layers (moving, static) of the highest z per 1 mm plan cell over the robot; cells at or under the deck's top are empty"""
    ORG, N = -245.0, 490

    def __init__(self):
        self.h = dict(moving=np.full((self.N, self.N), -np.inf), static=np.full((self.N, self.N), -np.inf))

    def cells(self, xy):
        ij = np.floor((np.asarray(xy, float) - self.ORG)).astype(int)
        ok = np.all((ij >= 0) & (ij < self.N), axis=1)
        return ij[ok], ok

    def add_points(self, pts, layer):
        pts = np.asarray(pts, float)
        ij, ok = self.cells(pts[:, :2])
        np.maximum.at(self.h[layer], (ij[:, 0], ij[:, 1]), pts[ok, 2])

    def add_shape(self, s, layer, density=2.0, rng=np.random.default_rng(1)):
        vs, ts = s.tessellate(0.3, 0.3)
        if not ts:
            return
        V = np.array([[q.X, q.Y, q.Z] for q in vs])
        T = np.array(ts, dtype=int).reshape(-1, 3)
        A, Bv, Cv = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
        area = 0.5 * np.linalg.norm(np.cross(Bv - A, Cv - A), axis=1)
        idx = np.repeat(np.arange(len(T)), np.maximum(1, np.ceil(area * density)).astype(int))
        r1, r2 = rng.random(len(idx)), rng.random(len(idx))
        sq = np.sqrt(r1)
        pts = (1 - sq)[:, None] * A[idx] + (sq * (1 - r2))[:, None] * Bv[idx] + (sq * r2)[:, None] * Cv[idx]
        self.add_points(np.vstack([V, pts]), layer)

    def add_box(self, x0, x1, y0, y1, z, layer):
        xs, ys = np.arange(x0, x1 + 0.5, 0.5), np.arange(y0, y1 + 0.5, 0.5)
        X, Y = np.meshgrid(xs, ys)
        self.add_points(np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], 1), layer)

    def add_wheel(self, i, a, env):
        """the wheel's revolved envelope (pod_rx.wheel_envelope: (x, r) about the axle) of pod i at fork angle a: its top over every cell"""
        from shapely.geometry import LineString
        x0, _, x1, _ = env.bounds
        xg = np.arange(x0, x1 + 0.25, 0.25)
        rg = np.array([(lambda c: c.bounds[3] if not c.is_empty else -1.0)(env.intersection(LineString([(x, -1.0), (x, 500.0)]))) for x in xg])
        ya, za = (float(v) for v in P.rot_pt((0.0, 0.0), a))
        A, xh, yh, m = B.frame(i)
        s = -1.0 if m else 1.0
        g = self.ORG + 0.5 + np.arange(self.N)
        X, Y = np.meshgrid(g, g, indexing='ij')
        dX, dY = X - A[0], Y - A[1]
        xp, yp = dX * xh[0] + dY * xh[1], s * (dX * yh[0] + dY * yh[1])
        r = np.interp(xp, xg, rg, left=-1.0, right=-1.0)
        dy = yp - ya
        inside = (r > 0) & (np.abs(dy) < r)
        z = np.where(inside, za + np.sqrt(np.maximum(r * r - dy * dy, 0.0)) + R_WHEEL, -np.inf)
        self.h['moving'] = np.maximum(self.h['moving'], z)

    def finish(self):
        """empty the cells at or under the deck's top; dilate each layer by its clearance in plan; one 'required lower edge' map"""
        from scipy.ndimage import maximum_filter
        out = np.full((self.N, self.N), -np.inf)
        for layer, c in (('moving', CLR_MOVING), ('static', CLR_STATIC)):
            h = np.where(self.h[layer] > Z1 + 0.01, self.h[layer], -np.inf)
            r = int(math.ceil(c))
            yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
            h = maximum_filter(h, footprint=(xx * xx + yy * yy) <= c * c + 0.25, mode='constant', cval=-np.inf)
            out = np.maximum(out, h + c)
        self.req = out
        return self

    def required(self, pts):
        """the lowest z a fin's edge may take over these plan points"""
        ij, ok = self.cells(pts)
        return float(self.req[ij[:, 0], ij[:, 1]].max()) if len(ij) else -np.inf


# ---- the fins --------------------------------------------------------------------------------------------------------------------------------
def lower_edge(kind, side, hmap, deck_free):
    """per u (1 mm steps over the fin's length): the z its lower edge may come down to, and whether the deck can carry a foot there"""
    u0, u1 = FIN_DIMS[kind]['top']
    w_up, w_deck = FIN_LEG[kind]
    hw = max(w_up, w_deck)
    lc, d, _ = fin_axis(kind, side)
    nv = np.array([-d[1], d[0]])
    us = np.arange(u0, u1 + 1e-6, 1.0)
    vs = np.arange(-hw, hw + 1e-6, 0.5)
    req, ok = [], []
    free = deck_free.buffer(-0.5)
    for u in us:
        pts = [lc + d * (u + du) + nv * v for du in (-0.5, 0.0, 0.5) for v in vs]
        req.append(hmap.required(pts))
        strip = Polygon([tuple(lc + d * uu + nv * vv) for uu, vv in ((u - 0.5, -w_deck - 1), (u + 0.5, -w_deck - 1), (u + 0.5, w_deck + 1), (u - 0.5, w_deck + 1))])
        ok.append(free.contains(strip))
    req = np.array(req)
    zl = np.where(req > Z1, req, np.where(ok, Z1, Z1 + NOFOOT))
    return us, zl, np.array(ok)


def fin_profile(kind, side, hmap, deck_free):
    """the fin's outline in its plane (u, z): flange to deck, less the forbidden region under the generated lower edge (rounded R_EDGE), less
    the lightening arches in long feet. Returns (profile, report)"""
    u0, u1 = FIN_DIMS[kind]['top']
    us, zl, ok = lower_edge(kind, side, hmap, deck_free)
    outline = sbox(u0, Z1, u1, FLOOR2_UNDER)
    forbid = union_all([sbox(u - 0.5, Z1 - 5.0, u + 0.5, z) for u, z in zip(us, zl) if z > Z1 + 1e-6] or [Polygon()])
    prof = outline.difference(forbid.buffer(R_EDGE, 16)) if not forbid.is_empty else outline
    feet = contact_runs(prof)
    arches = []
    for a, c in feet:                                  # lightening arches in the long feet
        L_ = c - a
        if L_ < 2 * ARCH['foot'] + ARCH['span_min']:
            continue
        n = max(1, int(round((L_ - ARCH['foot']) / (ARCH['span_max'] + ARCH['foot']))))
        span = (L_ - (n + 1) * ARCH['foot']) / n
        while span > ARCH['span_max'] and n < 20:
            n += 1
            span = (L_ - (n + 1) * ARCH['foot']) / n
        if span < ARCH['span_min']:
            continue
        for k in range(n):
            s0 = a + ARCH['foot'] + k * (span + ARCH['foot'])
            h = min(ARCH['h'], 0.6 * span)
            pts = [(s0 + span / 2 + span / 2 * math.cos(t), Z1 + h * math.sin(t)) for t in np.linspace(0, math.pi, 25)]
            arches.append(Polygon(pts + [(s0, Z1 - 1.0), (s0 + span, Z1 - 1.0)]).buffer(0))
    if arches:
        prof = prof.difference(union_all(arches))
    if 'web_from' in FIN_DIMS[kind]:                  # no web in the scan band nearer the lidar than web_from (the flange stays)
        prof = prof.difference(sbox(u0 - 1.0, SUPPORT_PLANE_BAND[0] - 8.0, FIN_DIMS[kind]['web_from'], SUPPORT_PLANE_BAND[1] + 2.5))
    prof = prof.buffer(-1.5, 16).buffer(1.5, 16)       # nothing thinner than 3 mm in the plane, outside corners R1.5
    if prof.geom_type == 'MultiPolygon':
        prof = max(prof.geoms, key=lambda q: q.area)
    rep = dict(edge_min_z=round(float(zl.min()), 1), edge_max_z=round(float(zl.max()), 1), deck_ok_mm=int(ok.sum()), length_mm=int(len(us)),
               feet=[[round(a, 1), round(c, 1)] for a, c in contact_runs(prof)], arches=len(arches))
    return prof, rep


def contact_runs(prof):
    """the u intervals where the profile stands on the deck (z Z1)"""
    band = prof.intersection(sbox(-1e3, Z1 - 0.1, 1e3, Z1 + 0.3))
    runs = sorted((g.bounds[0], g.bounds[2]) for g in getattr(band, 'geoms', [band]) if not g.is_empty and g.area > 0.01)
    return [(a, c) for a, c in runs if c - a >= FOOT_MIN]


def foot_screws(kind, side, prof, screw_ok):
    """screw stations along the feet: one in a short foot, one near each end of a longer one and every SCREW_PITCH between; each moved along
    the foot (up to +-6) to the nearest place screw_ok allows; plan (x, y) and u"""
    out = []
    for a, c in contact_runs(prof):
        L_ = c - a
        if L_ < FOOT_TWO:
            want = [(a + c) / 2]
        elif L_ < 2 * SCREW_PITCH:                     # Nov 15 evening (Fernando: two per front fin, for its alignment with the lidar): a
            want = [a + 6.0, c - 6.0]                  # foot this long gets a screw near each end
        else:
            n = int(L_ // SCREW_PITCH)
            want = list(np.linspace(a + 9.0, c - 9.0, n))
        for u in want:
            for du in (0, 1.5, -1.5, 3, -3, 4.5, -4.5, 6, -6):
                uu = u + du
                if uu < a + 5.0 or uu > c - 5.0:
                    continue
                xy = fin_xy(kind, uu, side)
                if screw_ok(float(xy[0]), float(xy[1])):
                    out.append((float(uu), (float(xy[0]), float(xy[1]))))
                    break
    return out


def build_fin(kind, side, hmap, deck_free, screw_ok):
    """the fin solid (robot frame), its foot screws' plan points, its section at the scan plane (the lidar's shadow) and a report"""
    prof, rep = fin_profile(kind, side, hmap, deck_free)
    S = FIN_DIMS[kind]
    w = FIN_FLANGE / 2 + 1.0
    s = B.solid_of(prof, -w, w).rotate(b.Axis.X, 90)                                   # (u, z, across) -> (u, -across, z)
    u0, u1 = S['top']
    zp, (b0, b1) = LIDAR['plane'], SUPPORT_PLANE_BAND
    band = prof.intersection(sbox(-1e3, zp - 0.5, 1e3, zp + 0.5)).bounds
    cone = wedge(band[0], S.get('web', FIN_WEB), u1 + 2.0)
    s = s & (B.solid_of(fin_cross_section(kind), u0 - 2.0, u1 + 2.0).rotate(b.Axis.X, 90).rotate(b.Axis.Z, 90) + B.solid_of(cone, b0 - 8.0, b1 + 2.5))
    lc, d, bearing = fin_axis(kind, side)
    s = s.rotate(b.Axis.Z, bearing).moved(b.Location((*lc, 0)))
    screws = foot_screws(kind, side, prof, screw_ok)
    for _, (x, y) in screws:                                                           # the feet: M3 up through the deck into Ø2.8 pilots
        s = s - cyl(M3_PILOT / 2, FIN_PILOT_DEPTH, (x, y, Z1 + FIN_PILOT_DEPTH / 2 - 0.05))
    for x, y in floor_pts(kind, side):                                                 # the floor: M3 x 12 down into the flange
        s = s - cyl(M3_PILOT / 2, FLOOR_PILOT_DEPTH, (x, y, FLOOR2_UNDER - FLOOR_PILOT_DEPTH / 2 + 0.05))
    ties = 0
    for u in TIE_FIN_U.get(kind, ()):                                                  # zip-tie slots through the plate over its edge
        if any(abs(u - us) < TIE_SCREW_KEEP for us, _ in screws):                     # Nov 14 audit: a slot across a foot's pilot halved it
            continue
        col = prof.intersection(sbox(u - 0.01, -1e3, u + 0.01, 1e3))
        if col.is_empty:
            continue
        zc = col.bounds[1] + TIE_FIN_ABOVE
        if zc + TIE_SLOT_W / 2 > b0 - 8.0 or col.bounds[1] > Z1 + 0.5 and zc - TIE_SLOT_W / 2 < col.bounds[1] + 2.0:
            continue
        cx, cy = fin_xy(kind, u, side)
        cut = box(-TIE_SLOT_L / 2, TIE_SLOT_L / 2, -FIN_FLANGE, FIN_FLANGE, -TIE_SLOT_W / 2, TIE_SLOT_W / 2)
        s = s - cut.rotate(b.Axis.Z, bearing).moved(b.Location((cx, cy, zc)))
        ties += 1
    sec = cone.intersection(sbox(band[0], -FIN_FLANGE, band[2], FIN_FLANGE))           # the wedge at the scan plane
    sec = affinity.translate(affinity.rotate(sec, bearing, origin=(0, 0)), *lc)
    rep.update(screws=len(screws), screw_u=[round(u, 1) for u, _ in screws], tie_slots=ties)
    return s, [xy for _, xy in screws], sec, rep


def build_fins(hmap, deck_free, screw_ok):
    """{name: solid}, the feet's screw points, the scan-plane sections, the report"""
    parts, feet, sections, rep = {}, [], [], {}
    for name, kind, side in FINS:
        s, pts, sec, r = build_fin(kind, side, hmap, deck_free, screw_ok)
        parts[name] = s
        feet += pts
        sections.append((name, sec))
        rep[name] = r
    return parts, feet, sections, rep


def flange_plans():
    """plan polygons of the fins' flanges under the floor (upper.py)"""
    out = []
    for _, kind, side in FINS:
        u0, u1 = FIN_DIMS[kind]['top']
        a, d = fin_xy(kind, u0, side), fin_xy(kind, u1, side)
        n = np.array([-(d - a)[1], (d - a)[0]]) / np.linalg.norm(d - a) * FIN_FLANGE / 2
        out.append(Polygon([a + n, d + n, d - n, a - n]))
    return union_all(out)
