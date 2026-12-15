"""Which grasp, not just where (design.md 11; Dec 9): a grasp planner for the pick. No ROS.

The tidy's first grasp (pick.TidyTask._grasp_for, "the box grasp") sees a thing as its footprint's oriented box and its
top: fingers straight down, closing across the short side, the wrist turned least. This planner works from the thing's
own points in the close look's depth and scores the grasps the arm can make on it:

  1  the scene (scene_from_points): the close look's points round the thing (base_link x, y; z = height over the floor
     it stands on, floor_vision's) on a 2.5 mm top-down grid: the thing's cells (the raised cells connected to its
     middle), everything else raised (neighbours, a wall's foot), the cells the camera saw. The thing's far side is
     hidden from the camera: what is seen is turned half round its middle (floor_vision._along_top's, the top's) into
     the cells the camera didn't see, never over seen floor (a box, a bar, a ball, a lying can at any heading map onto
     themselves; a mirror across the view crossed a slanted bar into an X)
  2  planar grasps, every one, cheap: a closing line (12 directions, and the one level across the arm's plane) through a
     strip across the thing as wide as the pads (15 mm), every 5 mm; the fingers close on what the strip holds:
       antipodal  the outline's normal at each contact against the closing line (closed square on a box 1, on its
                  corner ~0.7): both contacts within the friction cone hold without twisting
       face       how much of the pad's width touches (a flat side 1; a corner, a point: small)
       balance    the thing's centre of mass (its height map's) off the strip: the way a held thing swings
       width      room in the jaw (max_width)
       room       the fingers' clearance from the neighbours; the fixed finger nearer than min_room is not tried, and
                  the jaw opens all the way (open_full) only when the neighbours leave room, else to what they allow
  3  arm grasps, the best planar ones first until no better can come (each bound by its planar score plus the most the
     arm terms add): fingers straight down at the closing line, or tilted 75 / 60 / 45 deg from level toward the
     thing, closing level across the arm's plane (a five-joint arm's fingers lie in its plane: a tilted grasp can only
     close across it). Checked: the IK (and its roll: the fixed finger on the side scored), the robot's keep-outs and
     the floor (kinematics.clear, the jaw opened), the wrist's, gripper's and jaw's capsules against the neighbours'
     heights at the grasp and back along the whole approach, the fingertips and the jaw beside the thing, not on it;
     a thing taller than palm_clear over the fingertips is held higher up (the palm). Scored on top: the tilt
     (straight down preferred: the tested way), the joints' margins, the wrist roll's travel. A tilted grasp reaches
     farther: the pen's arm 0.45 -> 0.52 m ahead, the robot's 0.38 -> 0.43
  4  plan() returns the grasps that pass, best first; the first has its hover (back along the fingers) and its straight
     line in (motion.line) checked, as many after it as it took to find one whose are

tried: grasps that missed (base_link: the contact's middle, the closing line's heading, the tilt); a grasp within
tried_r and tried_ang of one (any tilt) keeps 1 - tried_cost of its planar score, so the next try is a different
grasp.

The gripper (config pads, the SO-101's): the tool point is the fixed finger's inner face 6 mm above its lowest point;
the pads run 32 mm up the fingers from the tip, 15 mm wide; the moving jaw closes toward the fixed finger. Frames:
base_link (x forward, z up); a = the fingers' direction (tool x), o = the opening (tool z: fixed finger -> moving one).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from omni_arm import motion as mo
from omni_arm.kinematics import DOWN, ArmKinematics, gap_at, q_for_gap

H_MIN = 0.006                     # m: raised over the floor (floor_vision.H_MIN): a thing's or a neighbour's
TIP_R = 0.004                     # m: the fingertip capsules' radius (the config's arm_tip0 / arm_tip1)


@dataclass
class GraspParams:
    cell: float = 0.0025          # m: the height map's cell
    radius: float = 0.15          # m round the thing's middle: the scene
    pad_w: float = 0.015          # m: the pads' width (across the closing line)
    pad_len: float = 0.032        # m: the pads' length up the fingers from the tip
    pad_mid: float = 0.010        # m: the pads' middle this far back up the fingers from the tool point
    finger_t: float = 0.011       # m: the fixed finger behind its face (the pad's thickness)
    side_clear: float = 0.008     # m: the fixed finger's face this far from the thing's side as it comes in
    reach_in: float = 0.004       # m: the moving jaw opened at least this far past the thing's far side
    open_full: bool = True        # the jaw all the way open (pick.PickParams.open_full), when the neighbours allow
    open_margin: float = 0.03     # m: else the width + this (or what the neighbours allow, if less)
    max_width: float = 0.065      # m: wider than this isn't tried (pick.PickParams.max_width)
    min_width: float = 0.006      # m: narrower: nothing to close on
    min_room: float = 0.002       # m: the fixed finger at least this far from a neighbour
    min_anti: float = 0.8         # both contacts' normals within ~37 deg of the closing line (est: the pads' friction;
                                  #   a box's corner pinched across, 45 deg, slips out)
    band: float = 0.004           # m beside the strip the fingers sweep too: the thing's own other parts there (an L's
                                  #   other bar) must leave the fingers room (the sim, Dec 9: the jaw caught it, 34 mm
                                  #   on a 20 mm bar, and it slipped out on the way up)
    tip_z: float = 0.005          # m: the fingertips over the floor (pick.PickParams.tip_z)
    palm_clear: float = 0.045     # m: a thing's top at most this over the fingertips, or they hold it higher up (the
                                  #   palm over the pads; est: a 40 mm cube held 5 mm up goes, VERIFY on the arm)
    tip_z_low: float = 0.002      # m: ... under low_top
    low_top: float = 0.02
    grip_mid: float = 0.0         # the tool point (6 mm over the fingertips) at least this fraction of the thing's top
                                  #   up: 0 the fingertips at tip_z (the sim's tested grasp); the robot 0.5 (pick's)
    dirs: int = 12                # closing lines, 15 deg apart
    close_psi: float | None = None  # rad, base_link: the only closing line (mod pi), fingers straight down only; None:
                                  #   any (pick.PickParams.close_across: pi / 2, the robot's left-right)
    strip_step: float = 0.005     # m between strips across the thing
    pitches: tuple = (90.0, 75.0, 60.0, 45.0)   # deg from level: straight down, then tilted
    tilt_ok: bool = True          # tilted grasps tried at all
    hover_dz: float = 0.08        # m: straight down, the hover this far over the thing's top (the wrist camera's look)
    tilt_clear: float = 0.04      # m: tilted, the hover back along the fingers until the tips are this far over its top
    sweep: float = 0.01           # m: the approach's collision samples
    keep: int = 40                # planar grasps carried to the arm stage, at most
    max_ik: int = 20              # arm grasps tried (each an IK), at most
    enough: int = 4               # this many that pass: the search stops
    lines: int = 4                # grasps whose hover and line are tried, at most
    # scores (planar, then arm): the arm terms' sum bounds what a planar grasp can still gain
    w_anti: float = 0.30
    w_face: float = 0.10
    w_bal: float = 0.20
    w_width: float = 0.10
    w_room: float = 0.15
    w_tilt: float = 0.10
    w_joint: float = 0.05
    w_roll: float = 0.03
    bal_scale: float = 0.03       # m: the centre of mass this far off the strip scores 0
    room_scale: float = 0.015     # m: this much clearance scores 1
    tilt_score: dict = field(default_factory=lambda: {90.0: 1.0, 75.0: 0.8, 60.0: 0.6, 45.0: 0.45})
    tried_r: float = 0.012
    tried_ang: float = math.radians(25)
    tried_cost: float = 0.7


@dataclass
class Scene:
    """The close look round one thing on a top-down grid (cells i along x, j along y from x0, y0)."""
    x0: float
    y0: float
    cell: float
    obj: np.ndarray               # bool: the thing's cells (its hidden side mirrored in)
    h_obj: np.ndarray             # m: the thing's height per cell (0 off it)
    h_env: np.ndarray             # m: everything else raised (neighbours, walls; 0 where floor or unseen)
    seen: np.ndarray              # bool: the camera saw this cell (a point in it)
    centre: np.ndarray            # (2,) the thing's middle (the detection's)
    com: np.ndarray               # (2,) its centre of mass (the height map's)
    top: float                    # m: its top (98th percentile of its cells' heights)
    mirrored: int = 0             # cells filled in by the mirror
    _normals: np.ndarray | None = None
    _dil: dict = field(default_factory=dict)

    def xy(self, ij) -> np.ndarray:
        ij = np.asarray(ij, float)
        return np.stack([self.x0 + (ij[..., 0] + 0.5) * self.cell, self.y0 + (ij[..., 1] + 0.5) * self.cell], axis=-1)

    def obj_cells(self):
        """(xy (k, 2), heights (k,), outward normals (k, 2)) of the thing's cells."""
        ii, jj = np.nonzero(self.obj)
        return self.xy(np.stack([ii, jj], axis=1)), self.h_obj[ii, jj], self.normals()[ii, jj]

    def env_cells(self, above: float = H_MIN):
        ii, jj = np.nonzero(self.h_env > above)
        return self.xy(np.stack([ii, jj], axis=1)), self.h_env[ii, jj]

    def normals(self) -> np.ndarray:
        """Outward normals of the thing's outline per cell (the blurred mask's falling gradient), (H, W, 2)."""
        if self._normals is None:
            from scipy.ndimage import gaussian_filter
            m = gaussian_filter(self.obj.astype(float), 1.2)
            gi, gj = np.gradient(m)
            n = -np.stack([gi, gj], axis=-1)
            self._normals = n / np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9)
        return self._normals

    def height_within(self, which: str, r: float) -> np.ndarray:
        """Each cell's highest neighbour ("obj" or "env") within r (a square of cells: a little conservative)."""
        k = max(0, int(math.ceil(r / self.cell - 0.5)))
        key = (which, k)
        if key not in self._dil:
            from scipy.ndimage import maximum_filter
            src = self.h_obj if which == "obj" else self.h_env
            self._dil[key] = maximum_filter(src, size=2 * k + 1, mode="constant", cval=0.0) if k else src
        return self._dil[key]

    def hits(self, which: str, P: np.ndarray, r: np.ndarray, slack: float = 0.001) -> bool:
        """Any of the spheres (centres P (n, 3), radii r) inside the heights ("obj" | "env")?"""
        P = np.asarray(P, float).reshape(-1, 3)
        r = np.broadcast_to(np.asarray(r, float), (len(P),))
        H, W = self.obj.shape
        for rr in np.unique(np.round(r, 4)):
            sel = np.isclose(r, rr, atol=5e-5)
            Q = P[sel]
            i = np.floor((Q[:, 0] - self.x0) / self.cell).astype(int)
            j = np.floor((Q[:, 1] - self.y0) / self.cell).astype(int)
            inside = (i >= 0) & (i < H) & (j >= 0) & (j < W)
            if not inside.any():
                continue
            h = self.height_within(which, float(rr))[i[inside], j[inside]]
            if np.any((h > H_MIN) & (h > Q[inside, 2] - rr + slack)):
                return True
        return False


def scene_from_points(P: np.ndarray, centre, cam_xy, p: GraspParams | None = None) -> Scene | None:
    """The scene round the thing whose middle is centre (base_link x, y) from the close look's points P (n, 3: x, y,
    height over the floor; floor_vision.detect_points' heights), the camera at cam_xy (for the mirror). None: no raised
    cells at its middle."""
    from scipy.ndimage import binary_closing, label
    p = p or GraspParams()
    P = np.asarray(P, float).reshape(-1, 3)
    c = np.asarray(centre, float)[:2]
    near = np.max(np.abs(P[:, :2] - c), axis=1) < p.radius
    P = P[near & np.isfinite(P).all(axis=1)]
    n = int(math.ceil(2 * p.radius / p.cell))
    x0, y0 = c[0] - p.radius, c[1] - p.radius
    i = np.clip(((P[:, 0] - x0) / p.cell).astype(int), 0, n - 1)
    j = np.clip(((P[:, 1] - y0) / p.cell).astype(int), 0, n - 1)
    seen = np.zeros((n, n), bool)
    seen[i, j] = True
    hmax = np.zeros((n, n))
    np.maximum.at(hmax, (i, j), np.maximum(P[:, 2], 0.0))
    raised = hmax > H_MIN
    # seen floor, a cell grown: the depth's pixels spread out at a grazing angle (the D435 at 0.4 m, 35 deg down:
    # ~2.7 mm apart along the view) and leave empty cells in floor that was seen
    from scipy.ndimage import binary_dilation
    floor_seen = binary_dilation(seen & ~raised, np.ones((3, 3), bool))
    if not raised.any():
        return None
    # the dropout's holes in a thing: closed (a raised cell's empty neighbours between raised cells)
    closed = binary_closing(raised, np.ones((3, 3), bool)) & ~(seen & ~raised)
    lab, _ = label(closed | raised, np.ones((3, 3), int))
    ci, cj = int((c[0] - x0) / p.cell), int((c[1] - y0) / p.cell)
    ri, rj = np.nonzero(raised)
    d = np.hypot(ri - ci, rj - cj)
    if d.min() * p.cell > 0.02:                          # nothing raised within 2 cm of its middle
        return None
    k = lab[ri[np.argmin(d)], rj[np.argmin(d)]]
    obj = lab == k
    h_obj = np.where(obj, hmax, 0.0)
    if (obj & ~raised).any():                            # a closed hole: its neighbours' height
        from scipy.ndimage import maximum_filter
        fill = maximum_filter(h_obj, size=3)
        h_obj = np.where(obj & ~raised, fill, h_obj)
    h_env = np.where(raised & ~obj, hmax, 0.0)
    # the hidden side: what is seen turned half round the middle, into cells the camera didn't see (cam_xy: kept for
    # a view-aware completion; the half turn needs none)
    oi, oj = np.nonzero(obj)
    X = np.stack([x0 + (oi + 0.5) * p.cell, y0 + (oj + 0.5) * p.cell], axis=1)
    M = 2 * c - X
    mi, mj = ((M[:, 0] - x0) / p.cell).astype(int), ((M[:, 1] - y0) / p.cell).astype(int)
    ok = (mi >= 0) & (mi < n) & (mj >= 0) & (mj < n)
    mi, mj, mh = mi[ok], mj[ok], h_obj[oi[ok], oj[ok]]
    new = ~floor_seen[mi, mj] & ~seen[mi, mj] & ~obj[mi, mj]
    mirrored = 0
    if new.any():
        add = np.zeros((n, n), bool)
        add[mi[new], mj[new]] = True
        hadd = np.zeros((n, n))
        np.maximum.at(hadd, (mi[new], mj[new]), mh[new])
        add = binary_closing(add | obj, np.ones((3, 3), bool)) & ~obj & ~seen & ~floor_seen    # its own gaps
        from scipy.ndimage import maximum_filter
        hadd = np.where(add, np.maximum(hadd, maximum_filter(hadd, size=3)), 0.0)
        obj = obj | add
        h_obj = np.where(add, hadd, h_obj)
        mirrored = int(add.sum())
    hh = h_obj[obj]
    w = np.maximum(hh, 1e-4)
    oi, oj = np.nonzero(obj)
    X = np.stack([x0 + (oi + 0.5) * p.cell, y0 + (oj + 0.5) * p.cell], axis=1)
    com = (X * w[:, None]).sum(axis=0) / w.sum()
    return Scene(x0, y0, p.cell, obj, h_obj, h_env, seen, c.copy(), com, float(np.percentile(hh, 98)), mirrored)


def box_points(x: float, y: float, top: float, length: float, width: float, yaw: float, cell: float = 0.0025):
    """Points of a box's top face (base_link; z its top): a detection seen as its box, for plan() without a close
    look (the fixed base's reach check)."""
    a = np.arange(-length / 2 + cell / 2, length / 2, cell)
    b = np.arange(-width / 2 + cell / 2, width / 2, cell)
    A, B = np.meshgrid(a, b, indexing="ij")
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * A.ravel() - s * B.ravel(), y + s * A.ravel() + c * B.ravel(),
                     np.full(A.size, float(top))], axis=1)


@dataclass
class Planar:
    """A closing line through a strip of the thing (base_link, level)."""
    psi: float                    # the closing line's heading (0..pi: either way along it)
    off: float                    # m: the strip's offset from the centre of mass, across the line
    half_w: float                 # m: the strip's half width
    s_min: float                  # m: the thing's near and far ends along the line, from the centre of mass
    s_max: float
    top: float                    # m: the strip's top
    edge_top: float               # m: the contacts' tops
    anti: float
    face: float
    bal: float
    score: float = 0.0            # without room (that depends on which side the fixed finger goes)
    below: float = math.inf       # m: the thing's own nearest part beside the strip short of s_min, past s_max (band)
    above: float = math.inf

    @property
    def width(self) -> float:
        return self.s_max - self.s_min


@dataclass(eq=False)
class Grasp:
    tool: np.ndarray              # the tool point at the grasp (base_link)
    a: np.ndarray                 # the fingers' direction
    o: np.ndarray                 # the opening (fixed finger -> moving one), level
    pitch: float                  # deg from level (90: straight down)
    yaw: float                    # the opening's heading (rad, base_link)
    centre: np.ndarray            # the grasp's middle: the strip's middle at the pads' middle height
    q: np.ndarray                 # joints at the grasp, the jaw open
    opening: float                # rad: the jaw's angle going in
    gap: float                    # m: the jaw's gap going in
    width: float                  # m: what the fingers close on
    tip: float                    # m: the fingertips' lowest point over the floor
    score: float
    terms: dict
    hover: np.ndarray | None = None
    q_hover: np.ndarray | None = None
    line: list | None = None      # motion.line's waypoints hover -> grasp (the jaw at opening)
    why: str = ""

    @property
    def top_down(self) -> bool:
        return self.pitch > 89.0

    def fingers(self):
        """(approach, yaw) for motion.line / ArmKinematics.ik: straight down the yaw turns the roll; tilted the roll is
        kept (None)."""
        return (DOWN, self.yaw) if self.top_down else (self.a, None)


def _planar(scene: Scene, X, Hc, N, psi: float, off: float, half_w: float, p: GraspParams) -> Planar | None:
    o = np.array([math.cos(psi), math.sin(psi)])
    b = np.array([-o[1], o[0]])
    so, sb = (X - scene.com) @ o, (X - scene.com) @ b
    sel = np.abs(sb - off) < half_w
    if sel.sum() < 3:
        return None
    s, cs = so[sel], p.cell / 2
    s_min, s_max = float(s.min()) - cs, float(s.max()) + cs
    width = s_max - s_min
    if width < p.min_width or width > p.max_width:
        return None
    # the thing's own other parts beside the strip, where the fingers sweep: room for the finger on each side
    side = (np.abs(sb - off) >= half_w) & (np.abs(sb - off) < half_w + p.band)
    lo_ = so[side & (so < s_min - cs)]
    hi_ = so[side & (so > s_max + cs)]
    below = float(s_min - lo_.max()) if len(lo_) else math.inf
    above = float(hi_.min() - s_max) if len(hi_) else math.inf
    fixed_room = p.side_clear + p.finger_t
    moving_room = p.reach_in + p.finger_t
    if min(below, above) < min(fixed_room, moving_room):  # no side has room for either finger
        return None
    e1 = sel & (so < s_min + 1.5 * p.cell)
    e2 = sel & (so > s_max - 1.5 * p.cell)
    n1, n2 = N[e1].sum(axis=0), N[e2].sum(axis=0)
    n1 /= max(float(np.linalg.norm(n1)), 1e-9)
    n2 /= max(float(np.linalg.norm(n2)), 1e-9)
    anti = max(0.0, min(-float(n1 @ o), float(n2 @ o)))
    if anti < p.min_anti:
        return None
    span = min(float(np.ptp(sb[e1])) + p.cell, float(np.ptp(sb[e2])) + p.cell)
    face = min(1.0, span / (2 * half_w))
    bal = max(0.0, 1.0 - abs(off) / p.bal_scale)
    top = float(Hc[sel].max())
    edge_top = float(max(Hc[e1].max(), Hc[e2].max()))
    wsc = min(1.0, max(0.0, (p.max_width - width) / 0.02))
    score = p.w_anti * anti + p.w_face * face + p.w_bal * bal + p.w_width * wsc
    return Planar(psi % math.pi, off, half_w, s_min, s_max, top, edge_top, anti, face, bal, score, below, above)


def _room(scene: Scene, E, He, pl: Planar, sign: float, gap_full: float, tip: float, p: GraspParams):
    """(clearance m of the fixed finger, the jaw's gap going in m) with the fixed finger on the -sign*o side; None if
    the neighbours leave no room."""
    o = sign * np.array([math.cos(pl.psi), math.sin(pl.psi)])
    b = np.array([-o[1], o[0]])
    # in the grasp's own terms: u along o from the strip's middle, v across
    c = scene.com + np.array([math.cos(pl.psi), math.sin(pl.psi)]) * (pl.s_min + pl.s_max) / 2 \
        + np.array([-math.sin(pl.psi), math.cos(pl.psi)]) * pl.off
    half = pl.width / 2
    face = -(half + p.side_clear)                        # the fixed finger's face
    want = pl.width + p.side_clear + p.reach_in          # the least gap that goes round it
    full = gap_full if p.open_full else min(gap_full, pl.width + p.open_margin)
    # the thing's own parts beside the strip (Planar.below / above, along +psi): the fixed finger's side must leave
    # it room; the moving jaw opens no farther than the other side's allow
    own_fixed, own_moving = (pl.below, pl.above) if sign > 0 else (pl.above, pl.below)
    if own_fixed < p.side_clear + p.finger_t:
        return None
    full = min(full, pl.width + p.side_clear + own_moving - p.finger_t - 0.002)
    if full < want:
        return None
    if not len(E):
        return math.inf, max(want, full)
    rel = E - c
    u, v = rel @ o, rel @ b
    tall = He > tip + 0.001
    u, v = u[tall], v[tall]
    if not len(u):
        return math.inf, max(want, full)

    def rect_dist(u0, u1, v0, v1):
        du = np.maximum(np.maximum(u0 - u, 0.0), u - u1)
        dv = np.maximum(np.maximum(v0 - v, 0.0), v - v1)
        return np.hypot(du, dv)
    hw = p.pad_w / 2
    fixed = float(rect_dist(face - p.finger_t, face, -hw, hw).min())
    if fixed < p.min_room:
        return None
    # the moving jaw: how far it may open before it meets a neighbour (its outer side, 2 mm kept)
    band = np.abs(v) < hw + 0.004
    ahead = u[band & (u > half)]
    allow = (float(ahead.min()) - face - p.finger_t - 0.002) if len(ahead) else math.inf
    gap = min(full, allow)
    if gap < want:
        return None
    return min(fixed, gap - want + p.reach_in), gap


def _tip_below(kin: ArmKinematics, pitch: float) -> float:
    """The fingertip's lowest point under the tool point at this tilt (the tip capsule's centre ~2 mm on along the
    fingers, its 4 mm radius): fingertip_below_tool straight down."""
    fbt = float(kin.cfg.pads["fingertip_below_tool"])
    return (fbt - TIP_R) * math.sin(math.radians(pitch)) + TIP_R


def _reach(kin: ArmKinematics):
    """(upper arm, forearm, the tool point from the wrist flex's axis along the fingers, across them in the arm's plane,
    along the axes): the arm's plane geometry, from its own chain."""
    r = getattr(kin, "_grasp_reach_geo", None)
    if r is None:
        q = np.array([0.2, 0.4, 0.6, 0.9, 0.0, 0.0])
        fr, _ = kin.joint_frames(q)
        s, e, w, zw = fr[1][0], fr[2][0], fr[3][0], fr[3][1]
        T = kin.tool(q)
        a, tool = T[:3, 0], T[:3, 3]
        n = np.cross(zw, a)
        n /= np.linalg.norm(n)
        d = tool - w
        f0, _ = kin.joint_frames(np.zeros(6))
        pc, sh = f0[0][0], f0[1][0]                      # a point on the pan's axis (vertical), the shoulder lift's
        r = (float(np.linalg.norm(e - s)), float(np.linalg.norm(w - e)), float(d @ a), float(d @ n), float(d @ zw),
             pc.copy(), float(sh[2]), float(math.hypot(sh[0] - pc[0], sh[1] - pc[1])))
        kin._grasp_reach_geo = r
    return r


def reachable(kin: ArmKinematics, tool, a, slack: float = 0.004) -> bool:
    """False when no IK can exist: the wrist flex's axis (from the tool point and the fingers' direction) farther from
    the shoulder lift's than the two links reach (a cheap bound before the IK: a failing IK costs ~60 ms)."""
    L1, L2, al, be, ga, pc, pz, r_sh = _reach(kin)
    tool, a = np.asarray(tool, float), np.asarray(a, float)
    # the roll turns the tool point's offset across the fingers round them (the roll's axis is off the tool point):
    # the wrist's axis is within that offset's length of the point al back along the fingers; the shoulder lift's
    # axis is on a circle round the pan's (r_sh out, pz up): the nearest and farthest it can be, whatever the pan
    rho = math.hypot(be, ga)
    c = tool - al * a
    h = math.hypot(c[0] - pc[0], c[1] - pc[1])
    near = math.hypot(h - r_sh, c[2] - pz)
    far = math.hypot(h + r_sh, c[2] - pz)
    return near - rho <= L1 + L2 + slack and far + rho >= abs(L1 - L2) - slack


def _roll_sign(kin: ArmKinematics) -> float:
    """+1 if turning the wrist roll up turns the opening about the fingers' direction positively."""
    s = getattr(kin, "_grasp_roll_sign", None)
    if s is None:
        q = np.array([0.0, 0.3, 0.5, 0.8, 0.0, 0.0])
        a, o0 = kin.tool(q)[:3, 0], kin.opening(q)
        q[4] = 0.1
        o1 = kin.opening(q)
        s = 1.0 if float(np.cross(o0, o1) @ a) > 0 else -1.0
        kin._grasp_roll_sign = s
    return s


def ik_grasp(kin: ArmKinematics, tool, a, o, seed, tol_deg: float = 2.5):
    """Joints (6; the jaw at seed's) with the tool point at tool, the fingers along a and the opening along o, or None.
    Straight down: ArmKinematics.ik with the yaw (exact side). Tilted: the IK with the roll kept, then the roll turned
    to bring the opening round (the roll's axis is ~8 mm off the tool point: placed again after each turn)."""
    a, o = np.asarray(a, float), np.asarray(o, float)
    seed = np.asarray(seed, float)
    if a @ DOWN > 0.9995:
        return kin.ik(tool, DOWN, yaw=math.atan2(o[1], o[0]), seed=seed, flip_ok=False)
    q = seed.copy()
    sgn = _roll_sign(kin)
    for _ in range(5):
        qq = kin.ik(tool, a, None, seed=q)
        if qq is None:
            return None
        qq[5] = seed[5]
        on, an = kin.opening(qq), kin.tool(qq)[:3, 0]
        d = math.atan2(float(np.cross(on, o) @ an), float(on @ o))
        if abs(d) < math.radians(tol_deg) / 2:
            return qq
        r = qq[4] + sgn * d
        cands = [x for x in (r, r - 2 * math.pi, r + 2 * math.pi) if kin.lo[4] <= x <= kin.hi[4]]
        if not cands:
            return None
        qq[4] = min(cands, key=lambda x: abs(x - qq[4]))
        q = qq
    on = kin.opening(q)
    return q if float(on @ o) > math.cos(math.radians(tol_deg)) else None


# the arm's capsules checked against the scene: all of the wrist's, gripper's, jaw's and forearm's against the
# neighbours; the tips and the jaw's link against the thing too (the gripper's capsule is an envelope round the palm
# that reaches over the pads: against the thing, palm_clear stands for it)
def _caps(kin: ArmKinematics):
    out = getattr(kin, "_grasp_caps", None)
    if out is None:
        out = []
        for k, (body, a, b, r) in enumerate(kin._caps):
            if body in ("arm_wrist", "arm_gripper", "arm_jaw", "arm_lower_arm"):
                tip = r <= TIP_R + 1e-6
                out.append(dict(k=k, body=body, r=r, env=True, obj=tip or body == "arm_jaw",
                                sweep=body != "arm_lower_arm"))
        kin._grasp_caps = out
    return out


def _collides(kin: ArmKinematics, scene: Scene, q, a, back: float, p: GraspParams) -> str:
    """'' or what the gripper meets (with q at the grasp, the jaw open; back: the approach's length along -a)."""
    caps = kin.capsules(q)
    steps = np.arange(0.0, back + 1e-9, p.sweep)
    for c in _caps(kin):
        A, B, r = caps[c["k"]]
        s = np.linspace(0.0, 1.0, 6)[:, None]
        P = A + s * (B - A)
        offs = steps if c["sweep"] else np.zeros(1)
        PP = (P[None, :, :] - offs[:, None, None] * np.asarray(a)[None, None, :]).reshape(-1, 3)
        if c["env"] and scene.hits("env", PP, r):
            return "a neighbour"
        if c["obj"] and scene.hits("obj", PP, r):
            return "the thing (a finger on it)"
    return ""


def plan(kin: ArmKinematics, scene: Scene, seed, p: GraspParams | None = None, tried=(), lines: bool = True,
         log=None) -> list:
    """The grasps that pass, best first (module notes). seed: the arm's joints now (the IK's start, the roll's travel).
    tried: [(x, y, heading rad, pitch deg)] base_link. lines: the first's hover and straight line checked (and the
    next ones' until one passes; those that fail are dropped)."""
    p = p or GraspParams()
    seed = np.asarray(seed, float)
    X, Hc, N = scene.obj_cells()
    if len(X) < 3:
        return []
    E, He = scene.env_cells()
    gap_full = float(gap_at(kin.cfg, float(kin.cfg.pads["gripper_open"])))
    # the closing lines: 12 headings and the one level across the arm's plane at the thing (the tilted grasps')
    ur = scene.com - kin.mount[:2]
    ur = ur / max(float(np.linalg.norm(ur)), 1e-9)
    psi_t = math.atan2(ur[0], -ur[1]) % math.pi            # left of the radial: (-ur_y, ur_x)
    psis = [k * math.pi / p.dirs for k in range(p.dirs)] + [psi_t]
    if p.close_psi is not None:
        psis = [p.close_psi % math.pi]
    planars = []
    for psi in psis:
        b = np.array([-math.sin(psi), math.cos(psi)])
        sb = (X - scene.com) @ b
        for off in np.arange(math.floor(sb.min() / p.strip_step) * p.strip_step, sb.max() + 1e-9, p.strip_step):
            pl = _planar(scene, X, Hc, N, psi, float(off), p.pad_w / 2, p)
            if pl is not None:
                planars.append(pl)
    if not planars:
        return []
    # the grasps that missed: counted down here too, so the search reaches different ones before it has enough
    for pl in planars:
        o_ = np.array([math.cos(pl.psi), math.sin(pl.psi)])
        mid = scene.com + o_ * (pl.s_min + pl.s_max) / 2 + np.array([-o_[1], o_[0]]) * pl.off
        if any(math.hypot(mid[0] - tx, mid[1] - ty) < p.tried_r
               and abs(math.remainder(pl.psi - th, math.pi)) < p.tried_ang for tx, ty, th, _ in tried):
            pl.score *= 1.0 - p.tried_cost
    planars.sort(key=lambda pl: -pl.score)
    planars = planars[:p.keep]
    arm_max = p.w_tilt + p.w_joint + p.w_roll
    cands = []                                           # (bound, planar, sign, pitch)
    for pl in planars:
        perp = abs(math.remainder(pl.psi - psi_t, math.pi)) < math.radians(12)
        for pitch in p.pitches:
            if pitch < 89.0 and not (p.tilt_ok and perp and p.close_psi is None):
                continue
            for sign in (1.0, -1.0):
                cands.append((pl.score + p.w_room + p.w_tilt * p.tilt_score.get(pitch, 0.4) + p.w_joint + p.w_roll,
                              pl, sign, pitch))
    cands.sort(key=lambda c: -c[0])
    out, n_ik, fails = [], 0, {}
    q_last = seed                                        # the last that passed: the next IK's start (they're near)
    best = -math.inf
    memo = kin.__dict__.setdefault("_grasp_reach", {})   # (pitch, radius cm, height cm) the IK failed at
    for bound, pl0, sign, pitch in cands:
        if bound < best or n_ik >= p.max_ik:
            break
        pl = pl0
        if pitch < 89.0:                                 # exactly level across the plane, the tilted pads' footprint
            pr = math.radians(pitch)
            hw = 0.5 * (p.pad_w * math.sin(pr) + p.pad_len * math.cos(pr))
            pl = _planar(scene, X, Hc, N, psi_t, pl0.off, hw, p)
            if pl is None:
                continue
        tip = p.tip_z_low if scene.top < p.low_top else p.tip_z
        room = _room(scene, E, He, pl, sign, gap_full, tip, p)
        if room is None:
            fails["neighbours"] = fails.get("neighbours", 0) + 1
            continue
        clear, gap = room
        s_room = min(1.0, clear / p.room_scale)
        psi = pl.psi
        o2 = sign * np.array([math.cos(psi), math.sin(psi)])
        b2 = np.array([-math.sin(psi), math.cos(psi)])
        mid = scene.com + np.array([math.cos(psi), math.sin(psi)]) * (pl.s_min + pl.s_max) / 2 + b2 * pl.off
        pr = math.radians(pitch)
        if pitch > 89.0:
            a = DOWN.copy()
        else:
            u = mid - kin.mount[:2]
            u = u / max(float(np.linalg.norm(u)), 1e-9)
            a = np.array([math.cos(pr) * u[0], math.cos(pr) * u[1], -math.sin(pr)])
            perp = np.array([-u[1], u[0]])               # level across the plane, the scored line's way round
            o2 = sign * perp * (1.0 if perp @ np.array([math.cos(psi), math.sin(psi)]) >= 0 else -1.0)
        o = np.array([o2[0], o2[1], 0.0])
        # the fingers' height: low (the tested grasp), or up so the palm clears a tall thing's top; and for a thing
        # tall enough, higher up its side too (the pads still on 60 % of it): the reach's edge (the robot's arm, its
        # mount high: tilted 75 deg reaches 0.36 m with the tips 5 mm up, farther held higher)
        tz0 = tip if pl.top - tip <= p.palm_clear else pl.top - p.palm_clear + 0.003
        if p.grip_mid > 0:                               # the pads round its middle height (pick.PickParams.grip_mid)
            tz0 = max(tz0, p.grip_mid * pl.top - _tip_below(kin, pitch))
        tzs = [tz0] + ([0.4 * pl.edge_top] if 0.4 * pl.edge_top - tz0 > 0.008 else [])
        for tz in tzs:
            face_xy = mid - o2 * (pl.width / 2 + p.side_clear)
            tool = np.array([face_xy[0] + a[0] * p.pad_mid, face_xy[1] + a[1] * p.pad_mid, tz + _tip_below(kin, pitch)])
            # the IK's failures by tilt, reach (5 mm) and height (5 mm): one there failed, the next one there is
            # skipped (the arm turns with its pan; straight down the closing line's heading moves the tool point a few
            # mm with the roll's offset: near enough)
            rad = tool[:2] - kin.mount[:2]
            key = (pitch, round(float(np.hypot(*rad)) * 200), round(float(tool[2]) * 200))
            if memo.get(key) or not reachable(kin, tool, a):
                fails["reach"] = fails.get("reach", 0) + 1
                continue
            n_ik += 1
            q = ik_grasp(kin, tool, a, o, q_last)
            if q is None:
                q = ik_grasp(kin, tool, a, o, seed) if q_last is not seed else None
            if q is None:
                memo[key] = True
                fails["reach"] = fails.get("reach", 0) + 1
                continue
            opening = q_for_gap(kin.cfg, gap)
            q[5] = opening
            ok, why = kin.clear(q)
            if not ok:
                fails[why] = fails.get(why, 0) + 1
                continue
            back = (scene.top + p.hover_dz - tz) if pitch > 89.0 else (scene.top + p.tilt_clear - tz) / math.sin(pr)
            hit = _collides(kin, scene, q, a, back, p)
            if hit:
                fails[hit] = fails.get(hit, 0) + 1
                continue
            margin = float(np.min(np.minimum(q[:5] - kin.lo[:5], kin.hi[:5] - q[:5])))
            s_joint = min(1.0, max(0.0, margin / 0.3))
            s_roll = 1.0 - min(1.0, abs(q[4] - seed[4]) / math.pi)
            s_tilt = p.tilt_score.get(pitch, 0.4)
            terms = dict(anti=round(pl.anti, 2), face=round(pl.face, 2), balance=round(pl.bal, 2),
                         width=round(pl.width, 4), room=round(min(clear, 1.0), 4), tilt=s_tilt,
                         joints=round(s_joint, 2), roll=round(s_roll, 2))
            score = pl.score + p.w_room * s_room + p.w_tilt * s_tilt + p.w_joint * s_joint + p.w_roll * s_roll
            centre = np.array([mid[0], mid[1], tool[2] + p.pad_mid * math.sin(pr)])
            yaw = math.atan2(o[1], o[0])
            if any(math.hypot(mid[0] - tx, mid[1] - ty) < p.tried_r and abs(math.remainder(yaw - th, math.pi))
                   < p.tried_ang for tx, ty, th, _ in tried):
                terms["tried"] = True                    # (its planar score already carries the cost)
            out.append(Grasp(tool, a, o, pitch, yaw, centre, q, opening, gap, pl.width, tz, score, terms))
            best = max(best, score)
            q_last = q.copy()
            q_last[5] = seed[5]
            break
        if len(out) >= p.enough:
            break
    out.sort(key=lambda g: -g.score)
    if log is not None:
        log(f"grasp plan: {len(planars)} closing lines kept, {n_ik} IK, {len(out)} grasps"
            + (f"; turned down: {', '.join(f'{k} {v}' for k, v in fails.items())}" if fails else ""))
    if not lines:
        return out
    kept, tries = [], 0
    for g in out:
        if tries >= p.lines:
            break
        tries += 1
        if with_line(kin, g, scene.top, p):
            kept.append(g)
            break
    if not kept:
        return []
    i = next(k for k, g in enumerate(out) if g is kept[0])
    return kept + out[i + 1:]


def with_line(kin: ArmKinematics, g: Grasp, top: float, p: GraspParams | None = None) -> bool:
    """The grasp's hover (back along the fingers: straight down over its top + hover_dz, tilted until its tips are
    tilt_clear over the top) and the straight line in from it: set on g, True if both exist."""
    p = p or GraspParams()
    if g.top_down:
        hover = g.tool + np.array([0.0, 0.0, top + p.hover_dz])
    else:
        hover = g.tool - g.a * (top + p.tilt_clear - g.tip) / math.sin(math.radians(g.pitch))
    appr, yaw = g.fingers()
    qh = kin.ik(hover, appr, yaw=yaw, seed=g.q, flip_ok=False) if yaw is not None else kin.ik(hover, appr, None, seed=g.q)
    if qh is None or not kin.clear(qh)[0]:
        return False
    qh[5] = g.opening
    if not g.top_down and float(kin.opening(qh) @ g.o) < math.cos(math.radians(5)):
        return False
    wps = mo.line(kin, qh, g.tool, appr, yaw)
    if wps is None:
        return False
    if not g.top_down and float(kin.opening(wps[-1]) @ g.o) < math.cos(math.radians(5)):
        return False
    g.hover, g.q_hover, g.line = hover, qh, wps
    return True


def describe(g: Grasp) -> str:
    """One line on what was chosen and why (the console's event)."""
    how = "fingers straight down" if g.top_down else f"tilted {g.pitch:.0f} deg"
    t = g.terms
    room = t.get("room", math.inf)
    return (f"{how}, closing across {1000 * g.width:.0f} mm at {math.degrees(g.yaw) % 180:.0f} deg "
            f"(grip {t['anti']:.2f}, contact {t['face']:.2f}, balance {t['balance']:.2f}"
            + (f", {1000 * room:.0f} mm from a neighbour" if room < 0.05 else "")
            + f"), jaw {1000 * g.gap:.0f} mm, score {g.score:.2f}" + (" (near a missed one)" if t.get("tried") else ""))
