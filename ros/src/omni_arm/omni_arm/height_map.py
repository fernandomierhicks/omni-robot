"""What the depth camera adds to the lidar for navigation: a 2.5D height map of the floor fused over many frames
(design.md 4.5, 4.11). No ROS.

The lidar scans one plane 163 mm up. The D435 sees below and above it: a shoe, a box edge, a table top, a drop. A
single frame at driving speed is a poor witness: the floor 1-2 m ahead is seen edge-on, sparse and noisy, and a rug's
edge or a sill looks like a small object (the per-frame layer of Nov 5 closed doors that way; floor_obstacles.py).
Here every frame adds evidence to the map's own cells, and a cell is judged on what many frames saw:

  per frame  the points against the floor plane that frame sees (floor_vision's fit: the base's pitch drops out),
             then per map cell with >= MIN_PTS points: the median height, the 80th percentile, the lowest point
  fused      per cell a running mean of those (recent frames weigh more, capped at N_MAX; a look CHANGE away
             restarts it: a moved thing clears in a couple of frames), the evidence count, when it was last seen. A cell keeps its state while out of view (under the camera's 0.34 m blind zone, behind
             or beside the robot)
  classes    UNKNOWN   too little evidence, an obstacle not seen again for obs_ttl (it may have gone; 0 = kept until seen gone), or a drop not
                       yet confirmed (deep under the floor but seen from far or briefly: never known floor)
             FLOOR     its 90th percentile under STEP_MIN over the local floor (BASE_R round it: relief)
             STEP      raised STEP_MIN..OBS_H over a big region (STEP_AREA): a rug, a sill, a raised floor. Drivable
             LOW       raised LOW_H..OBS_H, compact: a toy, a flat thing. Drivable over but slowed for; a catalog item
             OBSTACLE  OBS_H .. TOP (the robot's top: a table top counts) seen in >= OBS_N frames
             DROP      its median DROP_H or more under the robot's floor, seen near (DROP_RANGE) in DROP_N
                       frames over DROP_CELLS cells (stairs, a step down), its edge seen from within EDGE_SEE, and
                       the unseen cells next to it (the lower floor just past an edge is hidden from above). Until
                       the edge is seen that near it is a suspected drop: UNKNOWN, and the robot slows to V_EDGE
                       near it (from far a ramp down hides past its edge just like a step)
  levels     a floor at another height (OBS_H or more up or down, big) joined to the robot's floor by a walkable
             surface (cells spanning under SMOOTH, neighbours under JUMP apart: a ramp) is floor (raised: STEP),
             never a drop or an obstacle; things on it are judged against it (Nov 25)
  walked     where the robot has driven (walk(): its trail, WALK_R either side) is walkable whatever the camera saw:
             levels joins floors through it (Nov 27, Explore at 2 m/s on a new map: crossing the family room's ramp
             fast the camera never saw it near enough to chain it, the raised room flickered between floor and a 68 mm
             obstacle, and NavFn's route flipped between the two ramps for 90 s until the jam check gave up). A drop the
             robot never drove over is untouched
  datum      heights are stored against one level for the whole map, not each frame's floor: every frame is
             registered on the map (the median height difference over the smooth cells both see, REG_MIN of them
             agreeing within REG_TOL), which gives the robot's floor (z) in it; classes judge against z. Stored
             against each frame's own floor, the family room seen from on top read level with the hallway seen from
             below, and its ramp's top, glimpsed from the hallway, became a 68 mm ridge across the doorway: no path
             home (Nov 25, world:=home, hm12). A frame overlapping the map without agreeing is dropped
  footprint  where the robot stands (within FOOTPRINT_CLEAR) nothing is an obstacle or a drop
  costmap    OBSTACLE and DROP only (Nav2's StaticLayer on /floor_obstacles/grid). Nothing low ever closes a door
  speed      speed_limit(): along the way the robot is going, the nearest UNKNOWN cell sets a speed it can stop
             in before reaching it (BRAKE m/s^2, never under V_MIN); a LOW thing on the path (or just beside it,
             near) likewise, down to V_LOW at it (Nov 26; before, any LOW within 2.5 m capped V_LOW flat); a known
             floor or step leaves the speed alone. Driving sideways or backwards into ground the forward camera
             hasn't seen is therefore slow by itself. A suspected drop slows it to V_EDGE; with trust_edges (a full
             map: the console's Fast mode, Nov 27) not within EDGE_TRUST of an edge drawn on the map (set_edges: the
             console's /terrain/edges, a step, ramp or rug up to TRUST_H): the map already says that level change is
             walkable. Drops nobody drew (the den's step is a no-go zone, not an edge) still slow it. With
             trust_edges a drawn edge also joins levels: surfaces within EDGE_JOIN of one trusted edge are one walk
             (levels), so a floor up a drawn ramp stays floor though the camera, passing at speed, never saw the ramp
             near enough to chain it (Nov 27, world:=home: the raised family room became an obstacle after a Fast run)
  labels     an AI's (or a person's) word on a cell overrides the class (floor, step, low, obstacle) until the cell
             is seen to change by LABEL_CHANGE

Memory (Dec 4, Fernando: "remember it unless it confirms it is no longer there"; one logical lidar + D435 map). The map
starts empty at every start (it lives in memory only) and keeps what it saw. A mark goes away only on evidence:
  camera     the camera sees the floor in its cells (CHANGE restarts the cell's evidence: a moved thing clears in a
             couple of frames)
  lidar      lidar_clear(): the scan plane (scan_h over the floor, 163 mm) passing through a mark the camera saw reach
             that plane (band: points within LIDAR_BAND of it; a shoe under the plane or a sofa's overhang over it is
             never the lidar's to clear) for LIDAR_N scans with no return within a cell of it, while the camera isn't
             looking there (LIDAR_UNSEEN): a person's legs that walked away, a chair moved. The lidar's longer range
             clears what the camera can't see again
  driven     the robot drove over it (walk(): its centre's trail, WALK_R either side, inside its body): nothing can
             be there. Marked as a time, so the camera seeing the thing again later (it was pushed back) marks it again
  fading     an OBSTACLE region not seen for fade_time and not within wall_keep of what the lidar's map has (walls,
             furniture: things there stay put) becomes FADED: in the costmap a cost the planner avoids but may cross
             (fade_val: from 99 at fade_time to fade_cost at twice it), and the speed limit slows to v_min before it so
             the camera looks again on the way: seen there, it is an obstacle again (and the route goes round); gone,
             it clears. Things in the middle of a room move; things by the walls don't (Fernando)
Faster reaction (Dec 4; Nov 29: shoes dropped 1.4-2.4 m ahead were hit in 3 of 7): a tall thing near the camera is an
obstacle from one frame (ONE_RANGE, ONE_H; it lapses after ONE_TTL unless seen again), an OBSTACLE on the way ahead
slows the robot to stop short of it (speed_limit), and classes_window() judges only the cells round the robot (the far
ones can't have changed) so the node can run it several times a second, also on a Pi.

Every threshold is an estimate (sim, Nov 5), to tune against the real D435 (characterization/realsense).
"""

from __future__ import annotations

import math

import numpy as np

from omni_arm import floor_vision as fv

UNKNOWN, FLOOR, STEP, LOW, OBSTACLE, DROP, FADED = 0, 1, 2, 3, 4, 5, 6
NAMES = ("unknown", "floor", "step", "low", "obstacle", "drop", "faded")

RANGE = 2.5             # m from the camera (along its axis)
MIN_PTS = 3             # points a cell needs in a frame to count as seen
N_MAX = 8.0             # evidence cap: the newest ~N_MAX frames dominate (a moved thing clears in a few)
N_MIN = 1.5             # evidence to judge a cell at all
STEP_MIN = 0.004        # m: raised less than this is floor
LOW_H = 0.008           # m: a compact thing this tall (90th percentile: a 12 mm crayon reads ~10 in a 5 cm cell) is
LOW_N = 3.0             # LOW, seen in this many frames; a false one only slows the robot (floor p90 ~6 mm at 2 m)
OBS_H = 0.030           # m: an obstacle (above every level step in a house: rugs 8-16 mm, a raised tile floor ~12)
OBS_N = 2.0             # evidence an obstacle needs
DROP_H = 0.05           # m under the floor: a drop
TOP = 0.60              # m: the robot's top; higher things are out of its way
STEP_AREA = 0.10        # m^2: a raised region this big (or STEP_LEN long) is a level step, not a thing
STEP_LEN = 0.40
OBS_TTL = 120.0         # s: an obstacle not seen again goes UNKNOWN (slow, not blocked); HeightMap.obs_ttl,
                        # the node's obstacle_ttl (robot.yaml 0, Dec 3: kept until the camera sees the floor there)
CHANGE = 0.008          # m: a look this far from the cell's fused height restarts its evidence (a thing moved,
                        # or a 12 mm one arrived; an obstacle still needs OBS_H in OBS_N frames)
DROP_SHADOW = 0.6       # m: unseen cells next to a drop are the drop's shadow (the lower floor just past an edge
                        # is hidden from above), marked DROP this far
DROP_N, DROP_RANGE, DROP_CELLS = 3.0, 1.5, 6   # a drop: seen in this many frames, within this range of the camera
                        # (a 1 deg error in the frame's floor plane is 4 cm at 2.5 m), in a region this many cells
# Ramps against drops (Nov 25, the home's family room: a 13 mm lip and a 20 deg ramp, 68 mm, at each entry; the den a
# 165 mm step): a floor at another height that a walkable surface joins to the robot's is a floor, wherever it is
SMOOTH = 0.035          # m: a cell whose points span less than this (90th - 10th percentile) is a surface: a floor or
                        # a ramp (20 deg is 18 mm over a 5 cm cell, plus the lip), not an edge or a thing's side
JUMP = 0.035            # m: neighbouring surface cells this close in height are one surface
LEVEL_AREA, LEVEL_LEN = 0.25, 0.6   # m^2, m: a surface region off the robot's level this big is a floor (smaller: a
                        # thing's top, judged as before)
EDGE_SEE = 0.40         # m: a drop is confirmed only once the camera has seen its edge from this near (horizontal).
                        # Past an edge, from far, a ramp hides under the grazing rays exactly as the floor past a step
                        # does; from within H / tan(slope) (0.51 m for 20 deg at the riser's 0.19 m) the ramp is in
                        # view and joins its floor. Until then the low floor is a suspected drop: unknown, approached
FIT_COS, FIT_D = math.cos(math.radians(4.0)), 0.025   # a frame whose floor fit is further than this from the
                        # robot's own floor (tilt, offset) is skipped: near a ramp's top the floor left in view is a
                        # sliver and the fit takes the ramp or the floor past it (sim, Nov 25: 10-19 deg, 80-220 mm
                        # off, heights 100 mm wrong); on the ramp the base is pitched. Driving level: within 1.5 deg, 15 mm
EDGE_TRUST = 1.5        # m: suspected drop cells this near a trusted drawn edge are that edge (trust_edges): the
                        # lower floor past a ramp's top is seen from up to EDGE_LOOK + the robot's radius ahead
WALK_R = 0.15           # m either side of the robot's own trail: walked cells (the robot is 0.24 in radius)
EDGE_JOIN = 0.6         # m: surfaces this near one trusted drawn edge are joined (a 6 in ramp and its lip)
TRUST_H = 0.08          # m: a drawn edge up to this high is trusted (the home's ramp lips 12.7 mm, its raised family
TRUST_KINDS = ("step", "ramp", "rug", "")   # room 68 mm); a drawn edge of these kinds
V_EDGE = 0.2            # m/s: at this speed, within EDGE_LOOK of a suspected drop, so the camera gets frames between
EDGE_LOOK = 1.0         # seeing a ramp (0.51 m) and confirming a drop (EDGE_SEE), and stops short of a real one
BASE_R = 0.5            # m: the local floor level round a cell (seen floor cells within ~this): heights against it
                        # (relief) cancel the frame planes' small tilt errors, which grow with range
ROBOT_RADIUS = 0.24
BRAKE = 0.8             # m/s^2: the deceleration the speed limit budgets for (est; MPPI's limit is 2)
V_MIN, V_LOW, V_BLIND = 0.25, 0.4, 0.3      # m/s: creeping into the unknown, near a low thing, the camera silent
LOOK = 2.5              # m: how far along the path the speed limit looks
LOW_SIDE, LOW_SIDE_NEAR = 0.3, 0.5   # m: a LOW thing this far beside the path slows the robot once this near ahead
LABEL_CHANGE = 0.006    # m: a labelled cell whose height changes this much forgets the label
LEVEL_EDGE = 0.15       # m from a floor up or down a ramp: relief there is also judged against the higher floor
                        # round it (base_hi), never only the two floors' mean
FOOTPRINT_CLEAR = ROBOT_RADIUS + 0.05   # m round the robot: no obstacle or drop. A mark just inside the robot's
                        # inscribed radius put its own cell in collision: Nav2 planned nowhere and its backup and spin
                        # refused to move (Nov 25, world:=home, hm15: by the family room's sofa). The robot is there,
                        # so nothing else is; a real thing that close is the lidar's and the collision monitor's
REG_MIN = 30           # overlapping smooth cells a frame needs to register its floor on the map (fewer: new ground,
                        # stored against the last z)
REG_TOL, REG_AGREE = 0.012, 0.5   # m, share: that many of them within this of the median, else the frame is dropped
LABELS = {"floor": FLOOR, "rug": STEP, "step": STEP, "low": LOW, "toy": LOW, "obstacle": OBSTACLE, "drop": DROP}
# memory (module notes, Dec 4)
FADE_TIME = 300.0       # s: an obstacle away from walls not seen this long fades (HeightMap.fade_time; 0 = never)
WALL_KEEP = 0.30        # m: an obstacle region this near the lidar's map (walls, furniture) never fades
WALL_SKIP = 0.15        # m: obstacle cells this near the lidar's map's occupied cells stay out of Nav2's grid
WALL_TRUST = 1.2        # m: an obstacle within wall_keep of the lidar's walls reaches Nav2 only once its evidence
                        # was seen from this near (the D435's depth error smears a wall's foot 10-20 cm onto the floor
                        # in front of it when seen from 2 m and more; held by the memory it shut a 0.7 m hall, Dec 4)
OBS_GROW = 0.05         # m: obstacles grow this much in Nav2's grid (the marks are a thing's edges, on 5 cm cells, in
                        # a map that steps 2-8 cm with SLAM: a shoe passed at the robot's radius from its marks was
                        # grazed, Dec 4, sim)
FADE_COST = 40          # occupancy (0-100) of a faded mark at its oldest (2 x fade_time); 99 when it starts fading
SCAN_H = 0.163          # m over the floor: the lidar's plane (the node takes it from TF)
LIDAR_BAND = 0.03       # m: a cell whose points reach this near the scan plane is the lidar's to vouch for
LIDAR_N = 5             # scans through a mark, none returning within a cell of it, to clear it
LIDAR_RANGE = 2.5       # m: rays checked this far (past ~2.5 m the A2M8's beams are 4 cm apart: a chair leg slips by)
LIDAR_UNSEEN = 1.0      # s: the camera hasn't seen the cell this long (what it sees now, it judges itself)
# faster reaction (module notes)
ONE_RANGE = 1.5         # m: a cell seen this near is judged from one frame
ONE_H = 0.06            # m of relief that one frame needs (twice OBS_H)
ONE_TTL = 2.0           # s: a one-frame mark not seen again within this lapses (a flying pixel isn't remembered)
V_STOP = 0.15           # m/s: an obstacle on the way ahead brakes the robot to this at it (over 0.1: the heading
                        # then follows the velocity, not a yaw that faces the thing)
DRIVE_STEP = 0.40       # m: a pose step longer than this (a SLAM jump) doesn't count as driven


def stop_speed(d: float, brake: float, latency: float = 0.0) -> float:
    """The speed (m/s) that stops within d (m): latency s of reaction at full speed, then brake m/s^2.
    latency 0 is the law before Nov 27, sqrt(2 brake d)."""
    at = brake * max(latency, 0.0)
    return math.sqrt(at * at + 2.0 * brake * max(d, 0.0)) - at


def frame_points(frame: fv.DepthFrame, stride: int = 1, rng=None, robot_radius: float = ROBOT_RADIUS):
    """(x, y, h) per point in base_link, h over the floor plane the frame sees, or None (too little floor)."""
    z = frame.depth[::stride, ::stride]
    hh, ww = z.shape
    fx, fy, cx, cy = frame.K
    v, u = np.mgrid[0:hh, 0:ww]
    u = u * stride + (stride - 1) / 2
    v = v * stride + (stride - 1) / 2
    ok = np.isfinite(z) & (z > 0.05) & (z < RANGE)
    zc = z[ok]
    pc = np.stack([(u[ok] - cx) / fx * zc, (v[ok] - cy) / fy * zc, zc], axis=1)
    T = frame.T_base_cam
    P = pc @ T[:3, :3].T + T[:3, 3]
    P = P[np.hypot(P[:, 0], P[:, 1]) > robot_radius]
    if len(P) < 100 or np.sum(np.abs(P[:, 2]) < 0.03) < 50:
        return None                                       # no floor to measure against
    n, d = fv._floor_plane(P, rng or np.random.default_rng(0))
    if n[2] < FIT_COS or abs(d) > FIT_D:
        return None                                       # not the robot's own floor: skip the frame
    return np.c_[P[:, 0], P[:, 1], P @ n + d]


class HeightMap:
    """The fused map on the map's own cells (module notes)."""

    def __init__(self):
        self.res = None
        self.origin = (0.0, 0.0)
        self.n = np.zeros((0, 0), np.float32)          # evidence
        self.med = np.zeros((0, 0), np.float32)        # fused median height
        self.p80 = np.zeros((0, 0), np.float32)
        self.low = np.zeros((0, 0), np.float32)        # fused lowest point
        self.t = np.zeros((0, 0))                      # last seen
        self.near = np.zeros((0, 0), np.float32)       # fused distance from the camera it was seen at
        self.close = np.zeros((0, 0), np.float32)      # the nearest it was ever seen from (0 = never)
        self.label = np.zeros((0, 0), np.int8)         # 0 = none, else a class
        self.label_h = np.zeros((0, 0), np.float32)    # p80 when labelled
        self.walked = np.zeros((0, 0), bool)           # the robot's own trail (walk)
        self.t_frame = -math.inf                       # the last frame's time (camera health)
        self.suspect = np.zeros((0, 0), bool)          # the last classes()'s suspected drops (the speed limit's)
        self.z = 0.0                                   # the robot's floor against the map's datum (registration)
        self.n_reg, self.n_unreg = 0, 0                # frames registered on the map / dropped as not agreeing
        self.brake, self.latency = BRAKE, 0.0          # the speed limit's stopping law (stop_speed; the node's params)
        self.v_min = V_MIN                             # m/s: right at floor the camera hasn't seen (the node's)
        self.obs_ttl = OBS_TTL                         # s an obstacle out of sight stays one; 0 = until seen gone
        self.floor_limit = True                        # False: no limit for unseen floor and low things (a full map,
                                                       # the console's Fast mode); a suspected drop still slows it
        self.trust_edges = False                       # True: suspected drops at a drawn edge don't slow it (module notes)
        self.edges: list = []                          # trusted drawn edges: (n, 2) polylines, map frame
        self._bands = (None, [])                       # (geometry key, a cell mask per trusted edge: EDGE_JOIN band)
        # memory (module notes, Dec 4)
        self.band = np.zeros((0, 0), np.float32)       # fused share of looks whose points reach the scan plane
        self.lidar_free = np.zeros((0, 0), np.int16)   # scans through the cell since the last return near it
        self.driven = np.zeros((0, 0))                 # when the robot last drove over it (0 = never)
        self.fade_time, self.wall_keep, self.fade_cost = FADE_TIME, WALL_KEEP, FADE_COST
        self.scan_h, self.lidar_n = SCAN_H, LIDAR_N
        self.one_frame = True                          # a tall thing near the camera from one frame
        self.wall_band = None                          # cells within wall_keep of the lidar map's occupied ones
        self.wall_skip, self.obs_grow, self.wall_trust = WALL_SKIP, OBS_GROW, WALL_TRUST
        self.wall_near = None                          # cells within wall_skip of them (occupancy leaves them out)
        self.fade_val = np.zeros((0, 0), np.int8)      # the last classes()'s faded marks' occupancy (0 = none)
        self.level_hint = None                         # the last full classes()'s level mask (classes_window)
        self.n_lidar_cleared = self.n_driven = 0       # cells cleared by the lidar, marks driven over (counters)

    _FIELDS = ("n", "med", "p80", "low", "t", "near", "close", "label", "label_h", "walked", "band", "lidar_free",
               "driven")

    @property
    def shape(self):
        return self.n.shape

    def geometry(self, res: float, ox: float, oy: float, width: int, height: int) -> bool:
        """Take the map's geometry, keeping what overlaps. True if it changed."""
        if (self.res, self.origin, self.n.shape) == (res, (ox, oy), (height, width)):
            return False
        new = {k: np.zeros((height, width), getattr(self, k).dtype) for k in self._FIELDS}
        if self.res == res and self.n.size:
            di, dj = round((self.origin[1] - oy) / res), round((self.origin[0] - ox) / res)
            h0, w0 = self.n.shape
            i0, i1, j0, j1 = max(0, di), min(height, di + h0), max(0, dj), min(width, dj + w0)
            if i0 < i1 and j0 < j1:
                for k in self._FIELDS:
                    new[k][i0:i1, j0:j1] = getattr(self, k)[i0 - di:i1 - di, j0 - dj:j1 - dj]
        self.res, self.origin = res, (ox, oy)
        for k in self._FIELDS:
            setattr(self, k, new[k])
        self.wall_band, self.wall_near, self.level_hint = None, None, None
        return True

    def set_walls(self, walls: np.ndarray | None):
        """The lidar map's occupied cells (the map's own grid): obstacle regions within wall_keep of them never fade, and
        obstacle cells within wall_skip of them stay out of occupancy() (the camera's marks of a wall's face or a door's
        jamb, a cell or two in front of where the lidar put it: Nav2 has the wall already, and inflated they narrowed
        doorways, Dec 4)."""
        if walls is None or self.res is None or walls.shape != self.n.shape:
            self.wall_band = self.wall_near = None
            return
        w = walls.astype(bool)
        k = int(math.ceil(self.wall_keep / self.res))
        self.wall_band = fv._dilate(w, k) if k > 0 else w
        k = int(round(self.wall_skip / self.res))
        self.wall_near = fv._dilate(w, k) if k > 0 else None

    def walk(self, x0: float, y0: float, x1: float, y1: float, r: float = WALK_R, t: float | None = None):
        """The robot drove from (x0, y0) to (x1, y1) (map frame): the cells within r of that segment are walked; with t
        (and a step under DRIVE_STEP: not a SLAM jump) they are driven over at t (module notes: memory)."""
        if self.res is None or not self.walked.size:
            return
        k = int(math.ceil(r / self.res)) + 1
        H, W = self.walked.shape
        j0 = max(0, int((min(x0, x1) - self.origin[0]) / self.res) - k)
        j1 = min(W, int((max(x0, x1) - self.origin[0]) / self.res) + k + 1)
        i0 = max(0, int((min(y0, y1) - self.origin[1]) / self.res) - k)
        i1 = min(H, int((max(y0, y1) - self.origin[1]) / self.res) + k + 1)
        if i0 >= i1 or j0 >= j1:
            return
        ii, jj = np.mgrid[i0:i1, j0:j1]
        cx, cy = self.xy(ii, jj)
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        u = np.clip(((cx - x0) * dx + (cy - y0) * dy) / L2, 0.0, 1.0) if L2 > 1e-12 else 0.0
        under = np.hypot(cx - x0 - u * dx, cy - y0 - u * dy) <= r
        self.walked[i0:i1, j0:j1] |= under
        if t is not None and L2 < DRIVE_STEP ** 2:
            sub = self.driven[i0:i1, j0:j1]
            marked = under & (self.p80[i0:i1, j0:j1] - self.z >= OBS_H) & (self.t[i0:i1, j0:j1] > sub)
            self.n_driven += int(marked.sum())
            sub[under] = t

    def lidar_clear(self, t: float, origin, angles: np.ndarray, ranges: np.ndarray) -> int:
        """One scan (map frame: the lidar at origin (x, y), each beam's direction and range, inf / nan = no return):
        the camera's marks that reach the scan plane, which the beams pass through for lidar_n scans with no return
        within a cell of them and which the camera hasn't seen for LIDAR_UNSEEN, are forgotten (module notes: memory).
        Returns how many cells were forgotten."""
        if self.res is None or not self.n.size:
            return 0
        H, W = self.n.shape
        ox, oy = float(origin[0]), float(origin[1])
        # only the cells within LIDAR_RANGE of the lidar (views: writes go to the map)
        k = int(math.ceil(LIDAR_RANGE / self.res)) + 2
        ci, cj = int(math.floor((oy - self.origin[1]) / self.res)), int(math.floor((ox - self.origin[0]) / self.res))
        i0, i1, j0, j1 = max(0, ci - k), min(H, ci + k + 1), max(0, cj - k), min(W, cj + k + 1)
        if i0 >= i1 or j0 >= j1:
            return 0
        win = np.s_[i0:i1, j0:j1]
        free = self.lidar_free[win]
        cand = ((self.n[win] >= 1.0) & (self.band[win] >= 0.5) & (self.p80[win] - self.z >= OBS_H)
                & (self.t[win] < t - LIDAR_UNSEEN))
        free[~cand] = 0
        if not cand.any():
            return 0
        angles, ranges = np.asarray(angles, float), np.asarray(ranges, float)
        ok = np.isfinite(ranges) & (ranges > 0.05)
        if not ok.any():
            return 0
        a, r = angles[ok], ranges[ok]
        h, w = i1 - i0, j1 - j0
        wx0, wy0 = self.origin[0] + j0 * self.res, self.origin[1] + i0 * self.res
        # the cells each beam passes through, short of its return by a cell and a half, within LIDAR_RANGE
        L = np.minimum(r - 1.5 * self.res, LIDAR_RANGE)
        step = self.res / 2
        s = np.arange(step, max(float(L.max()), step) + 1e-9, step)
        ss = np.broadcast_to(s, (len(a), len(s)))
        keep = ss < L[:, None]
        jj = np.floor((ox + ss * np.cos(a)[:, None] - wx0)[keep] / self.res).astype(int)
        ii = np.floor((oy + ss * np.sin(a)[:, None] - wy0)[keep] / self.res).astype(int)
        on = (ii >= 0) & (ii < h) & (jj >= 0) & (jj < w)
        passed = np.zeros((h, w), bool)
        passed[ii[on], jj[on]] = True
        # the returns (within LIDAR_RANGE + a cell) and the cells round them
        nr = r <= LIDAR_RANGE + self.res
        hj = np.floor((ox + r[nr] * np.cos(a[nr]) - wx0) / self.res).astype(int)
        hi = np.floor((oy + r[nr] * np.sin(a[nr]) - wy0) / self.res).astype(int)
        hon = (hi >= 0) & (hi < h) & (hj >= 0) & (hj < w)
        hit = np.zeros((h, w), bool)
        hit[hi[hon], hj[hon]] = True
        hit = fv._dilate(hit, 1)
        free[cand & hit] = 0
        free[cand & passed & ~hit] += 1
        gone = cand & (free >= self.lidar_n)
        n = int(gone.sum())
        if n:
            for f in self._FIELDS:
                if f not in ("walked", "driven"):
                    getattr(self, f)[win][gone] = 0
            self.n_lidar_cleared += n
        return n

    def set_edges(self, edges: list) -> int:
        """The map's drawn edges ([{"points": [[x, y], ...], "height": m, "kind": ...}], map frame); keeps the ones
        trust_edges may trust (a step, ramp or rug up to TRUST_H). Returns how many."""
        self.edges = [np.asarray(e["points"], float) for e in edges
                      if len(e.get("points", [])) >= 2 and float(e.get("height", 0.0)) <= TRUST_H
                      and e.get("kind", "") in TRUST_KINDS]
        self._bands = (None, [])
        return len(self.edges)

    def edge_bands(self) -> list:
        """A mask per trusted edge: the cells within EDGE_JOIN of it (cached for the map's geometry)."""
        key = (self.res, self.origin, self.n.shape, len(self.edges))
        if self._bands[0] != key:
            H, W = self.n.shape
            ii, jj = np.mgrid[0:H, 0:W]
            x, y = self.xy(ii, jj)
            bands = []
            for pl in self.edges:
                keep, self.edges = self.edges, [pl]
                bands.append(self.near_edge(x, y, EDGE_JOIN))
                self.edges = keep
            self._bands = (key, bands)
        return self._bands[1]

    def near_edge(self, x: np.ndarray, y: np.ndarray, r: float = EDGE_TRUST) -> np.ndarray:
        """Which points are within r of a trusted drawn edge."""
        near = np.zeros(np.shape(x), bool)
        for pl in self.edges:
            for (ax, ay), (bx, by) in zip(pl[:-1], pl[1:]):
                dx, dy = bx - ax, by - ay
                L2 = dx * dx + dy * dy
                u = np.clip(((x - ax) * dx + (y - ay) * dy) / L2, 0.0, 1.0) if L2 > 1e-12 else 0.0
                near |= np.hypot(x - ax - u * dx, y - ay - u * dy) < r
        return near

    def ij(self, xy: np.ndarray):
        """Cell indices (i row = y, j col = x) of map points, and which are on the map."""
        j = np.floor((xy[:, 0] - self.origin[0]) / self.res).astype(int)
        i = np.floor((xy[:, 1] - self.origin[1]) / self.res).astype(int)
        ok = (i >= 0) & (i < self.n.shape[0]) & (j >= 0) & (j < self.n.shape[1])
        return i, j, ok

    def xy(self, i, j):
        return self.origin[0] + (np.asarray(j) + 0.5) * self.res, self.origin[1] + (np.asarray(i) + 0.5) * self.res

    def update(self, t: float, pts: np.ndarray, cam_xy=None):
        """One frame: (x, y, h) points in the map frame; cam_xy: the camera's place in it (each cell's range)."""
        self.t_frame = max(self.t_frame, t)               # the node also marks frames as they arrive (camera health)
        if self.res is None or pts is None or not len(pts):
            return
        i, j, ok = self.ij(pts[:, :2])
        i, j, h = i[ok], j[ok], pts[ok, 2]
        dist = (np.hypot(pts[ok, 0] - cam_xy[0], pts[ok, 1] - cam_xy[1]) if cam_xy is not None
                else np.zeros(len(h)))
        W = self.n.shape[1]
        cell = i * W + j
        order = np.lexsort((h, cell))
        cell, h, dist = cell[order], h[order], dist[order]
        starts = np.r_[0, np.nonzero(np.diff(cell))[0] + 1]
        counts = np.diff(np.r_[starts, len(cell)])
        keep = counts >= MIN_PTS
        starts, counts = starts[keep], counts[keep]
        ids = cell[starts]
        med = h[starts + (counts - 1) // 2]
        p80 = h[starts + ((counts - 1) * 9) // 10]          # the 90th percentile (field name kept: p80)
        lo = h[starts + (counts - 1) // 10]               # the 10th percentile: one flying pixel isn't a drop
        # points at the lidar's plane (heights over this frame's floor): the lidar would see this thing (lidar_clear)
        inband = np.add.reduceat((np.abs(h - self.scan_h) < LIDAR_BAND).astype(np.int32), starts) >= 2
        rng_ = dist[starts]
        ci, cj = ids // W, ids % W
        # the frame's floor against the map's datum: the smooth cells both see (module notes: datum)
        both = ((self.n[ci, cj] >= N_MIN) & (self.p80[ci, cj] - self.low[ci, cj] < SMOOTH) & (p80 - lo < SMOOTH)
                & (self.label[ci, cj] == 0))
        if both.sum() >= REG_MIN:
            diff = self.med[ci, cj][both] - med[both]
            z = float(np.median(diff))
            if np.mean(np.abs(diff - z) < REG_TOL) < REG_AGREE:
                self.n_unreg += 1
                return                                    # it overlaps the map without agreeing: not stored
            self.z = z
            self.n_reg += 1
        med, p80, lo = med + self.z, p80 + self.z, lo + self.z
        n0 = self.n[ci, cj]
        n0 = np.where((n0 > 0) & (np.abs(p80 - self.p80[ci, cj]) > CHANGE), np.minimum(n0, 1.0), n0)
        w = 1.0 / (n0 + 1.0)
        self.med[ci, cj] = (1 - w) * self.med[ci, cj] + w * med
        self.p80[ci, cj] = (1 - w) * self.p80[ci, cj] + w * p80
        self.low[ci, cj] = (1 - w) * self.low[ci, cj] + w * lo
        self.near[ci, cj] = (1 - w) * self.near[ci, cj] + w * rng_
        self.band[ci, cj] = (1 - w) * self.band[ci, cj] + w * inband
        self.lidar_free[ci, cj] = 0                       # the camera's look is the newer word
        cl0 = self.close[ci, cj]
        self.close[ci, cj] = np.where(cl0 > 0, np.minimum(cl0, rng_ + 1e-3), rng_ + 1e-3)
        self.n[ci, cj] = np.minimum(n0 + 1.0, N_MAX)
        self.t[ci, cj] = t
        moved = (self.label[ci, cj] != 0) & (np.abs(self.p80[ci, cj] - self.label_h[ci, cj]) > LABEL_CHANGE)
        self.label[ci[moved], cj[moved]] = 0

    def set_label(self, x: float, y: float, r: float, label: str) -> int:
        """An AI's or a person's word on the cells within r of (x, y): one of LABELS. The number of cells labelled.
        A label can always add caution (low, obstacle, drop); one that relaxes (floor, rug, step) applies only to
        cells under OBS_H and above any drop: no word can clear an obstacle or a drop the camera measures."""
        c = LABELS[label]
        i, j = self._disc(x, y, r)
        if c in (FLOOR, STEP):
            ok = (self.p80[i, j] - self.z < OBS_H) & (self.med[i, j] - self.z > -DROP_H)
            i, j = i[ok], j[ok]
        self.label[i, j] = c
        self.label_h[i, j] = self.p80[i, j]
        return len(i)

    def things(self, classes: np.ndarray, x: float, y: float, r: float = 2.0, max_size: float = 0.6,
               walls: np.ndarray | None = None) -> list:
        """The LOW and OBSTACLE regions within r of (x, y) that are no bigger than max_size across (a thing, not a wall
        or a sofa's edge), unlabelled, not within 15 cm of walls (the map's occupied cells, when given): dicts of x, y
        (their middle), size (m), top (m, over the floor), class."""
        if self.res is None:
            return []
        sel = ((classes == LOW) | (classes == OBSTACLE)) & (self.label == 0)
        if walls is not None and walls.shape == sel.shape:
            sel &= ~fv._dilate(walls, int(math.ceil(0.15 / self.res)))
        lab, nl = fv._label(sel)
        out = []
        for k in range(1, nl + 1):
            ii, jj = np.nonzero(lab == k)
            cx, cy = self.xy(ii, jj)
            mx, my = float(cx.mean()), float(cy.mean())
            size = max(float(np.ptp(cx)), float(np.ptp(cy))) + self.res
            if size > max_size or math.hypot(mx - x, my - y) > r:
                continue
            cls_ = int(np.max(classes[ii, jj]))
            out.append(dict(x=round(mx, 3), y=round(my, 3), size=round(size, 3),
                            top=round(float(self.p80[ii, jj].max()) - self.z, 3), cls=NAMES[cls_]))
        return out

    def forget(self, x: float, y: float, r: float):
        """Back to UNKNOWN within r of (x, y): the thing the arm just picked (re-seen when the camera looks again)."""
        i, j = self._disc(x, y, r)
        for k in self._FIELDS:
            getattr(self, k)[i, j] = 0

    def _disc(self, x, y, r):
        if self.res is None:
            return np.zeros(0, int), np.zeros(0, int)
        H, W = self.n.shape
        k = int(math.ceil(r / self.res)) + 1
        ci, cj = int(math.floor((y - self.origin[1]) / self.res)), int(math.floor((x - self.origin[0]) / self.res))
        i0, i1, j0, j1 = max(0, ci - k), min(H, ci + k + 1), max(0, cj - k), min(W, cj + k + 1)
        if i0 >= i1 or j0 >= j1:            # off the map (Dec 3: carried by hand, SLAM put the robot outside the grid)
            return np.zeros(0, int), np.zeros(0, int)
        ii, jj = np.mgrid[i0:i1, j0:j1]
        cx, cy = self.xy(ii, jj)
        near = np.hypot(cx - x, cy - y) < r
        return ii[near], jj[near]

    def classes(self, t: float, robot_xy=None) -> np.ndarray:
        """Each cell's class now (module notes). robot_xy: where the robot stands (map frame): within FOOTPRINT_CLEAR
        of it no obstacle or drop (module notes: footprint)."""
        H, W = self.n.shape
        c = np.full((H, W), UNKNOWN, np.int8)
        seen = self.n >= N_MIN
        c[seen] = FLOOR
        med, p80 = self.med - self.z, self.p80 - self.z   # against the robot's floor (module notes: datum)
        surf, level, flat = self.levels(seen, med)        # floors at other heights a walkable surface joins on
        if getattr(self, "_win", False):
            if self.level_hint is not None and self.level_hint.shape == level.shape:
                level = level | (self.level_hint & seen)  # classes_window: floors joined outside the window
        else:
            self.level_hint = level                       # for the windows until the next full pass
        deep = seen & (med <= -DROP_H) & ~level
        rel = p80 - self.base(seen & ~deep, level, med, p80)   # relief over the local floor: low things, obstacles
        if level.any():                                   # at a second floor's edge: against the higher one round it
            edge = fv._dilate(level, int(round(LEVEL_EDGE / self.res)))
            rel = np.where(edge, np.minimum(rel, p80 - self.base_hi(seen & ~deep, level, med, p80)), rel)
        # a level step (a rug) has no relief inside it: raised regions against the robot's own floor; a tilt error
        # at range at most makes a false step, which is drivable like the floor
        raised = seen & (p80 >= STEP_MIN) & (p80 < OBS_H)
        if raised.any():
            is_step = self._big(raised, STEP_AREA, STEP_LEN)
            c[raised & is_step] = STEP
            small = raised & ~is_step
            c[small & (rel >= LOW_H) & (rel < OBS_H) & (self.n >= LOW_N)] = LOW
        # the robot's own floor (flat) is never an obstacle, even beside a lower floor that pulls its relief up
        c[seen & (rel >= OBS_H) & (p80 < TOP) & (self.n >= OBS_N) & ~level & ~flat] = OBSTACLE
        if self.one_frame:                                # a tall thing near the camera, from one frame (module notes)
            c[(self.n >= 1.0) & (self.n < OBS_N) & (self.near <= ONE_RANGE) & (self.t >= t - ONE_TTL)
              & (rel >= ONE_H) & (p80 < TOP) & ~level & ~flat] = OBSTACLE
        c[level & (med >= STEP_MIN)] = STEP          # a raised floor up a ramp; a lower one stays FLOOR
        c[deep] = UNKNOWN                                 # a drop until shown otherwise: never known floor
        drop = deep & (self.n >= DROP_N) & (self.near <= DROP_RANGE)
        if drop.any():
            lab, nl = fv._label(drop)
            size = np.bincount(lab.ravel(), minlength=nl + 1)
            drop &= (size >= DROP_CELLS)[lab]
        k = int(DROP_SHADOW / self.res)
        unseen = ~seen
        if drop.any():                                    # confirmed only where its edge was seen from near
            gap = unseen & fv._dilate(drop, k)            # the hidden strip between the floor and the low one
            edge = surf & ~deep & fv._dilate(gap, 1) & (self.close > 0) & (self.close <= EDGE_SEE)
            near_edge = drop & fv._dilate(edge, k)
            if near_edge.any():
                lab, nl = fv._label(drop)
                drop &= np.r_[False, np.bincount(lab[near_edge], minlength=nl + 1)[1:] > 0][lab]
            else:
                drop[:] = False
        drop = self._grow(drop, unseen | deep, k)         # into the unseen shadow next to it
        c[drop] = DROP
        self.suspect = self._grow(deep & ~drop, unseen & ~drop, k)   # a suspected drop and its shadow: slow there
        # the robot drove over it after the camera last saw it there: gone (module notes: memory)
        c[(c == OBSTACLE) & (self.driven > self.t)] = FLOOR
        if self.obs_ttl > 0:                              # 0 (the robot's, Dec 3): kept until the camera sees it gone
            stale = (c == OBSTACLE) & (self.t < t - self.obs_ttl)
            c[stale] = UNKNOWN
        self.fade_val = self._fade(c, t)
        lab = self.label != 0
        c[lab] = self.label[lab]
        if robot_xy is not None:                          # the robot stands there: nothing can be (footprint)
            i, j = self._disc(robot_xy[0], robot_xy[1], FOOTPRINT_CLEAR)
            under = (c[i, j] == OBSTACLE) | (c[i, j] == DROP)
            c[i[under], j[under]] = FLOOR
        return c

    def _fade(self, c: np.ndarray, t: float) -> np.ndarray:
        """Obstacle regions away from the walls not seen for fade_time -> FADED in c (in place); their occupancy (99 at
        fade_time down to fade_cost at twice it; 0 elsewhere) is returned (module notes: memory)."""
        val = np.zeros(c.shape, np.int8)
        if self.fade_time <= 0:
            return val
        obs = c == OBSTACLE
        if not obs.any():
            return val
        lab, nl = fv._label(obs)
        idx = lab[obs]
        last = np.zeros(nl + 1)
        np.maximum.at(last, idx, self.t[obs])            # when each region was last seen (its newest cell)
        age = t - last
        old = age > self.fade_time
        if self.wall_band is not None and self.wall_band.shape == c.shape:
            walled = np.bincount(idx, weights=self.wall_band[obs], minlength=nl + 1) > 0
            old &= ~walled
        old[0] = False
        if not old.any():
            return val
        f = old[lab]
        c[f] = FADED
        k = np.clip((age - self.fade_time) / self.fade_time, 0.0, 1.0)
        v = np.round(99 - (99 - float(self.fade_cost)) * k).astype(np.int8)
        val[f] = v[lab[f]]
        return val

    def window(self, x: float, y: float, r: float):
        """A HeightMap over the cells within r (a square) of (x, y) whose arrays are views of this one's (writes go
        here), and its slice of this map; (None, None) off the map."""
        if self.res is None:
            return None, None
        H, W = self.n.shape
        k = int(math.ceil(r / self.res))
        ci, cj = int(math.floor((y - self.origin[1]) / self.res)), int(math.floor((x - self.origin[0]) / self.res))
        i0, i1, j0, j1 = max(0, ci - k), min(H, ci + k + 1), max(0, cj - k), min(W, cj + k + 1)
        if i1 - i0 < 3 or j1 - j0 < 3:
            return None, None
        sl = np.s_[i0:i1, j0:j1]
        sub = HeightMap.__new__(HeightMap)
        sub.__dict__.update(self.__dict__)
        sub.res, sub.origin = self.res, (self.origin[0] + j0 * self.res, self.origin[1] + i0 * self.res)
        for f in self._FIELDS:
            setattr(sub, f, getattr(self, f)[sl])
        sub.wall_band = self.wall_band[sl] if self.wall_band is not None else None
        sub.wall_near = self.wall_near[sl] if self.wall_near is not None else None
        sub.level_hint = self.level_hint[sl] if self.level_hint is not None else None
        sub._bands, sub._win = (None, []), True
        return sub, sl

    def classes_window(self, t: float, prev: np.ndarray, robot_xy, r: float, margin: float = 1.0) -> np.ndarray:
        """classes() for the cells round the robot only (within r), written into a copy of prev (the last full
        classes()) inside r - margin (the window's edge sees fewer neighbours: its filters differ there). Floors joined
        to the robot's outside the window come from the last full pass (level_hint). The far cells can't have changed:
        the camera reaches 2.5 m, the lidar's clearing as far (module notes: faster reaction)."""
        out = prev.copy()
        sub, sl = self.window(robot_xy[0], robot_xy[1], r)
        inner, isl = self.window(robot_xy[0], robot_xy[1], max(r - margin, self.res))
        if sub is None or inner is None:
            return out
        c = sub.classes(t, robot_xy)
        di, dj = isl[0].start - sl[0].start, isl[1].start - sl[1].start
        hi, wi = isl[0].stop - isl[0].start, isl[1].stop - isl[1].start
        out[isl] = c[di:di + hi, dj:dj + wi]
        if self.suspect.shape == self.n.shape:
            self.suspect[isl] = sub.suspect[di:di + hi, dj:dj + wi]
        if self.fade_val.shape == self.n.shape:
            self.fade_val[isl] = sub.fade_val[di:di + hi, dj:dj + wi]
        return out

    @staticmethod
    def _grow(mask: np.ndarray, into: np.ndarray, steps: int) -> np.ndarray:
        """mask grown cell by cell into the cells of into, at most steps."""
        mask = mask.copy()
        if mask.any():
            for _ in range(steps):
                grown = fv._dilate(mask, 1) & into & ~mask
                if not grown.any():
                    break
                mask |= grown
        return mask

    def _big(self, mask: np.ndarray, area: float, length: float) -> np.ndarray:
        """The cells of mask in regions at least area big or length long (their bounding box's longer side)."""
        lab, nl = fv._label(mask)
        if not nl:
            return np.zeros_like(mask)
        a = np.bincount(lab.ravel(), minlength=nl + 1)[1:] * self.res ** 2
        ii, jj = np.nonzero(lab)
        ll = lab[ii, jj]
        ext = np.zeros(nl)
        for v in (ii, jj):
            lo = np.full(nl, np.iinfo(np.int64).max)
            hi = np.full(nl, np.iinfo(np.int64).min)
            np.minimum.at(lo, ll - 1, v)
            np.maximum.at(hi, ll - 1, v)
            ext = np.maximum(ext, (hi - lo + 1) * self.res)
        return np.r_[False, (a >= area) | (ext >= length)][lab]

    def levels(self, seen: np.ndarray, med: np.ndarray | None = None):
        """(surf, level, flat): surf the seen cells whose points lie on a surface (span under SMOOTH); level the big
        regions (LEVEL_AREA / LEVEL_LEN) of surface off the robot's level (OBS_H or more up or down) that a chain of
        surface cells, neighbours under JUMP apart, joins to the robot's level: a floor up or down a ramp; flat the
        surface cells at the robot's level on that chain."""
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        surf = seen & (self.p80 - self.low < SMOOTH)
        H, W = surf.shape
        med = self.med - self.z if med is None else med       # against the robot's floor
        idx = np.arange(H * W).reshape(H, W)
        wk = self.walked if self.walked.shape == surf.shape else np.zeros_like(surf)
        on = surf | wk                                        # the robot's trail joins whatever it crossed
        # any height between two walked cells (the robot drove it); from the trail into the rest, as for surfaces
        eh = on[:, :-1] & on[:, 1:] & ((np.abs(med[:, :-1] - med[:, 1:]) < JUMP) | (wk[:, :-1] & wk[:, 1:]))
        ev = on[:-1, :] & on[1:, :] & ((np.abs(med[:-1, :] - med[1:, :]) < JUMP) | (wk[:-1, :] & wk[1:, :]))
        r = np.r_[idx[:, :-1][eh], idx[:-1, :][ev]]
        q = np.r_[idx[:, 1:][eh], idx[1:, :][ev]]
        _, lab = connected_components(coo_matrix((np.ones(len(r), np.int8), (r, q)), shape=(H * W, H * W)),
                                      directed=False)
        lab = lab.reshape(H, W)
        home = surf & (np.abs(med) < OBS_H / 2)          # the robot's own level (heights are against its floor)
        joined = set(np.unique(lab[home]).tolist())
        if self.trust_edges and self.edges and self.res is not None:
            # a trusted drawn edge joins every surface that reaches its band (module notes); twice, for chains
            groups = [set(np.unique(lab[surf & b]).tolist()) for b in self.edge_bands()]
            for _ in range(2):
                for g in groups:
                    if g & joined:
                        joined |= g
        walk = surf & np.isin(lab, np.fromiter(joined, int, len(joined)))
        off = walk & (np.abs(med) >= OBS_H)
        return surf, (off & self._big(off, LEVEL_AREA, LEVEL_LEN)) if off.any() else off, home

    def base(self, seen: np.ndarray, level: np.ndarray | None = None, med: np.ndarray | None = None,
             p80: np.ndarray | None = None) -> np.ndarray:
        """The local floor level round each cell: the mean median height of the seen cells within ~BASE_R that aren't
        raised much themselves, or are a floor up a ramp (level; a box-filter mean; 0 where none)."""
        from scipy.ndimage import uniform_filter
        med = self.med - self.z if med is None else med       # against the robot's floor
        p80 = self.p80 - self.z if p80 is None else p80
        floorish = seen & (p80 < OBS_H)
        if level is not None:
            floorish |= level
        k = 2 * int(round(BASE_R / self.res)) + 1
        num = uniform_filter(np.where(floorish, med, 0.0).astype(np.float64), k, mode="constant")
        den = uniform_filter(floorish.astype(np.float64), k, mode="constant")
        return np.where(den > 1e-6, num / np.maximum(den, 1e-6), 0.0).astype(np.float32)

    def base_hi(self, seen: np.ndarray, level: np.ndarray, med: np.ndarray, p80: np.ndarray) -> np.ndarray:
        """The highest floor round each cell (within ~BASE_R; -inf where none). Next to a floor up or down a ramp
        base()'s mean mixes the two, and a raised floor's edge cell that isn't a smooth surface (the ramp's top, a
        cell half on each) stood ~34 mm over it: an obstacle. Inflated, a few of those closed the hallway's doorway
        with the robot on its ramp (Nov 25, world:=home, hm14). A thing on the lower floor still stands OBS_H over
        both floors only if taller than the step; that holds for the robot's real obstacles (est)."""
        from scipy.ndimage import maximum_filter
        floorish = seen & ((p80 < OBS_H) | level)
        k = 2 * int(round(BASE_R / self.res)) + 1
        return maximum_filter(np.where(floorish, med, -np.inf).astype(np.float64), size=k, mode="constant",
                              cval=-np.inf).astype(np.float32)

    def occupancy(self, classes: np.ndarray, fade_val: np.ndarray | None = None) -> np.ndarray:
        """nav_msgs/OccupancyGrid data for Nav2: 100 where an obstacle or a drop is, a faded mark's cost (fade_val, the
        last classes()'s by default: under 100, so the planner may cross it; Nav2's StaticLayer needs
        trinary_costmap false to keep it), -1 elsewhere (row-major). Obstacles within wall_skip of the lidar map's walls
        and those within wall_keep seen only from farther than wall_trust are left out (by_walls), and the rest grow by obs_grow;
        drops are never left out."""
        fv_ = self.fade_val if fade_val is None else fade_val
        obs = classes == OBSTACLE
        skip = self.by_walls(classes)
        if skip is not None:
            obs = obs & ~skip                             # (before growing: a far-seen wall foot doesn't grow either)
        k = int(round(self.obs_grow / self.res)) if self.res else 0
        if k > 0 and obs.any():
            obs = fv._dilate(obs, k)
        if self.wall_near is not None and self.wall_near.shape == classes.shape:
            obs = obs & ~self.wall_near
        out = np.where(obs | (classes == DROP), 100, -1).astype(np.int8)
        if fv_.shape == classes.shape:
            f = classes == FADED
            out[f] = np.maximum(fv_[f], 1)
        return out.ravel()

    def by_walls(self, classes: np.ndarray) -> np.ndarray | None:
        """The obstacle cells the lidar's walls account for (set_walls): within wall_skip of them, or within wall_keep
        and seen only from farther than wall_trust (the wall's foot smeared by depth error); None without walls."""
        skip = None
        if self.wall_near is not None and self.wall_near.shape == classes.shape:
            skip = self.wall_near.copy()
        if self.wall_band is not None and self.wall_band.shape == classes.shape and self.wall_trust > 0:
            far = self.wall_band & (self.near > self.wall_trust)
            skip = far if skip is None else skip | far
        return skip

    def speed_limit(self, classes: np.ndarray, t: float, x: float, y: float, heading: float,
                    v_max: float) -> tuple:
        """(m/s, why) for the robot at (x, y) going toward heading (rad, map frame): module notes."""
        if t - self.t_frame > 1.0:
            return min(V_BLIND, v_max), "camera silent"
        if self.res is None:
            return min(V_BLIND, v_max), "no map"
        c, s = math.cos(heading), math.sin(heading)
        half = ROBOT_RADIUS + 0.05
        H, W = classes.shape
        k = int(math.ceil((LOOK + half) / self.res)) + 1
        ci, cj = int(math.floor((y - self.origin[1]) / self.res)), int(math.floor((x - self.origin[0]) / self.res))
        i0, i1, j0, j1 = max(0, ci - k), min(H, ci + k + 1), max(0, cj - k), min(W, cj + k + 1)
        if i0 >= i1 or j0 >= j1:                          # off the map: nothing the camera saw is near
            return (min(self.v_min, v_max), "off the map") if self.floor_limit else (v_max, "clear")
        ii, jj = np.mgrid[i0:i1, j0:j1]
        cx, cy = self.xy(ii, jj)
        along = (cx - x) * c + (cy - y) * s
        across = -(cx - x) * s + (cy - y) * c
        cl = classes[ii, jj]
        path = (along > ROBOT_RADIUS) & (along < LOOK) & (np.abs(across) < half)
        v, why = v_max, "clear"
        unk = path & (cl == UNKNOWN) & self.floor_limit
        if unk.any():
            d = max(float(along[unk].min()) - ROBOT_RADIUS - 0.10, 0.0)
            vu = max(stop_speed(d, self.brake, self.latency), self.v_min)
            if vu < v:
                v, why = vu, f"unknown floor {d:.2f} m ahead"
        # a LOW thing: brake to V_LOW before reaching it (as for unknown floor), on the path or within LOW_SIDE beside
        # it once near. Nov 26 (world:=course): a flat V_LOW for any LOW cell 2.5 m ahead and 0.59 m either side held
        # Go To at 0.40 m/s down a 1.2 m hall (cells at the walls' feet, floor noise over LOW_H) under a 2.0 cap
        low = self.floor_limit & (cl == LOW) & (along > 0) & (along < LOOK) & (
            (np.abs(across) < half) | ((np.abs(across) < half + LOW_SIDE) & (along < ROBOT_RADIUS + LOW_SIDE_NEAR)))
        if low.any():
            d = max(float(along[low].min()) - ROBOT_RADIUS - 0.10, 0.0)
            vl = max(stop_speed(d, self.brake, self.latency), V_LOW)
            if vl < v:
                v, why = vl, f"a low thing {d:.2f} m ahead"
        # Dec 4 (faster reaction): an obstacle on the way ahead (the planner hasn't gone round it yet: its grid, the
        # costmap and the plan each take their time) brakes the robot to stop short of it; a faded mark to v_min, so the
        # camera looks again before the robot gets there (module notes: memory). Not limited by floor_limit. Not for the
        # marks by the lidar's walls (wall_skip: Nav2's grid leaves them out too): heading at a wall before a turn, its
        # face's marks braked every leg to ~0.6 m/s (Dec 4, sim)
        obs = path & (cl == OBSTACLE)
        skip = self.by_walls(classes)
        if skip is not None:
            obs &= ~skip[ii, jj]
        if obs.any():
            d = max(float(along[obs].min()) - ROBOT_RADIUS - 0.10, 0.0)
            vo = max(stop_speed(d, self.brake, self.latency), V_STOP)
            if vo < v:
                v, why = vo, f"an obstacle {d:.2f} m ahead"
        fad = path & (cl == FADED)
        if fad.any():
            d = max(float(along[fad].min()) - ROBOT_RADIUS - 0.10, 0.0)
            vf = max(stop_speed(d, self.brake, self.latency), self.v_min)
            if vf < v:
                v, why = vf, f"an old mark {d:.2f} m ahead (looking again)"
        if self.suspect.shape == classes.shape:
            sus = (along > 0) & (along < ROBOT_RADIUS + EDGE_LOOK) & (np.abs(across) < half) & self.suspect[ii, jj]
            if self.trust_edges and self.edges and sus.any():
                sus[sus] = ~self.near_edge(cx[sus], cy[sus])
            if sus.any() and V_EDGE < v:
                v, why = V_EDGE, "a suspected drop ahead (a step or a ramp)"
        return min(v, v_max), why


class Catalog:
    """Things the height map found that an AI (or a person) can name: id, place (map frame), size, height, the
    class the map gave it, the label given, a note. A thing found again within MATCH of a known one is the same."""

    MATCH = 0.2

    def __init__(self, items: list | None = None):
        self.items = list(items or [])
        self.next_id = 1 + max((it["id"] for it in self.items), default=0)

    def add(self, thing: dict, t: float) -> dict | None:
        """A sighting: the new entry, or None (known: its last sighting updated)."""
        for it in self.items:
            if math.hypot(it["x"] - thing["x"], it["y"] - thing["y"]) < self.MATCH:
                it["t_last"] = round(t, 1)
                return None
        it = dict(thing, id=self.next_id, label=None, note="", t_first=round(t, 1), t_last=round(t, 1))
        self.next_id += 1
        self.items.append(it)
        return it

    def unlabelled(self) -> list:
        return [it for it in self.items if it["label"] is None]

    def label(self, id_: int, label: str, note: str = "") -> dict | None:
        if label not in LABELS:
            raise ValueError(f"label: one of {', '.join(LABELS)}")
        for it in self.items:
            if it["id"] == int(id_):
                it["label"], it["note"] = label, str(note)[:200]
                return it
        return None
