// @ts-check
/* The arm's reach on the floor in the Arm page's 3D view (Dec 14, Fernando: "show arm workspace or reach on the 3d
   model close to where we think the floor would be. Some sort of blue translucent volume that if we know our object
   is there we can actually pick up without driving. And also combine it with what the realsense can actually see. So
   we have a Boolean of arm reach + realsense depth fov").

   The reach: omni_arm reach_map.py (the pick's own test, a 3 cm cube on the floor, the stowed arm, the base still),
   rows across the robot, runs of x; in the arm's model (model.reach, null when not made or stale). The view: each 1 cm
   cell's cube top inside the depth camera's picture and nearer than its minimum range, from the live scene's
   calibrated camera (K, T_base_cam) or else the arm config's. Blue slab (floor to the cube's height): both, so a thing
   there can be picked without driving. Dashed outline: the arm reaches, the camera doesn't see. Drawn on ArmView's
   floor layer, under the arm; ArmView calls drawReach. */

const CELL = 0.01;               // m along x
const MAX_RANGE = 3.0;           // m: the depth's useful range (est)
const BLUE = "68, 138, 255";     // theme.css --blue

/** The depth camera: base_link <- optical (4 x 4), K, picture size, nearest depth. The live scene's when there is one
 *  (calibrated), else the arm config's (a MuJoCo camera: looks along -z, y up). @param {any} reach @param {any} sc */
export function reachCamera(reach, sc) {
  const minZ = reach?.camera?.min_z ?? 0.11;
  if (sc?.K && sc?.T_base_cam && sc.w && sc.h) return { T: sc.T_base_cam, K: sc.K, w: sc.w, h: sc.h, minZ };
  const c = reach?.camera;
  if (!c?.R || !c?.pos) return null;
  const R = c.R, p = c.pos;
  const T = [0, 1, 2].map((i) => [R[i][0], -R[i][1], -R[i][2], p[i]]);
  const f = c.height / 2 / Math.tan((c.fovy_deg * Math.PI) / 360);
  return { T, K: [f, f, c.width / 2, c.height / 2], w: c.width, h: c.height, minZ };
}

/** Whether the camera sees a base_link point. @param {any} cam @param {number[]} p */
export function seen(cam, p) {
  const T = cam.T, d = [p[0] - T[0][3], p[1] - T[1][3], p[2] - T[2][3]];
  const x = T[0][0] * d[0] + T[1][0] * d[1] + T[2][0] * d[2];
  const y = T[0][1] * d[0] + T[1][1] * d[1] + T[2][1] * d[2];
  const z = T[0][2] * d[0] + T[1][2] * d[1] + T[2][2] * d[2];
  if (z < cam.minZ || z > MAX_RANGE) return false;
  const [fx, fy, cx, cy] = cam.K, u = (fx * x) / z + cx, v = (fy * y) / z + cy;
  return u >= 0 && u <= cam.w && v >= 0 && v <= cam.h;
}

/** The reach's cells: rows of {y, cells: [{x, see}]}, and the floor's height at a point (the scene's measured plane,
 *  else fz). @param {any} reach @param {any} sc @param {number} fz */
export function reachCells(reach, sc, fz) {
  const cam = reachCamera(reach, sc);
  const pl = sc?.plane;
  const floorZ = (/** @type {number} */ x, /** @type {number} */ y) =>
    pl && Math.abs(pl[2]) > 0.5 ? -(pl[0] * x + pl[1] * y + pl[3]) / pl[2] : fz;
  const size = reach.size ?? 0.03;
  return {
    floorZ, size, step: reach.y_step ?? 0.02,
    rows: (reach.rows || []).map((/** @type {any} */ r) => {
      const cells = [];
      for (const [a, b] of r.x) {
        for (let x = a; x <= b + 1e-9; x += CELL) {
          const xc = Math.min(x + CELL / 2, b);
          cells.push({ x, x1: Math.min(x + CELL, b + CELL / 2), see: !!cam && seen(cam, [xc, r.y, floorZ(xc, r.y) + size]) });
        }
      }
      return { y: r.y, cells };
    }),
  };
}

/** Draw the reach on the floor layer. P: ArmView's projection (base_link -> screen px). @param {CanvasRenderingContext2D}
 *  ctx @param {(p: number[]) => number[]} P @param {any} reach @param {any} sc @param {number} fz */
export function drawReach(ctx, P, reach, sc, fz) {
  if (!reach?.rows?.length) return;
  const { floorZ, size, step, rows } = reachCells(reach, sc, fz);
  const h = 0.05;                                               // m: the slab's height (a small thing on the floor)
  const quad = (/** @type {number} */ x0, /** @type {number} */ x1, /** @type {number} */ y0,
    /** @type {number} */ y1, /** @type {number} */ dz) => {
    const pts = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]].map(([x, y]) => P([x, y, floorZ(x, y) + dz]));
    ctx.beginPath();
    pts.forEach((s, i) => (i ? ctx.lineTo(s[0], s[1]) : ctx.moveTo(s[0], s[1])));
    ctx.closePath();
  };
  ctx.save();
  // the slab where both hold: its floor, then its top
  for (const [dz, a] of [[0.001, 0.3], [h, 0.12]]) {
    ctx.fillStyle = `rgba(${BLUE}, ${a})`;
    for (const r of rows) for (const c of r.cells) if (c.see) { quad(c.x, c.x1, r.y - step / 2, r.y + step / 2, dz); ctx.fill(); }
  }
  // the edges: each row's runs of seen cells (solid blue, floor and top joined at their ends) and of reach only
  // (dashed, on the floor)
  ctx.lineWidth = 1.2;
  for (const r of rows) {
    const y0 = r.y - step / 2, y1 = r.y + step / 2;
    let i = 0;
    while (i < r.cells.length) {
      const see = r.cells[i].see;
      let j = i;
      while (j + 1 < r.cells.length && r.cells[j + 1].see === see && Math.abs(r.cells[j + 1].x - r.cells[j].x1) < 1e-6) j++;
      const xa = r.cells[i].x, xb = r.cells[j].x1;
      if (see) {
        ctx.strokeStyle = `rgba(${BLUE}, 0.85)`; ctx.setLineDash([]);
        for (const x of [xa, xb]) {
          const s0 = P([x, y0, floorZ(x, y0) + h]), s1 = P([x, y1, floorZ(x, y1) + h]);
          ctx.beginPath(); ctx.moveTo(s0[0], s0[1]); ctx.lineTo(s1[0], s1[1]); ctx.stroke();
          const f = P([x, r.y, floorZ(x, r.y)]), t = P([x, r.y, floorZ(x, r.y) + h]);
          ctx.beginPath(); ctx.moveTo(f[0], f[1]); ctx.lineTo(t[0], t[1]); ctx.stroke();
        }
      } else {
        ctx.strokeStyle = `rgba(${BLUE}, 0.55)`; ctx.setLineDash([4, 3]);
        quad(xa, xb, y0, y1, 0.001); ctx.stroke();
      }
      i = j + 1;
    }
  }
  ctx.restore();
}

/** How much floor each holds (m²): for the page's words. @param {any} reach @param {any} sc @param {number} fz */
export function reachArea(reach, sc, fz) {
  if (!reach?.rows?.length) return null;
  const { step, rows } = reachCells(reach, sc, fz);
  let both = 0, all = 0;
  for (const r of rows) for (const c of r.cells) { const a = (c.x1 - c.x) * step; all += a; if (c.see) both += a; }
  return { both, all };
}
