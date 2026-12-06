// @ts-check
/* The arm in 3D for the Arm page: the SO-101 drawn from arm_node's model (omni_arm manual.py model(): the chain, every
   link's capsule, the robot's keep-out volumes), the robot's measured joints, and a planned path's ghost. Drawing only:
   forward kinematics here only places the capsules on screen; every reach, plan and collision decision is arm_node's.

   An orthographic view orbiting the arm's mount: drag turns it, the wheel zooms, a double click resets. In an
   orthographic view a capsule's outline is exactly a thick line with round ends, so each link is one stroke, drawn far
   to near. */
import { html, useEffect, useRef } from "../vendor/htm-preact-standalone.mjs";

/** @typedef {number[]} M4  row-major 4 x 4 */

/** @param {number[]} q w x y z  @returns {M4} */
function quatM(q) {
  let [w, x, y, z] = q;
  const n = Math.hypot(w, x, y, z) || 1;
  w /= n; x /= n; y /= n; z /= n;
  return [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0,
    2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0,
    2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0,
    0, 0, 0, 1];
}

/** @param {number[]} a unit axis @param {number} t rad @returns {M4} */
function axisM(a, t) {
  const [x, y, z] = a, c = Math.cos(t), s = Math.sin(t), C = 1 - c;
  return [c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0,
    y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0,
    z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0,
    0, 0, 0, 1];
}

/** @param {number[]} p @returns {M4} */
const trans = (p) => [1, 0, 0, p[0], 0, 1, 0, p[1], 0, 0, 1, p[2], 0, 0, 0, 1];

/** @param {M4} A @param {M4} B @returns {M4} */
function mul(A, B) {
  const C = new Array(16).fill(0);
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) {
    let s = 0;
    for (let k = 0; k < 4; k++) s += A[4 * i + k] * B[4 * k + j];
    C[4 * i + j] = s;
  }
  return C;
}

/** @param {M4} T @param {number[]} p @returns {number[]} */
const apply = (T, p) => [T[0] * p[0] + T[1] * p[1] + T[2] * p[2] + T[3],
  T[4] * p[0] + T[5] * p[1] + T[6] * p[2] + T[7], T[8] * p[0] + T[9] * p[1] + T[10] * p[2] + T[11]];

/** Every body's pose in base_link (and "tool", "arm_jaw") at joints q (rad, 6), as kinematics.py's fk().
 *  @param {any} model @param {number[]} q @returns {Record<string, M4>} */
export function fk(model, q) {
  /** @type {Record<string, M4>} */
  const out = {};
  let T = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  let k = 0;
  for (const b of model.chain) {
    T = mul(T, mul(trans(b.pos), quatM(b.quat)));
    if (b.axis) {
      const jp = b.jpos || [0, 0, 0];
      T = mul(T, mul(trans(jp), mul(axisM(b.axis, q[k] || 0), trans([-jp[0], -jp[1], -jp[2]]))));
      k++;
    }
    out[b.body] = T;
  }
  const g = out.arm_gripper;
  out.tool = mul(g, mul(trans(model.tool.pos), quatM(model.tool.quat)));
  out.arm_jaw = mul(g, mul(mul(trans(model.jaw.pos), quatM(model.jaw.quat)), axisM(model.jaw.axis, q[5] || 0)));
  return out;
}

/** Joints along a planned path at time t from its start (quintic segments, or straight ones for a line).
 *  @param {any} pv preview @param {number} t @returns {number[]} */
export function samplePath(pv, t) {
  const T = pv.times, W = pv.waypoints;
  if (t >= T[T.length - 1]) return W[W.length - 1];
  let k = 0;
  while (k < T.length - 2 && T[k + 1] <= t) k++;
  let s = Math.max(0, Math.min(1, (t - T[k]) / Math.max(1e-6, T[k + 1] - T[k])));
  if (!pv.linear) s = s * s * s * (10 + s * (-15 + 6 * s));
  return W[k].map((/** @type {number} */ v, /** @type {number} */ i) => v + s * (W[k + 1][i] - v));
}

/** @param {string} v */
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();

/** The view.
 *  @param {{model: any, q: number[] | null, ghost?: number[] | null, target?: number[] | null, bad?: boolean,
 *           trail?: number[][] | null}} p
 *  q: the arm as measured (rad); ghost: a pose moving along the preview; target: the preview's end; bad: the target is
 *  refused (drawn red); trail: the tool point along the path (base_link m). */
export function ArmView({ model, q, ghost = null, target = null, bad = false, trail = null }) {
  const ref = useRef(/** @type {HTMLCanvasElement | null} */ (null));
  const view = useRef({ yaw: -2.3, pitch: 0.45, zoom: 1.0, drag: /** @type {any} */ (null) });
  const props = useRef({ model, q, ghost, target, bad, trail });
  props.current = { model, q, ghost, target, bad, trail };
  const draw = useRef(() => {});

  draw.current = () => {
    const cv = ref.current;
    const { model: m, q: qq, ghost: gh, target: tg, bad: bd, trail: tr } = props.current;
    if (!cv || !m) return;
    const dpr = window.devicePixelRatio || 1;
    const w = cv.clientWidth, h = cv.clientHeight;
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
      cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    }
    const ctx = /** @type {CanvasRenderingContext2D} */ (cv.getContext("2d"));
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = css("--map-bg") || "#111";
    ctx.fillRect(0, 0, w, h);
    const v = view.current;
    const c = [0.12, 0, 0.26];                                  // orbit centre: over the arm's mount
    const cy = Math.cos(v.yaw), sy = Math.sin(v.yaw), cp = Math.cos(v.pitch), sp = Math.sin(v.pitch);
    const scale = Math.min(w, h) * 1.15 * v.zoom;               // px per m
    /** screen x, y and nearness (larger = nearer) of a base_link point. The camera looks along (cos yaw, sin yaw)
     *  tipped down by pitch: right = look x up, screen up = sin(pitch) * level look + cos(pitch) * z. */
    const P = (/** @type {number[]} */ p) => {
      const x = p[0] - c[0], y = p[1] - c[1], z = p[2] - c[2];
      const rx = sy * x - cy * y;                               // right
      const fwd = cy * x + sy * y;                              // away from the viewer, level
      const up = sp * fwd + cp * z;
      const near = -(cp * fwd - sp * z);
      return [w / 2 + scale * rx, h * 0.55 - scale * up, near];
    };
    const line = (/** @type {number[][]} */ pts, /** @type {string} */ col, lw = 1, dash = /** @type {number[]} */ ([])) => {
      ctx.strokeStyle = col; ctx.lineWidth = lw; ctx.setLineDash(dash);
      ctx.beginPath();
      pts.forEach((p, i) => { const s = P(p); if (i) ctx.lineTo(s[0], s[1]); else ctx.moveTo(s[0], s[1]); });
      ctx.stroke(); ctx.setLineDash([]);
    };
    // the floor (or the bench's table top: arm_node's floor_z) as a 10 cm grid, and the robot's axes on the floor
    const grid = css("--map-grid") || "#333";
    const fl = (m.keep_out || []).find((/** @type {any} */ k) => k.kind === "floor");
    const fz = fl ? Math.max(0, fl.z - 0.002) : 0;
    for (let g = -0.5; g <= 0.5001; g += 0.1) {
      line([[g, -0.5, fz], [g, 0.5, fz]], grid);
      line([[-0.5, g, fz], [0.5, g, fz]], grid);
    }
    line([[0, 0, 0], [0.15, 0, 0]], css("--red") || "red", 2);
    line([[0, 0, 0], [0, 0.15, 0]], css("--green") || "green", 2);
    // the robot's keep-outs
    const ko = css("--dim") || "#777";
    const circle = (/** @type {number} */ r, /** @type {number} */ z, x0 = -Infinity, x1 = Infinity) => {
      const pts = [];
      for (let i = 0; i <= 64; i++) {
        const a = (2 * Math.PI * i) / 64, x = r * Math.cos(a);
        if (x >= x0 && x <= x1) pts.push([x, r * Math.sin(a), z]); else if (pts.length) { line(pts, ko); pts.length = 0; }
      }
      if (pts.length > 1) line(pts, ko);
    };
    for (const k of m.keep_out || []) {
      if (k.kind === "box") {
        const [a, b] = [k.min, k.max];
        const X = [a[0], b[0]], Y = [a[1], b[1]], Z = [a[2], b[2]];
        for (const y of Y) for (const z of Z) line([[X[0], y, z], [X[1], y, z]], ko);
        for (const x of X) for (const z of Z) line([[x, Y[0], z], [x, Y[1], z]], ko);
        for (const x of X) for (const y of Y) line([[x, y, Z[0]], [x, y, Z[1]]], ko);
      } else if (k.kind === "cylinder") {
        circle(k.r, k.z1, k.x_min ?? -Infinity, k.x_max ?? Infinity);
      } else if (k.kind === "ring") {
        circle(k.r0, k.z1); circle(k.r1, k.z1);
      }
    }
    // the arms: capsules, far to near
    /** @type {{d: number, draw: () => void}[]} */
    const items = [];
    const arm = (/** @type {number[]} */ joints, /** @type {string} */ col, /** @type {number} */ alpha) => {
      const T = fk(m, joints);
      for (const cap of m.capsules) {
        const B = cap.body === "arm_jaw" ? T.arm_jaw : T[cap.body];
        if (!B) continue;
        const a = apply(B, cap.a), b = apply(B, cap.b);
        const sa = P(a), sb = P(b);
        items.push({ d: (sa[2] + sb[2]) / 2, draw: () => {
          ctx.globalAlpha = alpha; ctx.strokeStyle = col; ctx.lineCap = "round";
          ctx.lineWidth = Math.max(2, 2 * cap.r * scale);
          ctx.beginPath(); ctx.moveTo(sa[0], sa[1]); ctx.lineTo(sb[0] + 0.01, sb[1]); ctx.stroke();
          ctx.globalAlpha = 1;
        } });
      }
      return T;
    };
    if (tg) arm(tg, bd ? (css("--red") || "red") : (css("--blue") || "#4af"), 0.28);
    if (gh) arm(gh, css("--orange") || "orange", 0.55);
    let T = null;
    if (qq) T = arm(qq, css("--text") || "#ddd", 0.92);
    items.sort((x, y) => x.d - y.d).forEach((it) => it.draw());
    if (tr && tr.length > 1) line(tr, css("--orange") || "orange", 1.5, [4, 3]);
    if (T) {                                                    // the tool's frame: x along the fingers, z across
      const t = T.tool, o = apply(t, [0, 0, 0]);
      line([o, apply(t, [0.05, 0, 0])], css("--red") || "red", 2);
      line([o, apply(t, [0, 0, 0.03])], css("--blue") || "#4af", 2);
    }
    ctx.fillStyle = css("--dim") || "#888";
    ctx.font = "11px " + (css("--sans") || "sans-serif");
    ctx.fillText("drag to turn · wheel to zoom · double click resets · red x forward, green y left", 8, h - 8);
  };

  useEffect(() => { draw.current(); });
  useEffect(() => {
    const cv = ref.current;
    if (!cv) return;
    const v = view.current;
    const down = (/** @type {PointerEvent} */ e) => { v.drag = { x: e.clientX, y: e.clientY, yaw: v.yaw, pitch: v.pitch }; cv.setPointerCapture(e.pointerId); };
    const move = (/** @type {PointerEvent} */ e) => {
      if (!v.drag) return;
      v.yaw = v.drag.yaw - (e.clientX - v.drag.x) * 0.01;
      v.pitch = Math.max(-0.2, Math.min(1.5, v.drag.pitch + (e.clientY - v.drag.y) * 0.01));
      draw.current();
    };
    const up = () => { v.drag = null; };
    const wheel = (/** @type {WheelEvent} */ e) => { e.preventDefault(); v.zoom = Math.max(0.4, Math.min(5, v.zoom * Math.exp(-e.deltaY * 0.001))); draw.current(); };
    const reset = () => { v.yaw = -2.3; v.pitch = 0.45; v.zoom = 1; draw.current(); };
    const resize = () => draw.current();
    cv.addEventListener("pointerdown", down); cv.addEventListener("pointermove", move);
    cv.addEventListener("pointerup", up); cv.addEventListener("wheel", wheel, { passive: false });
    cv.addEventListener("dblclick", reset); window.addEventListener("resize", resize);
    return () => {
      cv.removeEventListener("pointerdown", down); cv.removeEventListener("pointermove", move);
      cv.removeEventListener("pointerup", up); cv.removeEventListener("wheel", wheel);
      cv.removeEventListener("dblclick", reset); window.removeEventListener("resize", resize);
    };
  }, []);
  return html`<canvas ref=${ref} style="width: 100%; height: 440px; border-radius: 6px; touch-action: none; cursor: grab"></canvas>`;
}

/** The tool point (base_link m) along a preview, for its trail. @param {any} model @param {any} pv */
export function trailOf(model, pv) {
  const out = [];
  const T = pv.times, end = T[T.length - 1];
  const n = Math.max(2, Math.min(80, Math.ceil(end / 0.05)));
  for (let i = 0; i <= n; i++) out.push(apply(fk(model, samplePath(pv, (end * i) / n)).tool, [0, 0, 0]));
  return out;
}
