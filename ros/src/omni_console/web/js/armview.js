// @ts-check
/* The arm in 3D for the Arm page: the SO-101 drawn from arm_node's model (omni_arm manual.py model(): the chain, every
   link's capsule, the robot's keep-out volumes), the robot's measured joints, and a planned path's ghost. Drawing only:
   forward kinematics here only places the capsules on screen; every reach, plan and collision decision is arm_node's.

   An orthographic view orbiting the arm's mount: drag turns it, the wheel zooms, a double click resets. In an
   orthographic view a capsule's outline is exactly a thick line with round ends, so each link is one stroke, drawn far
   to near.

   Dec 5: the measured arm is drawn as the SO-101's real parts (cad/v17's official parts per body, decimated:
   models/so101.json, ros/tools/arm_web_mesh.py) with WebGL, between two 2D layers: under it the floor grid and the
   keep-outs, over it the path and the tool's axes. Without WebGL 2 or the file, the capsules.
   Dec 7: the preview's poses are the same parts, tinted and see-through over the arm (the end blue, red if refused;
   the pose playing orange); with onJog, a handle at the tool point (arrows along x, y, z, a ring for the floor's
   plane) that a drag moves. */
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

// -- the detailed model (models/so101.json), loaded once ---------------------------------------------------------
/** @type {Promise<any> | null} */
let meshDoc = null;
function loadMesh() {
  if (!meshDoc) {
    const b64 = (/** @type {string} */ s) => Uint8Array.from(atob(s), (c) => c.charCodeAt(0)).buffer;
    meshDoc = fetch("models/so101.json").then((r) => (r.ok ? r.json() : null)).then((d) => d && ({
      unit: d.unit_mm / 1000,
      groups: d.groups.map((/** @type {any} */ g) => ({ body: g.body, color: g.color,
        verts: new Int16Array(b64(g.verts)), faces: new Uint32Array(b64(g.faces)) })),
    })).catch(() => null);
  }
  return meshDoc;
}

const VS = `#version 300 es
in vec3 p;
uniform mat4 M;
uniform mat4 VP;
out vec3 w;
void main() { vec4 q = M * vec4(p, 1.0); w = q.xyz; gl_Position = VP * q; }`;
const FS = `#version 300 es
precision highp float;
in vec3 w;
uniform vec3 col;
uniform vec3 L1;
uniform vec3 L2;
uniform float a;
out vec4 o;
void main() {
  vec3 n = normalize(cross(dFdx(w), dFdy(w)));
  float k = 0.32 + 0.5 * abs(dot(n, L1)) + 0.25 * max(0.0, abs(dot(n, L2)));
  o = vec4(col * min(k, 1.05), a);
}`;

/** The WebGL layer: its program and each group's buffers. null where WebGL 2 is missing.
 *  @param {HTMLCanvasElement} cv @param {any} mesh */
function glSetup(cv, mesh) {
  const gl = cv.getContext("webgl2", { antialias: true, premultipliedAlpha: false, alpha: true });
  if (!gl) return null;
  const sh = (/** @type {number} */ type, /** @type {string} */ src) => {
    const s = /** @type {WebGLShader} */ (gl.createShader(type));
    gl.shaderSource(s, src); gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s) || "shader");
    return s;
  };
  const prog = /** @type {WebGLProgram} */ (gl.createProgram());
  gl.attachShader(prog, sh(gl.VERTEX_SHADER, VS)); gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, FS));
  gl.linkProgram(prog);
  if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) return null;
  const loc = gl.getAttribLocation(prog, "p");
  const groups = mesh.groups.map((/** @type {any} */ g) => {
    const vao = gl.createVertexArray();
    gl.bindVertexArray(vao);
    const vb = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vb); gl.bufferData(gl.ARRAY_BUFFER, g.verts, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 3, gl.SHORT, false, 0, 0);
    const ib = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ib); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, g.faces, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    return { body: g.body, color: g.color, vao, n: g.faces.length };
  });
  const u = (/** @type {string} */ n) => gl.getUniformLocation(prog, n);
  return { gl, prog, groups, unit: mesh.unit, M: u("M"), VP: u("VP"), col: u("col"), L1: u("L1"), L2: u("L2"),
    a: u("a") };
}

/** Row-major 4 x 4 -> column-major Float32Array (WebGL wants columns). @param {M4} A */
const cols = (A) => new Float32Array([A[0], A[4], A[8], A[12], A[1], A[5], A[9], A[13], A[2], A[6], A[10], A[14],
  A[3], A[7], A[11], A[15]]);

/** arm_node's scene (omni_arm arm_view.py scene()) decoded for drawing: the points (base_link m), their colours,
 *  valid / floor flags, on the camera's pixel grid. @param {any} s */
export function decodeScene(s) {
  const b = (/** @type {string} */ x) => Uint8Array.from(atob(x), (c) => c.charCodeAt(0));
  const raw = b(s.pts);
  const mm = new Int16Array(raw.buffer, raw.byteOffset, raw.byteLength / 2);
  const pts = new Float32Array(mm.length);
  for (let i = 0; i < mm.length; i++) pts[i] = mm[i] / 1000;
  return { ...s, pts, rgb: b(s.rgb), flags: b(s.flags) };
}

/** The scene's point under a camera pixel (u, v in the scene's w x h picture): its grid point, or the nearest valid
 *  one within 3 grid steps. @param {any} sc @param {number} u @param {number} v @returns {number} -1: none */
export function pointAtPixel(sc, u, v) {
  const r0 = Math.round(v / sc.stride), c0 = Math.round(u / sc.stride);
  for (let d = 0; d <= 3; d++) {
    let best = -1, bd = Infinity;
    for (let r = r0 - d; r <= r0 + d; r++) for (let c = c0 - d; c <= c0 + d; c++) {
      if (r < 0 || c < 0 || r >= sc.rows || c >= sc.cols) continue;
      const i = r * sc.cols + c;
      if (!(sc.flags[i] & 1)) continue;
      const e = (r - v / sc.stride) ** 2 + (c - u / sc.stride) ** 2;
      if (e < bd) { bd = e; best = i; }
    }
    if (best >= 0) return best;
  }
  return -1;
}

/** Which of the scene's objects a base_link point is on (its footprint grown 1 cm), or null.
 *  @param {any} sc @param {number[]} p */
export function objectAt(sc, p) {
  for (const o of sc?.objects || []) {
    const a = (o.yaw_deg * Math.PI) / 180, dx = p[0] - o.x, dy = p[1] - o.y;
    const al = dx * Math.cos(a) + dy * Math.sin(a), ac = -dx * Math.sin(a) + dy * Math.cos(a);
    if (Math.abs(al) <= o.size_mm[0] / 2000 + 0.01 && Math.abs(ac) <= o.size_mm[1] / 2000 + 0.01
        && p[2] <= o.size_mm[2] / 1000 + 0.02) return o;
  }
  return null;
}

const GIZ = 0.06;              // m: the handle's arrows
export const NUDGE_MAX = 0.10; // m: arm_node's longest straight nudge (manual.NUDGE_MAX); farther, a planned move

/** The view.
 *  @param {{model: any, q: number[] | null, ghost?: number[] | null, target?: number[] | null, bad?: boolean,
 *           trail?: number[][] | null, height?: string, scene?: any, floor?: boolean, marker?: number[] | null,
 *           onPick?: ((p: number[], i: number) => void) | null, onJog?: ((d: number[]) => void) | null}} p
 *  q: the arm as measured (rad); ghost: a pose moving along the preview; target: the preview's end; bad: the target is
 *  refused (drawn red); trail: the tool point along the path (base_link m). scene: decodeScene()'s (the depth's
 *  points, the find's objects as boxes); floor: draw its floor points too; marker: a picked point (base_link m);
 *  onPick: a click (not a drag) on a point of the scene: the point and its index. onJog: the tool point's handle
 *  is shown and draggable (an arrow: along that axis; the ring: across the floor's plane); let go, the move (dx, dy,
 *  dz m, base_link), whole millimetres. */
export function ArmView({ model, q, ghost = null, target = null, bad = false, trail = null, height = "440px",
  scene = null, floor = true, marker = null, onPick = null, onJog = null }) {
  const ref = useRef(/** @type {HTMLCanvasElement | null} */ (null));       // the top layer: the overlay, the mouse
  const bgRef = useRef(/** @type {HTMLCanvasElement | null} */ (null));     // the floor grid and the keep-outs
  const glRef = useRef(/** @type {HTMLCanvasElement | null} */ (null));     // the detailed arm
  const glr = useRef(/** @type {any} */ (null));
  const view = useRef({ yaw: -2.3, pitch: 0.45, zoom: 1.0, drag: /** @type {any} */ (null), jog: /** @type {any} */ (null) });
  const props = useRef({ model, q, ghost, target, bad, trail, scene, floor, marker, onPick, onJog });
  props.current = { model, q, ghost, target, bad, trail, scene, floor, marker, onPick, onJog };
  const giz = useRef(/** @type {any} */ (null));             // the handle as last drawn (screen points, axes)
  const proj = useRef(/** @type {{sx: Float32Array, sy: Float32Array, near: Float32Array} | null} */ (null));
  const draw = useRef(() => {});

  draw.current = () => {
    const cv = ref.current, bg = bgRef.current;
    const { model: m, q: qq, ghost: gh, target: tg, bad: bd, trail: tr, scene: sc, floor: showFloor,
      marker: mk } = props.current;
    if (!cv || !bg || !m) return;
    const dpr = window.devicePixelRatio || 1;
    const w = cv.clientWidth, h = cv.clientHeight;
    for (const c of [cv, bg, glRef.current]) {
      if (c && (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr))) {
        c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
      }
    }
    const bctx = /** @type {CanvasRenderingContext2D} */ (bg.getContext("2d"));
    bctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    bctx.fillStyle = css("--map-bg") || "#111";
    bctx.fillRect(0, 0, w, h);
    const fctx = /** @type {CanvasRenderingContext2D} */ (cv.getContext("2d"));
    fctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    fctx.clearRect(0, 0, w, h);
    let ctx = bctx;                                             // the grid and keep-outs below, the rest above
    const v = view.current;
    // orbit centre: over the arm's mount; with the depth's scene, lower and ahead (the floor it reaches is the subject)
    const c = sc ? [0.24, 0, 0.12] : [0.12, 0, 0.26];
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
    const meshOn = !!glr.current;
    /** a colour (CSS) as 0..1 rgb for the mesh's tint @param {string} s */
    const rgb = (s) => {
      const m = /^#?([0-9a-f]{6})$/i.exec(s.trim());
      if (m) { const n = parseInt(m[1], 16); return [(n >> 16) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255]; }
      const r = /rgba?\(([^)]+)\)/.exec(s);
      return r ? r[1].split(",").slice(0, 3).map((x) => Number(x) / 255) : [0.3, 0.6, 1];
    };
    if (glr.current) {                                          // the detailed arm (or a clear layer)
      const G = glr.current, gl = G.gl;
      gl.viewport(0, 0, gl.canvas.width, gl.canvas.height);
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      if (qq || tg || gh) {
        const kx = (2 * scale) / w, ky = (2 * scale) / h, kz = 1 / 3;
        const VP = [kx * sy, -kx * cy, 0, -kx * (sy * c[0] - cy * c[1]),
          ky * sp * cy, ky * sp * sy, ky * cp, -ky * (sp * cy * c[0] + sp * sy * c[1] + cp * c[2]) - 0.1,
          kz * cp * cy, kz * cp * sy, -kz * sp, -kz * (cp * cy * c[0] + cp * sy * c[1] - sp * c[2]),
          0, 0, 0, 1];
        gl.useProgram(G.prog);
        gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LESS);
        gl.uniformMatrix4fv(G.VP, false, cols(VP));
        gl.uniform3fv(G.L1, [-cp * cy, -cp * sy, sp]);          // a light from the viewer
        gl.uniform3fv(G.L2, [0, 0, 1]);                         // and one from above
        const S = [G.unit, 0, 0, 0, 0, G.unit, 0, 0, 0, 0, G.unit, 0, 0, 0, 0, 1];
        /** the parts at joints; tint: one colour for all (the ghosts) */
        const parts = (/** @type {number[]} */ joints, /** @type {number[] | null} */ tint) => {
          const T = fk(m, joints);
          for (const g of G.groups) {
            const B = T[g.body];
            if (!B) continue;
            gl.uniformMatrix4fv(G.M, false, cols(mul(B, S)));
            gl.uniform3fv(G.col, tint ? tint.map((x, i) => x * (0.55 + 0.45 * g.color[i])) : g.color);
            gl.bindVertexArray(g.vao);
            gl.drawElements(gl.TRIANGLES, g.n, gl.UNSIGNED_INT, 0);
          }
        };
        if (qq) { gl.uniform1f(G.a, 1); parts(qq, null); }      // the measured arm, solid
        /** a planned pose as the same parts, see-through, over the arm: its own depth first (so only its front
         *  faces show), then its colour blended */
        const ghostMesh = (/** @type {number[]} */ joints, /** @type {string} */ col, /** @type {number} */ alpha) => {
          gl.clear(gl.DEPTH_BUFFER_BIT);
          gl.colorMask(false, false, false, false); parts(joints, [1, 1, 1]); gl.colorMask(true, true, true, true);
          gl.depthFunc(gl.LEQUAL); gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
          gl.uniform1f(G.a, alpha); parts(joints, rgb(col));
          gl.disable(gl.BLEND); gl.depthFunc(gl.LESS);
        };
        if (tg) ghostMesh(tg, bd ? (css("--red") || "#e5484d") : "#3b9eff", 0.38);
        if (gh) ghostMesh(gh, css("--orange") || "#f5a623", 0.5);
        gl.bindVertexArray(null);
      }
    }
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
    // what the depth camera sees: its points (the floor's faint, or hidden), under the arm
    if (sc) {
      const n = sc.flags.length;
      const sx = new Float32Array(n), sy = new Float32Array(n), nr = new Float32Array(n);
      const sz = Math.max(1.5, Math.min(4, scale * 0.004 * sc.stride));
      for (let i = 0; i < n; i++) {
        const f = sc.flags[i];
        if (!(f & 1)) { sx[i] = NaN; continue; }
        const s = P([sc.pts[3 * i], sc.pts[3 * i + 1], sc.pts[3 * i + 2]]);
        sx[i] = s[0]; sy[i] = s[1]; nr[i] = s[2];
        if ((f & 2) && !showFloor) continue;
        bctx.globalAlpha = f & 2 ? 0.45 : 1;
        bctx.fillStyle = `rgb(${sc.rgb[3 * i]},${sc.rgb[3 * i + 1]},${sc.rgb[3 * i + 2]})`;
        bctx.fillRect(s[0] - sz / 2, s[1] - sz / 2, sz, sz);
      }
      bctx.globalAlpha = 1;
      proj.current = { sx, sy, near: nr };
      if (sc.cam) {                                             // the camera
        const s = P(sc.cam);
        bctx.fillStyle = css("--blue") || "#4af";
        bctx.fillRect(s[0] - 3, s[1] - 3, 6, 6);
      }
    } else {
      proj.current = null;
    }
    ctx = fctx;                                                 // the rest over the detailed arm
    for (const o of sc?.objects || []) {                        // the find's objects as boxes
      const C = o.corners;                                      // (x0|x1) x (y0|y1) x (z0|z1): index 4a + 2b + c
      const col = o.target ? "#ff00ff" : "#ffdc00";
      const E = [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]];
      for (const [a, b] of E) line([C[a], C[b]], col, 2);
      const s = P(C[1]);
      ctx.fillStyle = col; ctx.font = "bold 13px " + (css("--sans") || "sans-serif");
      ctx.fillText(String(o.id), s[0] + 4, s[1] - 4);
    }
    if (mk) {                                                   // the picked point, and down to the floor
      line([[mk[0], mk[1], 0], mk], "#00e6ff", 1.5, [3, 3]);
      const s = P(mk);
      ctx.strokeStyle = "#00e6ff"; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(s[0], s[1], 7, 0, 2 * Math.PI); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(s[0] - 11, s[1]); ctx.lineTo(s[0] + 11, s[1]);
      ctx.moveTo(s[0], s[1] - 11); ctx.lineTo(s[0], s[1] + 11); ctx.stroke();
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
    if (!meshOn) {                                              // without WebGL: the plans as capsules
      if (tg) arm(tg, bd ? (css("--red") || "red") : (css("--blue") || "#4af"), 0.28);
      if (gh) arm(gh, css("--orange") || "orange", 0.55);
    }
    let T = null;
    if (qq && meshOn) T = fk(m, qq);
    else if (qq) T = arm(qq, css("--text") || "#ddd", 0.92);
    items.sort((x, y) => x.d - y.d).forEach((it) => it.draw());
    if (tr && tr.length > 1) line(tr, css("--orange") || "orange", 1.5, [4, 3]);
    giz.current = null;
    if (T) {
      const o = apply(T.tool, [0, 0, 0]);
      if (props.current.onJog) {
        // the handle: arrows along the robot's x, y, z from the tool point (drag one: along it), a ring at the point
        // (drag it: across the floor's plane). Each axis's screen direction (px per m) for the drag's arithmetic
        const so = P(o);
        const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map((e) => {
          const s = P([o[0] + e[0] * GIZ, o[1] + e[1] * GIZ, o[2] + e[2] * GIZ]);
          return { e, tip: s, per_m: [(s[0] - so[0]) / GIZ, (s[1] - so[1]) / GIZ] };
        });
        giz.current = { o, so, axes };
        const jog = view.current.jog;
        const cols3 = ["#ff4d4f", "#2fd36b", "#3b9eff"];
        axes.forEach((a, k) => {
          const hot = jog && (jog.kind === k || (jog.kind === "xy" && k < 2));
          ctx.strokeStyle = cols3[k]; ctx.lineWidth = hot ? 5 : 3.5; ctx.lineCap = "round";
          ctx.beginPath(); ctx.moveTo(so[0], so[1]); ctx.lineTo(a.tip[0], a.tip[1]); ctx.stroke();
          const ang = Math.atan2(a.tip[1] - so[1], a.tip[0] - so[0]);  // an arrow head
          ctx.fillStyle = cols3[k]; ctx.beginPath();
          ctx.moveTo(a.tip[0] + 9 * Math.cos(ang), a.tip[1] + 9 * Math.sin(ang));
          ctx.lineTo(a.tip[0] + 6 * Math.cos(ang + 2.2), a.tip[1] + 6 * Math.sin(ang + 2.2));
          ctx.lineTo(a.tip[0] + 6 * Math.cos(ang - 2.2), a.tip[1] + 6 * Math.sin(ang - 2.2));
          ctx.fill();
        });
        ctx.strokeStyle = "#ffdc00"; ctx.lineWidth = jog && jog.kind === "xy" ? 3.5 : 2.5;
        ctx.beginPath(); ctx.arc(so[0], so[1], 8, 0, 2 * Math.PI); ctx.stroke();
        if (jog && jog.d) {                                     // where the drag would take the tool point
          const tgt = [o[0] + jog.d[0], o[1] + jog.d[1], o[2] + jog.d[2]];
          line([o, tgt], "#00e6ff", 2, [4, 3]);
          if (jog.d[2] !== 0 || jog.kind === "xy") line([[tgt[0], tgt[1], 0], tgt], "#00e6ff", 1, [2, 3]);
          const st = P(tgt);
          ctx.fillStyle = "#00e6ff"; ctx.beginPath(); ctx.arc(st[0], st[1], 6, 0, 2 * Math.PI); ctx.fill();
          ctx.font = "bold 13px " + (css("--sans") || "sans-serif");
          const mmv = jog.d.map((v) => Math.round(v * 1000));
          ctx.fillText(`${mmv.map((v) => (v > 0 ? "+" : "") + v).join(", ")} mm${
            Math.hypot(...jog.d) > NUDGE_MAX ? " (planned, not a straight line)" : ""}`, st[0] + 10, st[1] - 10);
        }
      } else {                                                  // the tool's frame: x along the fingers, z across
        line([o, apply(T.tool, [0.05, 0, 0])], css("--red") || "red", 2);
        line([o, apply(T.tool, [0, 0, 0.03])], css("--blue") || "#4af", 2);
      }
    }
    ctx.fillStyle = css("--dim") || "#888";
    ctx.font = "11px " + (css("--sans") || "sans-serif");
    ctx.fillText("drag to turn · wheel to zoom · double click resets · red x forward, green y left"
      + (sc ? " · click a point to use it" : "")
      + (props.current.onJog ? " · drag the tool's arrows (or its ring) to move it, Esc cancels" : ""), 8, h - 8);
  };

  useEffect(() => { draw.current(); });
  useEffect(() => {                                             // the detailed arm, once its file is here
    let gone = false;
    loadMesh().then((mesh) => {
      if (gone || !mesh || !glRef.current) return;
      try { glr.current = glSetup(glRef.current, mesh); } catch (e) { glr.current = null; console.warn("arm mesh", e); }
      draw.current();
    });
    return () => { gone = true; };
  }, []);
  useEffect(() => {
    const cv = ref.current;
    if (!cv) return;
    const v = view.current;
    /** the handle under the pointer: an axis (0, 1, 2) within 8 px of its arrow, "xy" within 11 px of the ring */
    const handleAt = (/** @type {number} */ x, /** @type {number} */ y) => {
      const g = giz.current;
      if (!g || !props.current.onJog) return null;
      if (Math.hypot(x - g.so[0], y - g.so[1]) < 11) return "xy";
      let best = null, bd = 8;
      g.axes.forEach((/** @type {any} */ a, /** @type {number} */ k) => {
        const dx = a.tip[0] - g.so[0], dy = a.tip[1] - g.so[1], L2 = dx * dx + dy * dy || 1;
        const t = Math.max(0, Math.min(1.15, ((x - g.so[0]) * dx + (y - g.so[1]) * dy) / L2));
        const d = Math.hypot(x - (g.so[0] + t * dx), y - (g.so[1] + t * dy));
        if (d < bd) { bd = d; best = k; }
      });
      return best;
    };
    const down = (/** @type {PointerEvent} */ e) => {
      const r = cv.getBoundingClientRect();
      const h = handleAt(e.clientX - r.left, e.clientY - r.top);
      if (h !== null) {
        v.jog = { kind: h, x: e.clientX, y: e.clientY, d: [0, 0, 0], g: giz.current };
      } else {
        v.drag = { x: e.clientX, y: e.clientY, yaw: v.yaw, pitch: v.pitch };
      }
      cv.setPointerCapture(e.pointerId);
    };
    /** the drag (px) as a move of the tool point (m): along an axis, the pointer's motion along its arrow on screen;
     *  across the plane, x and y solved from their two arrows */
    const jogOf = (/** @type {any} */ j, /** @type {number} */ px, /** @type {number} */ py) => {
      const ax = j.g.axes;
      if (j.kind === "xy") {
        const [a, b] = [ax[0].per_m, ax[1].per_m], det = a[0] * b[1] - a[1] * b[0];
        if (Math.abs(det) < 1e-3) return [0, 0, 0];
        return [(px * b[1] - py * b[0]) / det, (a[0] * py - a[1] * px) / det, 0];
      }
      const s = ax[j.kind].per_m, n2 = s[0] * s[0] + s[1] * s[1];
      if (n2 < 100) return [0, 0, 0];                           // an axis pointing at the viewer: no drag along it
      const t = (px * s[0] + py * s[1]) / n2;
      return ax[j.kind].e.map((/** @type {number} */ c) => c * t);
    };
    /** a click (not a drag): the scene's point nearest the cursor within 10 px (the nearest to the viewer of those) */
    const click = (/** @type {PointerEvent} */ e) => {
      const pr = proj.current, cb = props.current.onPick, sc = props.current.scene;
      if (!pr || !cb || !sc) return;
      const r = cv.getBoundingClientRect();
      const x = e.clientX - r.left, y = e.clientY - r.top;
      let best = -1, bs = Infinity;
      for (let i = 0; i < pr.sx.length; i++) {
        if (Number.isNaN(pr.sx[i]) || ((sc.flags[i] & 2) && !props.current.floor)) continue;
        const d = Math.hypot(pr.sx[i] - x, pr.sy[i] - y);
        if (d > 10) continue;
        const s = d - 4 * pr.near[i];                           // nearer the viewer (m) wins a close call
        if (s < bs) { bs = s; best = i; }
      }
      if (best >= 0) cb([sc.pts[3 * best], sc.pts[3 * best + 1], sc.pts[3 * best + 2]], best);
    };
    const move = (/** @type {PointerEvent} */ e) => {
      if (v.jog) {
        v.jog.d = jogOf(v.jog, e.clientX - v.jog.x, e.clientY - v.jog.y).map((x) => Math.round(x * 1000) / 1000);
        draw.current();
        return;
      }
      if (!v.drag) {                                            // over the handle: a hand
        const r = cv.getBoundingClientRect();
        cv.style.cursor = handleAt(e.clientX - r.left, e.clientY - r.top) !== null ? "move" : "grab";
        return;
      }
      v.yaw = v.drag.yaw - (e.clientX - v.drag.x) * 0.01;
      v.pitch = Math.max(-0.2, Math.min(1.5, v.drag.pitch + (e.clientY - v.drag.y) * 0.01));
      draw.current();
    };
    const up = (/** @type {PointerEvent} */ e) => {
      if (v.jog) {
        const d = v.jog.d, cb = props.current.onJog;
        v.jog = null;
        draw.current();
        if (cb && Math.hypot(d[0], d[1], d[2]) >= 0.001) cb(d);
        return;
      }
      if (v.drag && Math.hypot(e.clientX - v.drag.x, e.clientY - v.drag.y) < 4) click(e);
      v.drag = null;
    };
    const cancel = (/** @type {KeyboardEvent} */ e) => { if (e.key === "Escape" && v.jog) { v.jog = null; draw.current(); } };
    const wheel = (/** @type {WheelEvent} */ e) => { e.preventDefault(); v.zoom = Math.max(0.4, Math.min(5, v.zoom * Math.exp(-e.deltaY * 0.001))); draw.current(); };
    const reset = () => { v.yaw = -2.3; v.pitch = 0.45; v.zoom = 1; draw.current(); };
    const resize = () => draw.current();
    cv.addEventListener("pointerdown", down); cv.addEventListener("pointermove", move);
    cv.addEventListener("pointerup", up); cv.addEventListener("wheel", wheel, { passive: false });
    cv.addEventListener("dblclick", reset); window.addEventListener("resize", resize);
    window.addEventListener("keydown", cancel);
    return () => {
      cv.removeEventListener("pointerdown", down); cv.removeEventListener("pointermove", move);
      cv.removeEventListener("pointerup", up); cv.removeEventListener("wheel", wheel);
      cv.removeEventListener("dblclick", reset); window.removeEventListener("resize", resize);
      window.removeEventListener("keydown", cancel);
    };
  }, []);
  const layer = "position: absolute; inset: 0; width: 100%; height: 100%; border-radius: 6px";
  return html`<div style=${`position: relative; width: 100%; height: ${height}`}>
    <canvas ref=${bgRef} style=${layer}></canvas>
    <canvas ref=${glRef} style=${`${layer}; pointer-events: none`}></canvas>
    <canvas ref=${ref} style=${`${layer}; touch-action: none; cursor: grab`}></canvas></div>`;
}

/** The tool point (base_link m) along a preview, for its trail. @param {any} model @param {any} pv */
export function trailOf(model, pv) {
  const out = [];
  const T = pv.times, end = T[T.length - 1];
  const n = Math.max(2, Math.min(80, Math.ceil(end / 0.05)));
  for (let i = 0; i <= n; i++) out.push(apply(fk(model, samplePath(pv, (end * i) / n)).tool, [0, 0, 0]));
  return out;
}
