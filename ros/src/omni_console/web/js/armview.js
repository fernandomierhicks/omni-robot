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
   plane) that a drag moves.
   Dec 8: what the depth camera sees is drawn in WebGL too (it was 2D squares, redrawn on every mouse move): the depth
   grid joined into a surface where neighbours are near in depth, painted with the colour picture (a JPEG at the
   colour's own resolution) or as points; the arm hides it where it is in front. The middle button (or Shift) drags
   the view across; with onMarker, a second handle on the selected point moves it.
   Dec 14: hands, the gripper alone (its fixed body and the jaw, cad parts) at a tool pose, no IK: the selected point's
   fingers-down aim (where the fixed finger lands before the arm goes) and the pick's own grasp; with onYaw, a dial on
   the selected point turns the aim's heading (the opening: fixed finger toward the moving one). */
import { html, useEffect, useRef } from "../vendor/htm-preact-standalone.mjs";
import { drawReach } from "./armreach.js";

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

/** A rigid transform's inverse. @param {M4} T @returns {M4} */
function invRigid(T) {
  const R = [T[0], T[4], T[8], T[1], T[5], T[9], T[2], T[6], T[10]];     // the transpose, row-major 3 x 3
  const p = [T[3], T[7], T[11]];
  const t = [0, 1, 2].map((i) => -(R[3 * i] * p[0] + R[3 * i + 1] * p[1] + R[3 * i + 2] * p[2]));
  return [R[0], R[1], R[2], t[0], R[3], R[4], R[5], t[1], R[6], R[7], R[8], t[2], 0, 0, 0, 1];
}

/** The tool frame at a pose: x along the fingers (a), z the opening (o: fixed finger -> moving one), at p.
 *  @param {number[]} p @param {number[]} a @param {number[]} o @returns {M4} */
function toolFrame(p, a, o) {
  const y = [o[1] * a[2] - o[2] * a[1], o[2] * a[0] - o[0] * a[2], o[0] * a[1] - o[1] * a[0]];
  return [a[0], y[0], o[0], p[0], a[1], y[1], o[1], p[1], a[2], y[2], o[2], p[2], 0, 0, 0, 1];
}

/** A hand (the gripper alone) at a tool pose, every body it has (arm_gripper, arm_jaw) in base_link. h: {tool, o,
 *  a (default fingers down), open (rad, the jaw)}. @param {any} model @param {any} h @returns {Record<string, M4>} */
export function handBodies(model, h) {
  const T0 = fk(model, [0, 0, 0, 0, 0, h.open ?? 0]);
  const toTool = invRigid(T0.tool);
  const D = toolFrame(h.tool, h.a || [0, 0, -1], h.o);
  return { arm_gripper: mul(D, mul(toTool, T0.arm_gripper)), arm_jaw: mul(D, mul(toTool, T0.arm_jaw)), tool: D };
}

/** A hand turned by dth (rad) round the vertical through (cx, cy). @param {any} h @returns {any} */
function turnHand(h, cx, cy, dth) {
  const c = Math.cos(dth), s = Math.sin(dth);
  const r = (/** @type {number[]} */ v, k = 0) => [c * v[0] - s * v[1] + k * cx, s * v[0] + c * v[1] + k * cy, v[2]];
  return { ...h, tool: r([h.tool[0] - cx, h.tool[1] - cy, h.tool[2]], 1), o: r(h.o), a: h.a ? r(h.a) : h.a };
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

// what the depth camera sees: a surface (or points) painted with the colour picture, or each point's own colour
const SVS = `#version 300 es
in vec3 p;
in vec2 t;
in vec3 c;
uniform mat4 VP;
uniform float ps;
out vec2 vt;
out vec3 vc;
out vec3 w;
void main() { vt = t; vc = c; w = p; gl_Position = VP * vec4(p, 1.0); gl_PointSize = ps; }`;
const SFS = `#version 300 es
precision highp float;
in vec2 vt;
in vec3 vc;
in vec3 w;
uniform sampler2D tex;
uniform float useTex;
uniform float dim;
uniform float shade;
uniform vec3 L1;
out vec4 o;
void main() {
  vec3 col = useTex > 0.5 ? texture(tex, vt).rgb : vc;
  if (col.r + col.g + col.b < 0.06) col = vec3(0.36, 0.38, 0.42);   // no colour there (the registration's holes): grey
  float k = 1.0;
  if (shade > 0.5) { vec3 n = normalize(cross(dFdx(w), dFdy(w))); k = 0.72 + 0.28 * abs(dot(n, L1)); }
  o = vec4(col * k * dim, 1.0);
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
  // the scene's program and buffers (filled per scene: sceneUpload)
  const sp = /** @type {WebGLProgram} */ (gl.createProgram());
  gl.attachShader(sp, sh(gl.VERTEX_SHADER, SVS)); gl.attachShader(sp, sh(gl.FRAGMENT_SHADER, SFS));
  gl.linkProgram(sp);
  const su = (/** @type {string} */ n) => gl.getUniformLocation(sp, n);
  const S = gl.getProgramParameter(sp, gl.LINK_STATUS) ? {
    prog: sp, VP: su("VP"), ps: su("ps"), tex: su("tex"), useTex: su("useTex"), dim: su("dim"), shade: su("shade"),
    L1: su("L1"), vao: gl.createVertexArray(), pb: gl.createBuffer(), tb: gl.createBuffer(), cb: gl.createBuffer(),
    ib: { tris: gl.createBuffer(), trisFloor: gl.createBuffer(), dots: gl.createBuffer(), dotsFloor: gl.createBuffer() },
    n: { tris: 0, trisFloor: 0, dots: 0, dotsFloor: 0 }, texture: gl.createTexture(), hasTex: false, key: null,
    loc: { p: gl.getAttribLocation(sp, "p"), t: gl.getAttribLocation(sp, "t"), c: gl.getAttribLocation(sp, "c") },
  } : null;
  return { gl, prog, groups, unit: mesh.unit, M: u("M"), VP: u("VP"), col: u("col"), L1: u("L1"), L2: u("L2"),
    a: u("a"), S };
}

/** A decoded scene into the scene program's buffers (once per scene). @param {any} G @param {any} sc */
function sceneUpload(G, sc) {
  const S = G.S, gl = G.gl;
  if (!S || S.key === sc) return;
  S.key = sc;
  gl.bindVertexArray(S.vao);
  const attr = (/** @type {WebGLBuffer} */ b, /** @type {ArrayBufferView} */ data, /** @type {number} */ loc,
    /** @type {number} */ size, /** @type {number} */ type, norm = false) => {
    gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    if (loc >= 0) { gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, size, type, norm, 0, 0); }
  };
  attr(S.pb, sc.pts, S.loc.p, 3, gl.FLOAT);
  attr(S.tb, sc.uv, S.loc.t, 2, gl.FLOAT);
  attr(S.cb, sc.rgb, S.loc.c, 3, gl.UNSIGNED_BYTE, true);
  gl.bindVertexArray(null);
  for (const k of ["tris", "trisFloor", "dots", "dotsFloor"]) {
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, S.ib[k]); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, sc[k], gl.STATIC_DRAW);
    S.n[k] = sc[k].length;
  }
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, null);
  S.hasTex = !!sc.bitmap;
  if (sc.bitmap) {
    gl.bindTexture(gl.TEXTURE_2D, S.texture);
    gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, gl.RGB, gl.UNSIGNED_BYTE, sc.bitmap);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  }
}

/** Row-major 4 x 4 -> column-major Float32Array (WebGL wants columns). @param {M4} A */
const cols = (A) => new Float32Array([A[0], A[4], A[8], A[12], A[1], A[5], A[9], A[13], A[2], A[6], A[10], A[14],
  A[3], A[7], A[11], A[15]]);

/** arm_node's scene (omni_arm arm_view.py scene(), format 2: the depth in mm on the camera's pixel grid, its K and
 *  pose, the colour as a JPEG) decoded for drawing: the points (base_link m), valid / floor flags, each point's colour
 *  and place in the colour picture (uv), the surface's triangles (neighbours near in depth; the floor's apart) and the
 *  points' indices (dots), and the colour picture itself (bitmap) to paint the surface at its own resolution.
 *  arm_view.decode() is the same arithmetic. @param {any} s */
export const SCENE_REACH = 0.8;   // m: the scene drawn only this far round the arm (the wall behind covered the view)
export const SCENE_TOP = 0.6;     // m: and up to this high

/** @param {any} s */
export async function decodeScene(s) {
  const b = (/** @type {string} */ x) => Uint8Array.from(atob(x), (c) => c.charCodeAt(0));
  const n = s.rows * s.cols, R = s.rows, C = s.cols, st = s.stride;
  const pts = new Float32Array(3 * n), uv = new Float32Array(2 * n), flags = new Uint8Array(n);
  const zm = new Float32Array(n);                               // m, 0: none
  const f = s.jpeg_w ? s.jpeg_w / s.w : 1;                      // the colour's pixels per depth pixel
  if (s.fmt === 2) {
    const raw = b(s.depth);
    const z = new Uint16Array(raw.buffer, raw.byteOffset, n);
    const [fx, fy, cx, cy] = s.K, T = s.T_base_cam, [nx, ny, nz, nd] = s.plane, tol = s.floor_tol ?? 0.006;
    for (let r = 0, i = 0; r < R; r++) for (let c = 0; c < C; c++, i++) {
      uv[2 * i] = (c * st + 0.5 / f) / s.w; uv[2 * i + 1] = (r * st + 0.5 / f) / s.h;
      const zz = z[i] / 1000;
      if (!zz) continue;
      const xc = ((c * st - cx) / fx) * zz, yc = ((r * st - cy) / fy) * zz;
      const X = T[0][0] * xc + T[0][1] * yc + T[0][2] * zz + T[0][3];
      const Y = T[1][0] * xc + T[1][1] * yc + T[1][2] * zz + T[1][3];
      const Z = T[2][0] * xc + T[2][1] * yc + T[2][2] * zz + T[2][3];
      if (Math.hypot(X, Y) > SCENE_REACH || Z > SCENE_TOP) continue;   // the room beyond the arm's work: not drawn
      pts[3 * i] = X; pts[3 * i + 1] = Y; pts[3 * i + 2] = Z; zm[i] = zz;
      flags[i] = 1 | (Math.abs(nx * X + ny * Y + nz * Z + nd) < tol ? 2 : 0);
    }
  } else {                                                      // format 1: the points themselves (int16 mm)
    const raw = b(s.pts), mm = new Int16Array(raw.buffer, raw.byteOffset, raw.byteLength / 2), fl = b(s.flags);
    for (let i = 0; i < mm.length; i++) pts[i] = mm[i] / 1000;
    for (let i = 0; i < n; i++) { flags[i] = fl[i]; zm[i] = fl[i] & 1 ? 1 : 0; }
  }
  // each point's colour: the grid's own, or the JPEG scaled onto the grid; the JPEG itself paints the surface
  let rgb = s.rgb ? b(s.rgb) : new Uint8Array(3 * n).fill(160), bitmap = null;
  if (s.jpeg) {
    try {
      bitmap = await createImageBitmap(new Blob([b(s.jpeg)], { type: "image/jpeg" }));
      const cv = document.createElement("canvas");
      cv.width = C; cv.height = R;
      const cx2 = /** @type {CanvasRenderingContext2D} */ (cv.getContext("2d", { willReadFrequently: true }));
      cx2.drawImage(bitmap, 0, 0, Math.min(bitmap.width, C * st * f), Math.min(bitmap.height, R * st * f), 0, 0, C, R);
      const px = cx2.getImageData(0, 0, C, R).data;
      rgb = new Uint8Array(3 * n);
      for (let i = 0; i < n; i++) { rgb[3 * i] = px[4 * i]; rgb[3 * i + 1] = px[4 * i + 1]; rgb[3 * i + 2] = px[4 * i + 2]; }
    } catch (e) { console.warn("scene jpeg", e); }
  }
  // the surface: each grid square's two triangles where their corners have depth and are near in depth (an edge,
  // a jump in depth, is left open); a triangle all on the floor goes with the floor's (drawn faint, or hidden)
  const tris = new Uint32Array(6 * n), trisFloor = new Uint32Array(6 * n);
  let nt = 0, nf = 0;
  const near = (/** @type {number} */ a, /** @type {number} */ b2, /** @type {number} */ c2) => {
    const za = zm[a], zb = zm[b2], zc = zm[c2];
    if (!za || !zb || !zc) return false;
    const lo = Math.min(za, zb, zc), hi = Math.max(za, zb, zc);
    return hi - lo < 0.006 + 0.04 * lo * st;
  };
  const tri = (/** @type {number} */ a, /** @type {number} */ b2, /** @type {number} */ c2) => {
    if (!near(a, b2, c2)) return;
    if (flags[a] & flags[b2] & flags[c2] & 2) { trisFloor[nf++] = a; trisFloor[nf++] = b2; trisFloor[nf++] = c2; }
    else { tris[nt++] = a; tris[nt++] = b2; tris[nt++] = c2; }
  };
  for (let r = 0; r + 1 < R; r++) for (let c = 0; c + 1 < C; c++) {
    const i = r * C + c;
    tri(i, i + C, i + 1); tri(i + 1, i + C, i + C + 1);
  }
  let nd = 0, ndf = 0;
  for (let i = 0; i < n; i++) if (flags[i] & 1) { if (flags[i] & 2) ndf++; else nd++; }
  const dots = new Uint32Array(nd), dotsFloor = new Uint32Array(ndf);
  nd = 0; ndf = 0;
  for (let i = 0; i < n; i++) if (flags[i] & 1) { if (flags[i] & 2) dotsFloor[ndf++] = i; else dots[nd++] = i; }
  return { ...s, depth: undefined, jpeg: undefined, pts, uv, rgb, flags, bitmap,
    tris: tris.slice(0, nt), trisFloor: trisFloor.slice(0, nf), dots, dotsFloor };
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
 *           onPick?: ((p: number[], i: number) => void) | null, onJog?: ((d: number[]) => void) | null,
 *           surface?: boolean, onMarker?: ((p: number[]) => void) | null, hands?: any[],
 *           yaw?: number | null, onYaw?: ((deg: number) => void) | null}} p
 *  q: the arm as measured (rad); ghost: a pose moving along the preview; target: the preview's end; bad: the target is
 *  refused (drawn red); trail: the tool point along the path (base_link m). scene: decodeScene()'s (the depth's
 *  points, the find's objects as boxes); floor: draw its floor points too; marker: a picked point (base_link m);
 *  onPick: a click (not a drag) on a point of the scene: the point and its index. onJog: the tool point's handle
 *  is shown and draggable (an arrow: along that axis; the ring: across the floor's plane); let go, the move (dx, dy,
 *  dz m, base_link), whole millimetres. surface: the depth joined into a surface (else points). onMarker: the marker
 *  gets a handle of its own; let go, its new place (base_link m). hands: grippers drawn alone at tool poses ({tool,
 *  o, a, open, col, label, dial}: dial, it turns with the marker's dial). yaw: the marker's dial (deg, the opening's
 *  heading); onYaw: the dial is draggable, let go, the new heading (deg, 5 deg steps). */
export function ArmView({ model, q, ghost = null, target = null, bad = false, trail = null, height = "440px",
  scene = null, floor = true, marker = null, onPick = null, onJog = null, surface = true, onMarker = null, hands = [],
  yaw = null, onYaw = null, reach = false }) {
  const ref = useRef(/** @type {HTMLCanvasElement | null} */ (null));       // the top layer: the overlay, the mouse
  const bgRef = useRef(/** @type {HTMLCanvasElement | null} */ (null));     // the floor grid and the keep-outs
  const glRef = useRef(/** @type {HTMLCanvasElement | null} */ (null));     // the detailed arm
  const glr = useRef(/** @type {any} */ (null));
  const view = useRef({ yaw: -2.3, pitch: 0.45, zoom: 1.0, pan: [0, 0, 0], drag: /** @type {any} */ (null),
    jog: /** @type {any} */ (null) });
  const props = useRef({ model, q, ghost, target, bad, trail, scene, floor, marker, onPick, onJog, surface, onMarker,
    hands, yaw, onYaw, reach });
  props.current = { model, q, ghost, target, bad, trail, scene, floor, marker, onPick, onJog, surface, onMarker, hands,
    yaw, onYaw, reach };
  const giz = useRef(/** @type {any[]} */ ([]));             // the handles as last drawn (who, screen points, axes)
  const proj = useRef(/** @type {((p: number[]) => number[]) | null} */ (null));   // the last draw's projection
  const draw = useRef(() => {});

  draw.current = () => {
    const cv = ref.current, bg = bgRef.current;
    const { model: m, q: qq, ghost: gh, target: tg, bad: bd, trail: tr, scene: sc, floor: showFloor,
      marker: mk, surface: surf, yaw: dialYaw } = props.current;
    if (!cv || !bg || !m) return;
    // the hands, the dial's while it is dragged turned with it
    const jg = view.current.jog;
    const dragYaw = jg && jg.who === "dial" && jg.yaw !== undefined ? jg.yaw : null;
    const hs = (props.current.hands || []).map((/** @type {any} */ h) => (h.dial && dragYaw !== null && mk
      && dialYaw !== null ? turnHand(h, mk[0], mk[1], ((dragYaw - dialYaw) * Math.PI) / 180) : h));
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
    const c0 = sc ? [0.24, 0, 0.12] : [0.12, 0, 0.26];
    const c = [c0[0] + v.pan[0], c0[1] + v.pan[1], c0[2] + v.pan[2]];    // the middle button's pan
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
    proj.current = P;
    const meshOn = !!(glr.current && glr.current.groups.length);
    /** a colour (CSS) as 0..1 rgb for the mesh's tint @param {string} s */
    const rgb = (s) => {
      const m = /^#?([0-9a-f]{6})$/i.exec(s.trim());
      if (m) { const n = parseInt(m[1], 16); return [(n >> 16) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255]; }
      const r = /rgba?\(([^)]+)\)/.exec(s);
      return r ? r[1].split(",").slice(0, 3).map((x) => Number(x) / 255) : [0.3, 0.6, 1];
    };
    const G = glr.current;
    if (G) {                                                    // the scene and the detailed arm (or a clear layer)
      const gl = G.gl;
      gl.viewport(0, 0, gl.canvas.width, gl.canvas.height);
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      const kx = (2 * scale) / w, ky = (2 * scale) / h, kz = 1 / 3;
      const VP = [kx * sy, -kx * cy, 0, -kx * (sy * c[0] - cy * c[1]),
        ky * sp * cy, ky * sp * sy, ky * cp, -ky * (sp * cy * c[0] + sp * sy * c[1] + cp * c[2]) - 0.1,
        kz * cp * cy, kz * cp * sy, -kz * sp, -kz * (cp * cy * c[0] + cp * sy * c[1] - sp * c[2]),
        0, 0, 0, 1];
      gl.enable(gl.DEPTH_TEST); gl.depthFunc(gl.LESS);
      if (sc && G.S) {                                          // what the depth camera sees, under the arm
        sceneUpload(G, sc);
        const S = G.S;
        gl.useProgram(S.prog);
        gl.uniformMatrix4fv(S.VP, false, cols(VP));
        gl.uniform3fv(S.L1, [-cp * cy, -cp * sy, sp]);
        gl.uniform1f(S.useTex, S.hasTex ? 1 : 0);
        gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, S.texture); gl.uniform1i(S.tex, 0);
        gl.uniform1f(S.ps, Math.max(1.5, Math.min(7, scale * 0.0022 * (sc.stride || 1))) * dpr);
        gl.bindVertexArray(S.vao);
        const run = (/** @type {string} */ k, /** @type {number} */ mode, /** @type {number} */ dim, shade = 0) => {
          if (!S.n[k]) return;
          gl.uniform1f(S.dim, dim); gl.uniform1f(S.shade, shade);
          gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, S.ib[k]);
          gl.drawElements(mode, S.n[k], gl.UNSIGNED_INT, 0);
        };
        if (surf) { run("tris", gl.TRIANGLES, 1, 1); if (showFloor) run("trisFloor", gl.TRIANGLES, 0.7); }
        else { run("dots", gl.POINTS, 1); if (showFloor) run("dotsFloor", gl.POINTS, 0.7); }
        gl.bindVertexArray(null);
      }
      if (G.groups.length && (qq || tg || gh || hs.length)) {
        gl.useProgram(G.prog);
        gl.uniformMatrix4fv(G.VP, false, cols(VP));
        gl.uniform3fv(G.L1, [-cp * cy, -cp * sy, sp]);          // a light from the viewer
        gl.uniform3fv(G.L2, [0, 0, 1]);                         // and one from above
        const S = [G.unit, 0, 0, 0, 0, G.unit, 0, 0, 0, 0, G.unit, 0, 0, 0, 0, 1];
        /** the parts at joints (or a hand's bodies); tint: one colour for all (the ghosts) */
        const parts = (/** @type {any} */ joints, /** @type {number[] | null} */ tint) => {
          const T = Array.isArray(joints) ? fk(m, joints) : joints;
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
        const ghostMesh = (/** @type {any} */ joints, /** @type {string} */ col, /** @type {number} */ alpha) => {
          gl.clear(gl.DEPTH_BUFFER_BIT);
          gl.colorMask(false, false, false, false); parts(joints, [1, 1, 1]); gl.colorMask(true, true, true, true);
          gl.depthFunc(gl.LEQUAL); gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
          gl.uniform1f(G.a, alpha); parts(joints, rgb(col));
          gl.disable(gl.BLEND); gl.depthFunc(gl.LESS);
        };
        if (tg) ghostMesh(tg, bd ? (css("--red") || "#e5484d") : "#3b9eff", 0.38);
        if (gh) ghostMesh(gh, css("--orange") || "#f5a623", 0.5);
        for (const h of hs) {                                   // the hands: the fixed body strong, the jaw fainter
          const B = handBodies(m, h);
          ghostMesh({ arm_gripper: B.arm_gripper }, h.col, 0.6);
          ghostMesh({ arm_jaw: B.arm_jaw }, h.col, 0.28);
        }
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
    // what the depth camera sees without WebGL: its points as squares (every k-th, ~8000), under the arm
    if (sc && !(G && G.S)) {
      const n = sc.flags.length, k = Math.max(1, Math.ceil(n / 8000));
      const sz = Math.max(1.5, Math.min(4, scale * 0.002 * sc.stride * Math.sqrt(k)));
      for (let i = 0; i < n; i += k) {
        const f = sc.flags[i];
        if (!(f & 1) || ((f & 2) && !showFloor)) continue;
        const s = P([sc.pts[3 * i], sc.pts[3 * i + 1], sc.pts[3 * i + 2]]);
        bctx.globalAlpha = f & 2 ? 0.45 : 1;
        bctx.fillStyle = `rgb(${sc.rgb[3 * i]},${sc.rgb[3 * i + 1]},${sc.rgb[3 * i + 2]})`;
        bctx.fillRect(s[0] - sz / 2, s[1] - sz / 2, sz, sz);
      }
      bctx.globalAlpha = 1;
    }
    if (sc?.cam) {                                              // the camera
      const s = P(sc.cam);
      fctx.fillStyle = css("--blue") || "#4af";
      fctx.fillRect(s[0] - 3, s[1] - 3, 6, 6);
    }
    ctx = fctx;                                                 // the rest over the detailed arm
    // armreach.js (Dec 14): reach x the depth camera's view, translucent over the scene's floor
    if (props.current.reach) drawReach(fctx, P, m.reach, sc, fz);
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
    for (const h of hs) {                                       // where the fixed finger lands, the way the jaw opens
      const t = h.tool, o = h.o;
      if (h.hover) line([h.hover, t], h.col, 1.5, [4, 3]);
      line([t, [t[0] + 0.04 * o[0], t[1] + 0.04 * o[1], t[2] + 0.04 * o[2]]], h.col, 2);
      if (!meshOn) line([t, [t[0], t[1], t[2] - 0.035]], h.col, 5);           // no WebGL: the fixed finger as a bar
      const s = P(t);
      ctx.fillStyle = h.col; ctx.beginPath(); ctx.arc(s[0], s[1], 4.5, 0, 2 * Math.PI); ctx.fill();
      if (h.label) {
        ctx.font = "bold 12px " + (css("--sans") || "sans-serif");
        ctx.fillText(h.label, s[0] + 8, s[1] + 14);
      }
    }
    giz.current = [];
    const jog = view.current.jog;
    /** a handle at o: arrows along the robot's x, y, z (drag one: along it), a ring (drag it: across the floor's
     *  plane); each axis's screen direction (px per m) kept for the drag's arithmetic. who: "tool" or "marker" */
    const handle = (/** @type {number[]} */ o, /** @type {string} */ who, /** @type {string} */ ring) => {
      const so = P(o);
      const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map((e) => {
        const s = P([o[0] + e[0] * GIZ, o[1] + e[1] * GIZ, o[2] + e[2] * GIZ]);
        return { e, tip: s, per_m: [(s[0] - so[0]) / GIZ, (s[1] - so[1]) / GIZ] };
      });
      giz.current.push({ who, o, so, axes });
      const mine = jog && jog.who === who ? jog : null;
      const cols3 = ["#ff4d4f", "#2fd36b", "#3b9eff"];
      axes.forEach((ax, k) => {
        const hot = mine && (mine.kind === k || (mine.kind === "xy" && k < 2));
        ctx.strokeStyle = cols3[k]; ctx.lineWidth = hot ? 5 : 3.5; ctx.lineCap = "round";
        ctx.beginPath(); ctx.moveTo(so[0], so[1]); ctx.lineTo(ax.tip[0], ax.tip[1]); ctx.stroke();
        const ang = Math.atan2(ax.tip[1] - so[1], ax.tip[0] - so[0]);  // an arrow head
        ctx.fillStyle = cols3[k]; ctx.beginPath();
        ctx.moveTo(ax.tip[0] + 9 * Math.cos(ang), ax.tip[1] + 9 * Math.sin(ang));
        ctx.lineTo(ax.tip[0] + 6 * Math.cos(ang + 2.2), ax.tip[1] + 6 * Math.sin(ang + 2.2));
        ctx.lineTo(ax.tip[0] + 6 * Math.cos(ang - 2.2), ax.tip[1] + 6 * Math.sin(ang - 2.2));
        ctx.fill();
      });
      ctx.strokeStyle = ring; ctx.lineWidth = mine && mine.kind === "xy" ? 3.5 : 2.5;
      ctx.beginPath(); ctx.arc(so[0], so[1], 8, 0, 2 * Math.PI); ctx.stroke();
      if (mine && mine.d) {                                     // where the drag would take it
        const tgt = [o[0] + mine.d[0], o[1] + mine.d[1], o[2] + mine.d[2]];
        line([o, tgt], "#00e6ff", 2, [4, 3]);
        if (mine.d[2] !== 0 || mine.kind === "xy") line([[tgt[0], tgt[1], 0], tgt], "#00e6ff", 1, [2, 3]);
        const st = P(tgt);
        ctx.fillStyle = "#00e6ff"; ctx.beginPath(); ctx.arc(st[0], st[1], 6, 0, 2 * Math.PI); ctx.fill();
        ctx.font = "bold 13px " + (css("--sans") || "sans-serif");
        const mmv = mine.d.map((/** @type {number} */ x) => Math.round(x * 1000));
        ctx.fillText(`${mmv.map((/** @type {number} */ x) => (x > 0 ? "+" : "") + x).join(", ")} mm${
          who === "tool" && Math.hypot(...mine.d) > NUDGE_MAX ? " (planned, not a straight line)" : ""}`,
        st[0] + 10, st[1] - 10);
      }
    };
    if (T) {
      const o = apply(T.tool, [0, 0, 0]);
      if (props.current.onJog) handle(o, "tool", "#ffdc00");
      else {                                                    // the tool's frame: x along the fingers, z across
        line([o, apply(T.tool, [0.05, 0, 0])], css("--red") || "red", 2);
        line([o, apply(T.tool, [0, 0, 0.03])], css("--blue") || "#4af", 2);
      }
    }
    if (mk && props.current.onMarker) handle(mk, "marker", "#00e6ff");
    if (mk && dialYaw !== null && props.current.onYaw) {        // the dial: a knob along the heading, round the point
      const yw = ((dragYaw ?? dialYaw) * Math.PI) / 180, R = 0.07;
      const knob = [mk[0] + R * Math.cos(yw), mk[1] + R * Math.sin(yw), mk[2]];
      const ring = [];
      for (let i = 0; i <= 48; i++) {
        const t = (2 * Math.PI * i) / 48;
        ring.push([mk[0] + R * Math.cos(t), mk[1] + R * Math.sin(t), mk[2]]);
      }
      line(ring, "#c56cf0", 1, [3, 4]);
      line([mk, knob], "#c56cf0", 2.5);
      const sk = P(knob), so = P(mk);
      ctx.fillStyle = "#c56cf0"; ctx.beginPath(); ctx.arc(sk[0], sk[1], dragYaw !== null ? 9 : 7, 0, 2 * Math.PI); ctx.fill();
      ctx.font = "bold 12px " + (css("--sans") || "sans-serif");
      ctx.fillText(`${Math.round(dragYaw ?? dialYaw)}°`, sk[0] + 10, sk[1] - 8);
      const per = [[1, 0, 0], [0, 1, 0]].map((e) => {
        const s = P([knob[0] + e[0] * GIZ, knob[1] + e[1] * GIZ, knob[2]]);
        return { e, tip: s, per_m: [(s[0] - sk[0]) / GIZ, (s[1] - sk[1]) / GIZ] };
      });
      giz.current.push({ who: "dial", o: mk, knob, so: sk, axes: per, centre: so });
    }
    ctx.fillStyle = css("--dim") || "#888";
    ctx.font = "11px " + (css("--sans") || "sans-serif");
    ctx.fillText("drag to turn · middle button (or Shift) drags across · wheel zooms · double click resets · "
      + "red x forward, green y left"
      + (sc ? " · click a point to use it" : "")
      + (props.current.onMarker && mk ? " · drag the point's arrows to offset it" : "")
      + (props.current.onYaw && mk && dialYaw !== null ? " · turn the purple knob: the jaw's heading" : "")
      + (props.current.onJog ? " · drag the tool's arrows (or its ring) to move it, Esc cancels" : ""), 8, h - 8);
  };

  useEffect(() => { draw.current(); });
  useEffect(() => {                                             // the GL layer: the scene, and the arm once its file is here
    let gone = false;
    loadMesh().then((mesh) => {
      if (gone || !glRef.current) return;
      try { glr.current = glSetup(glRef.current, mesh || { groups: [], unit: 0.001 }); } catch (e) {
        glr.current = null; console.warn("arm view gl", e);
      }
      draw.current();
    });
    return () => { gone = true; };
  }, []);
  useEffect(() => {
    const cv = ref.current;
    if (!cv) return;
    const v = view.current;
    /** the handle under the pointer: {who, kind}: an axis (0, 1, 2) within 8 px of its arrow, "xy" within 11 px of
     *  the ring; the marker's before the tool's */
    const handleAt = (/** @type {number} */ x, /** @type {number} */ y) => {
      const dial = giz.current.find((g) => g.who === "dial");
      if (dial && props.current.onYaw && Math.hypot(x - dial.so[0], y - dial.so[1]) < 11) return { who: "dial", kind: "yaw", g: dial };
      const hs = [...giz.current].filter((g) => g.who !== "dial")
        .sort((a, b) => (a.who === "marker" ? -1 : 0) - (b.who === "marker" ? -1 : 0));
      for (const g of hs) {
        if (g.who === "tool" && !props.current.onJog) continue;
        if (g.who === "marker" && !props.current.onMarker) continue;
        if (Math.hypot(x - g.so[0], y - g.so[1]) < 11) return { who: g.who, kind: "xy", g };
        let best = null, bd = 8;
        g.axes.forEach((/** @type {any} */ a, /** @type {number} */ k) => {
          const dx = a.tip[0] - g.so[0], dy = a.tip[1] - g.so[1], L2 = dx * dx + dy * dy || 1;
          const t = Math.max(0, Math.min(1.15, ((x - g.so[0]) * dx + (y - g.so[1]) * dy) / L2));
          const d = Math.hypot(x - (g.so[0] + t * dx), y - (g.so[1] + t * dy));
          if (d < bd) { bd = d; best = k; }
        });
        if (best !== null) return { who: g.who, kind: best, g };
      }
      return null;
    };
    const down = (/** @type {PointerEvent} */ e) => {
      const r = cv.getBoundingClientRect();
      if (e.button === 1 || (e.button === 0 && e.shiftKey)) {  // the middle button (or Shift): drag the view across
        e.preventDefault();
        v.drag = { x: e.clientX, y: e.clientY, pan: [...v.pan], panning: true };
        cv.setPointerCapture(e.pointerId);
        return;
      }
      if (e.button !== 0) return;
      const h = handleAt(e.clientX - r.left, e.clientY - r.top);
      if (h !== null) {
        v.jog = { who: h.who, kind: h.kind, x: e.clientX, y: e.clientY, d: [0, 0, 0], g: h.g };
      } else {
        v.drag = { x: e.clientX, y: e.clientY, yaw: v.yaw, pitch: v.pitch };
      }
      cv.setPointerCapture(e.pointerId);
    };
    /** the drag (px) as a move of the handle's point (m): along an axis, the pointer's motion along its arrow on
     *  screen; across the plane, x and y solved from their two arrows */
    const jogOf = (/** @type {any} */ j, /** @type {number} */ px, /** @type {number} */ py) => {
      const ax = j.g.axes;
      if (j.kind === "xy" || j.kind === "yaw") {
        const [a, b] = [ax[0].per_m, ax[1].per_m], det = a[0] * b[1] - a[1] * b[0];
        if (Math.abs(det) < 1e-3) return [0, 0, 0];
        return [(px * b[1] - py * b[0]) / det, (a[0] * py - a[1] * px) / det, 0];
      }
      const s = ax[j.kind].per_m, n2 = s[0] * s[0] + s[1] * s[1];
      if (n2 < 100) return [0, 0, 0];                           // an axis pointing at the viewer: no drag along it
      const t = (px * s[0] + py * s[1]) / n2;
      return ax[j.kind].e.map((/** @type {number} */ c) => c * t);
    };
    /** a click (not a drag): the scene's point nearest the cursor within 10 px (the nearest to the viewer of those),
     *  projected now with the last draw's view */
    const click = (/** @type {PointerEvent} */ e) => {
      const P = proj.current, cb = props.current.onPick, sc = props.current.scene;
      if (!P || !cb || !sc) return;
      const r = cv.getBoundingClientRect();
      const x = e.clientX - r.left, y = e.clientY - r.top;
      let best = -1, bs = Infinity;
      for (let i = 0; i < sc.flags.length; i++) {
        const f = sc.flags[i];
        if (!(f & 1) || ((f & 2) && !props.current.floor)) continue;
        const s = P([sc.pts[3 * i], sc.pts[3 * i + 1], sc.pts[3 * i + 2]]);
        const d = Math.hypot(s[0] - x, s[1] - y);
        if (d > 10) continue;
        const k = d - 4 * s[2];                                 // nearer the viewer (m) wins a close call
        if (k < bs) { bs = k; best = i; }
      }
      if (best >= 0) cb([sc.pts[3 * best], sc.pts[3 * best + 1], sc.pts[3 * best + 2]], best);
    };
    const move = (/** @type {PointerEvent} */ e) => {
      if (v.jog) {
        v.jog.d = jogOf(v.jog, e.clientX - v.jog.x, e.clientY - v.jog.y).map((x) => Math.round(x * 1000) / 1000);
        if (v.jog.who === "dial") {                             // the knob's place round the point: the heading
          const g = v.jog.g, kx = g.knob[0] + v.jog.d[0] - g.o[0], ky = g.knob[1] + v.jog.d[1] - g.o[1];
          v.jog.yaw = 5 * Math.round((Math.atan2(ky, kx) * 180) / Math.PI / 5);
        }
        draw.current();
        return;
      }
      if (!v.drag) {                                            // over a handle: a hand
        const r = cv.getBoundingClientRect();
        cv.style.cursor = handleAt(e.clientX - r.left, e.clientY - r.top) !== null ? "move" : "grab";
        return;
      }
      if (v.drag.panning) {                                     // the scene follows the pointer
        const w = cv.clientWidth, h = cv.clientHeight, scale = Math.min(w, h) * 1.15 * v.zoom;
        const dx = (e.clientX - v.drag.x) / scale, dy = (e.clientY - v.drag.y) / scale;
        const cy = Math.cos(v.yaw), sy = Math.sin(v.yaw), cp = Math.cos(v.pitch), sp = Math.sin(v.pitch);
        const right = [sy, -cy, 0], upv = [sp * cy, sp * sy, cp];
        v.pan = v.drag.pan.map((/** @type {number} */ p0, /** @type {number} */ k) => p0 - right[k] * dx + upv[k] * dy);
        draw.current();
        return;
      }
      v.yaw = v.drag.yaw - (e.clientX - v.drag.x) * 0.01;
      v.pitch = Math.max(-0.2, Math.min(1.5, v.drag.pitch + (e.clientY - v.drag.y) * 0.01));
      draw.current();
    };
    const up = (/** @type {PointerEvent} */ e) => {
      if (v.jog) {
        const j = v.jog, d = j.d;
        v.jog = null;
        if (j.who === "dial") {
          if (j.yaw !== undefined && props.current.onYaw) props.current.onYaw(j.yaw);
          draw.current();
          return;
        }
        draw.current();
        if (Math.hypot(d[0], d[1], d[2]) < 0.001) return;
        if (j.who === "tool" && props.current.onJog) props.current.onJog(d);
        if (j.who === "marker" && props.current.onMarker) props.current.onMarker([j.g.o[0] + d[0], j.g.o[1] + d[1], j.g.o[2] + d[2]]);
        return;
      }
      if (v.drag && !v.drag.panning && Math.hypot(e.clientX - v.drag.x, e.clientY - v.drag.y) < 4) click(e);
      v.drag = null;
    };
    const cancel = (/** @type {KeyboardEvent} */ e) => { if (e.key === "Escape" && v.jog) { v.jog = null; draw.current(); } };
    const wheel = (/** @type {WheelEvent} */ e) => { e.preventDefault(); v.zoom = Math.max(0.4, Math.min(8, v.zoom * Math.exp(-e.deltaY * 0.001))); draw.current(); };
    const reset = () => { v.yaw = -2.3; v.pitch = 0.45; v.zoom = 1; v.pan = [0, 0, 0]; draw.current(); };
    const noAuto = (/** @type {MouseEvent} */ e) => { if (e.button === 1) e.preventDefault(); };   // no autoscroll
    const resize = () => draw.current();
    cv.addEventListener("pointerdown", down); cv.addEventListener("pointermove", move);
    cv.addEventListener("pointerup", up); cv.addEventListener("wheel", wheel, { passive: false });
    cv.addEventListener("dblclick", reset); window.addEventListener("resize", resize);
    cv.addEventListener("mousedown", noAuto); cv.addEventListener("auxclick", noAuto);
    window.addEventListener("keydown", cancel);
    return () => {
      cv.removeEventListener("pointerdown", down); cv.removeEventListener("pointermove", move);
      cv.removeEventListener("pointerup", up); cv.removeEventListener("wheel", wheel);
      cv.removeEventListener("dblclick", reset); window.removeEventListener("resize", resize);
      cv.removeEventListener("mousedown", noAuto); cv.removeEventListener("auxclick", noAuto);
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
