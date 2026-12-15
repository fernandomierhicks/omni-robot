// @ts-check
/* The map: slam_toolbox's occupancy grid, the lidar, Nav2's path, places, goals and the robot, drawn on a canvas only
   when something changed (requestAnimationFrame). World frame is the robot's fixed frame (map, or odom without one).

   Mouse: wheel zooms; right-drag (or Shift-drag, or any drag when the map isn't for goals) pans.
   Goal mode: press where the robot should go, drag to set its heading, release. Right-click clears.
   Touch: one finger as the left button, two fingers pan and pinch-zoom.
   Rotation (Dec 5, Fernando: orient "north" any way to fit the screen): ⟲ / ⟳ turn the view 15° (Shift: 90°), the
   angle's button puts north back up; one rotation for every map on the page, kept in this browser. */
import { html, useEffect, useRef, useState } from "../vendor/htm-preact-standalone.mjs";
import { store, useStore } from "./ros.js";

const ROBOT_R = 0.217;              // m: the bumper ring (cad/v7)
const ROT_KEY = "console.map.rot";

/** The view's rotation (rad, counter-clockwise: the map's +x drawn that much up from the screen's right), shared by
 *  every map on the page and kept in this browser. */
const rot = { a: (() => { try { return parseFloat(localStorage.getItem(ROT_KEY) || "0") || 0; } catch { return 0; } })(), seq: 0 };

/** @param {number} a rad */
function setRot(a) {
  const k = 2 * Math.PI;
  rot.a = Math.round((((a % k) + k) % k) * 1e6) / 1e6;
  if (rot.a > Math.PI) rot.a -= k;
  rot.seq++;
  try { localStorage.setItem(ROT_KEY, String(rot.a)); } catch { /* */ }
}

/** World -> screen (CSS px) for a view. @param {any} v @param {number} x @param {number} y @returns {number[]} */
function w2s(v, x, y) {
  const c = Math.cos(rot.a), s = Math.sin(rot.a);
  const dx = x - v.cx, dy = y - v.cy;
  return [v.w / 2 + (dx * c - dy * s) * v.scale, v.h / 2 - (dx * s + dy * c) * v.scale];
}

/** Screen (CSS px) -> world. @param {any} v @param {number} sx @param {number} sy */
function s2w(v, sx, sy) {
  const c = Math.cos(rot.a), s = Math.sin(rot.a);
  const rx = (sx - v.w / 2) / v.scale, ry = -(sy - v.h / 2) / v.scale;
  return { x: v.cx + rx * c + ry * s, y: v.cy - rx * s + ry * c };
}

/** Move the view so world point w sits at screen point (sx, sy). @param {any} v @param {{x: number, y: number}} w
 *  @param {number} sx @param {number} sy */
function anchor(v, w, sx, sy) {
  const p = s2w(v, sx, sy);
  v.cx += w.x - p.x; v.cy += w.y - p.y;
}

/** @typedef {{x: number, y: number, yaw: number}} Pose */

/**
 * @param {{
 *   goalMode?: boolean,
 *   pending?: Pose | null,
 *   onGoal?: (p: Pose) => void,
 *   onClear?: () => void,
 *   places?: Record<string, number[]>,
 *   route?: number[][] | null,
 *   marks?: {x: number, y: number, color?: string, label?: string}[],
 *   pendingColor?: string,
 *   hint?: string,
 *   empty?: string,
 *   catchView?: boolean,
 *   zones?: Record<string, number[][]>,
 *   edges?: Record<string, {points: number[][], speed: number, height_mm: number, kind: string}>,
 *   slow?: Record<string, {points: number[][], speed: number}>,
 *   rooms?: Record<string, number[][]>,
 *   draft?: number[][] | null,
 *   draftClosed?: boolean,
 *   pointMode?: boolean,
 *   onPoint?: (p: {x: number, y: number}) => void,
 *   trail?: number[][] | null,
 *   trail2?: number[][] | null,
 *   ghost?: Pose | null,
 *   children?: any,
 * }} p
 */
export function MapView(p) {
  const wrap = useRef(/** @type {HTMLDivElement | null} */ (null));
  const canvas = useRef(/** @type {HTMLCanvasElement | null} */ (null));
  const props = useRef(p);
  props.current = p;
  const [follow, setFollow] = useState(true);
  const view = useRef({ cx: 0, cy: 0, scale: 50, fitted: false, follow: true, dirty: true, mapSeq: -1, mapKey: "",
    refitUntil: 0, fitSeq: -1, setFollow: /** @type {any} */ (null),
    img: /** @type {HTMLCanvasElement | null} */ (null), floorImg: /** @type {HTMLCanvasElement | null} */ (null),
    floorSeq: -1, w: 0, h: 0, drag: /** @type {any} */ (null),
    pointers: new Map(), colors: /** @type {Record<string, string>} */ ({}), rotSeq: rot.seq });
  view.current.follow = follow;
  view.current.setFollow = setFollow;
  const s = useStore("map", "status");
  const [, setRotShown] = useState(rot.a);

  useEffect(() => {
    const v = view.current;
    const cv = /** @type {HTMLCanvasElement} */ (canvas.current);
    const css = getComputedStyle(document.documentElement);
    for (const k of ["map-bg", "map-unknown", "map-free", "map-wall", "map-grid", "map-scan", "map-robot", "map-plan",
      "map-goal", "map-pending", "map-place", "map-ball", "text", "dim", "blue", "green", "red", "orange", "yellow",
      "surface"]) {
      v.colors[k] = css.getPropertyValue(`--${k}`).trim();
    }
    const ro = new ResizeObserver(() => {
      const r = cv.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      cv.width = Math.max(1, Math.round(r.width * dpr));
      cv.height = Math.max(1, Math.round(r.height * dpr));
      v.w = r.width; v.h = r.height; v.dirty = true;
    });
    ro.observe(cv);
    // redraw when the robot sent something new (a reference check per frame) or the view moved
    let raf = 0;
    let last = { map: null, scan: null, plan: null, status: null, floor: null };
    const loop = () => {
      if (v.rotSeq !== rot.seq) { v.rotSeq = rot.seq; v.dirty = true; }     // another map on the page turned
      if (last.map !== store.map || last.scan !== store.scan || last.plan !== store.plan || last.status !== store.status
          || last.floor !== store.floor) {
        last = { map: store.map, scan: store.scan, plan: store.plan, status: store.status, floor: store.floor };
        v.dirty = true;
      }
      if (v.dirty) { v.dirty = false; draw(cv, v, props.current); }
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    return () => { cancelAnimationFrame(raf); ro.disconnect(); };
  }, []);

  useEffect(() => { view.current.dirty = true; });

  // -- input ---------------------------------------------------------------------------------------------------
  /** @param {number} sx @param {number} sy */
  const toWorld = (sx, sy) => s2w(view.current, sx, sy);
  /** @param {PointerEvent} e */
  const local = (e) => {
    const r = /** @type {HTMLCanvasElement} */ (canvas.current).getBoundingClientRect();
    return { sx: e.clientX - r.left, sy: e.clientY - r.top };
  };
  /** @param {any} e */
  const down = (e) => {
    const v = view.current;
    const cv = /** @type {HTMLCanvasElement} */ (canvas.current);
    cv.setPointerCapture(e.pointerId);
    const { sx, sy } = local(e);
    v.pointers.set(e.pointerId, { sx, sy });
    if (v.pointers.size === 2) {            // second finger: pinch / pan, drop any goal in progress
      v.drag = { kind: "pinch", ...pinchState(v) };
      return;
    }
    const goal = props.current.goalMode && e.button === 0 && !e.shiftKey;
    if (goal) {
      const w = toWorld(sx, sy);
      v.drag = { kind: "goal", x: w.x, y: w.y, sx, sy, yaw: null };
    } else if (e.button === 2 && (props.current.goalMode || props.current.pointMode)) {
      v.drag = { kind: "pan", sx, sy, moved: false, clear: true };
    } else {
      v.drag = { kind: "pan", sx, sy, moved: false, point: !!props.current.pointMode && e.button === 0 };
    }
  };
  /** @param {any} e */
  const move = (e) => {
    const v = view.current;
    if (!v.pointers.has(e.pointerId)) return;
    const { sx, sy } = local(e);
    v.pointers.set(e.pointerId, { sx, sy });
    const d = v.drag;
    if (!d) return;
    if (d.kind === "pinch" && v.pointers.size >= 2) {
      const now = pinchState(v);
      v.scale = clampScale(d.scale * now.dist / Math.max(1, d.dist));
      anchor(v, d.world, now.mx, now.my);
      stopFollow();
    } else if (d.kind === "pan") {
      if (Math.hypot(sx - d.sx, sy - d.sy) > 3) d.moved = true;
      anchor(v, s2w(v, d.sx, d.sy), sx, sy);
      d.sx = sx; d.sy = sy;
      if (d.moved) stopFollow();
    } else if (d.kind === "goal") {
      if (Math.hypot(sx - d.sx, sy - d.sy) > 12) {
        const w = toWorld(sx, sy);
        d.yaw = Math.atan2(w.y - d.y, w.x - d.x);
      }
    }
    v.dirty = true;
  };
  /** @param {any} e */
  const up = (e) => {
    const v = view.current;
    v.pointers.delete(e.pointerId);
    const d = v.drag;
    if (d && d.kind === "goal" && v.pointers.size === 0) {
      let yaw = d.yaw;
      if (yaw === null) {                  // a plain click: face the way it will drive
        const r = store.status?.pose;
        yaw = r ? Math.atan2(d.y - r.y, d.x - r.x) : 0;
      }
      props.current.onGoal?.({ x: d.x, y: d.y, yaw });
    } else if (d && d.kind === "pan" && d.clear && !d.moved) {
      props.current.onClear?.();
    } else if (d && d.kind === "pan" && d.point && !d.moved) {        // point mode: a click adds a point
      const { sx, sy } = local(e);
      props.current.onPoint?.(toWorld(sx, sy));
    }
    v.drag = v.pointers.size >= 2 ? { kind: "pinch", ...pinchState(v) } : null;
    v.dirty = true;
  };
  /** @param {any} e */
  const wheel = (e) => {
    e.preventDefault();
    const v = view.current;
    const { sx, sy } = local(e);
    const w = toWorld(sx, sy);
    v.scale = clampScale(v.scale * Math.exp(-e.deltaY * 0.0015));
    anchor(v, w, sx, sy);
    stopFollow();
    v.dirty = true;
  };
  const stopFollow = () => { view.current.refitUntil = 0; if (view.current.follow) { view.current.follow = false; setFollow(false); } };
  const fit = () => { view.current.fitted = false; view.current.dirty = true; setFollow(false); view.current.follow = false; fitMap(view.current); };
  /** @param {number} k */
  const zoom = (k) => { const v = view.current; v.scale = clampScale(v.scale * k); v.dirty = true; };
  /** @param {number} deg counter-clockwise @param {any} e */
  const turn = (deg, e) => {
    setRot(rot.a + (e?.shiftKey ? Math.sign(deg) * 90 : deg) * Math.PI / 180);
    setRotShown(rot.a);
    view.current.dirty = true;
  };
  const rotDeg = Math.round(rot.a * 180 / Math.PI);

  const hasPose = !!s.status?.pose || ((s.status?.slam?.mode === "localization" || s.status?.slam?.busy) && Array.isArray(s.status?.slam?.start));
  return html`<div class="map" ref=${wrap}>
    <canvas ref=${canvas} onPointerDown=${down} onPointerMove=${move} onPointerUp=${up} onPointerCancel=${up}
      onWheel=${wheel} onContextMenu=${(/** @type {any} */ e) => e.preventDefault()}></canvas>
    ${p.hint && html`<div class="hintline">${p.hint}</div>`}
    ${!hasPose && html`<div class="empty">${p.empty || "Waiting for the robot's position..."}</div>`}
    <div class="tools">
      <button class=${follow ? "btn on" : "btn"} title="Keep the robot in the middle"
        onClick=${() => { const n = !follow; setFollow(n); view.current.follow = n; view.current.dirty = true; }}>Follow</button>
      <button class="btn" title="Show the whole map" onClick=${fit} disabled=${!s.map}>Fit</button>
      <button class="btn" title="Zoom in" onClick=${() => zoom(1.4)}>+</button>
      <button class="btn" title="Zoom out" onClick=${() => zoom(1 / 1.4)}>−</button>
      <button class="btn" title="Turn the map left 15° (Shift: 90°)" onClick=${(/** @type {any} */ e) => turn(15, e)}>⟲</button>
      <button class="btn" title="Turn the map right 15° (Shift: 90°)" onClick=${(/** @type {any} */ e) => turn(-15, e)}>⟳</button>
      ${rotDeg !== 0 && html`<button class="btn on" title="Turned ${rotDeg}°: click for north up again" onClick=${() => turn(-rotDeg, null)}>${rotDeg > 0 ? "+" : ""}${rotDeg}°</button>`}
    </div>
    ${p.children}
  </div>`;
}

/** @param {number} s */
const clampScale = (s) => Math.min(600, Math.max(5, s));

/** @param {any} v */
function pinchState(v) {
  const [a, b] = [...v.pointers.values()];
  const mx = (a.sx + b.sx) / 2, my = (a.sy + b.sy) / 2;
  return { dist: Math.hypot(a.sx - b.sx, a.sy - b.sy), scale: v.scale, mx, my, world: s2w(v, mx, my) };
}

/** @param {any} v */
function fitMap(v) {
  const m = store.map;
  if (!m || !v.w) return false;
  const i = m.info;
  const W = i.width * i.resolution, H = i.height * i.resolution;
  v.cx = i.origin.position.x + W / 2;
  v.cy = i.origin.position.y + H / 2;
  const c = Math.abs(Math.cos(rot.a)), s = Math.abs(Math.sin(rot.a));     // the turned map's bounding box
  v.scale = clampScale(0.92 * Math.min(v.w / (W * c + H * s), v.h / (W * s + H * c)));
  v.fitted = true;
  return true;
}

/** The grid as an image, built once per map message, in the theme's unknown / free / wall colours.
 *  @param {any} m @param {Record<string, string>} c */
function mapImage(m, c) {
  const { width: w, height: h } = m.info;
  const cv = document.createElement("canvas");
  cv.width = w; cv.height = h;
  const ctx = /** @type {CanvasRenderingContext2D} */ (cv.getContext("2d"));
  const img = ctx.createImageData(w, h);
  const rgb = (/** @type {string} */ hex) => [1, 3, 5].map((k) => parseInt(hex.slice(k, k + 2), 16));
  const free = rgb(c["map-free"]), wall = rgb(c["map-wall"]), unk = rgb(c["map-unknown"]);
  const data = m.data;
  for (let j = 0; j < h; j++) {
    const row = (h - 1 - j) * w;           // grid row 0 is at the origin (bottom): flip
    for (let i = 0; i < w; i++) {
      const v = data[j * w + i];
      const o = (row + i) * 4;
      const col = v < 0 ? unk : v >= 65 ? wall : free;
      img.data[o] = col[0]; img.data[o + 1] = col[1]; img.data[o + 2] = col[2]; img.data[o + 3] = 255;
    }
  }
  ctx.putImageData(img, 0, 0);
  return cv;
}

/** The D435's height map (/floor_obstacles/classes: class x 20) as an image: obstacles red, drops purple, low things
 *  orange, steps faint yellow, faded marks faint red; floor and unknown transparent, so the lidar's map shows through.
 *  The height map keeps an obstacle until the camera sees the floor there again, the lidar sees through it or the robot
 *  drives over it (Dec 4); one away from the walls unseen for fade_time fades (Nav2 may cross it to look again).
 *  @param {any} m @param {Record<string, string>} c */
function floorImage(m, c) {
  const { width: w, height: h } = m.info;
  const cv = document.createElement("canvas");
  cv.width = w; cv.height = h;
  const ctx = /** @type {CanvasRenderingContext2D} */ (cv.getContext("2d"));
  const img = ctx.createImageData(w, h);
  const rgb = (/** @type {string} */ hex) => [1, 3, 5].map((k) => parseInt(hex.slice(k, k + 2), 16));
  /** @type {Record<number, number[]>} rgba by class x 20 */
  const col = { 40: [...rgb(c["yellow"] || "#ffd54f"), 60], 60: [...rgb(c["orange"] || "#ff9800"), 220],
    80: [...rgb(c["red"] || "#ff5252"), 255], 100: [176, 82, 255, 255], 120: [...rgb(c["red"] || "#ff5252"), 90] };
  const data = m.data;
  for (let j = 0; j < h; j++) {
    const row = (h - 1 - j) * w;
    for (let i = 0; i < w; i++) {
      const k = col[data[j * w + i]];
      if (!k) continue;
      const o = (row + i) * 4;
      img.data[o] = k[0]; img.data[o + 1] = k[1]; img.data[o + 2] = k[2]; img.data[o + 3] = k[3];
    }
  }
  ctx.putImageData(img, 0, 0);
  return cv;
}

/** @param {HTMLCanvasElement} cv @param {any} v @param {any} p */
function draw(cv, v, p) {
  const ctx = /** @type {CanvasRenderingContext2D} */ (cv.getContext("2d"));
  const dpr = window.devicePixelRatio || 1;
  const c = v.colors;
  const st = store.status;
  const slam = st?.slam;
  // Localizing on a loaded map before slam_toolbox has matched a scan (no map -> odom yet): the map is still drawn, and
  // the robot is shown where it was told it is (the map's start, or Set position), dashed, until the match comes
  const assumed = (slam?.mode === "localization" || slam?.busy) && st?.pose?.frame !== "map" && Array.isArray(slam.start);
  const pose = assumed ? { x: slam.start[0], y: slam.start[1], yaw: slam.start[2], frame: "map", assumed: true } : st?.pose;
  const frame = pose?.frame || "map";
  if (store.map && v.mapSeq !== store.mapSeq) { v.img = mapImage(store.map, c); v.mapSeq = store.mapSeq; }
  // a different map (New map, Load): show all of it, for the 20 s its first messages take to arrive
  const key = `${slam?.mode}|${slam?.map}`;
  if (key !== v.mapKey) {
    v.mapKey = key; v.fitted = false;
    if (slam?.mode === "localization") { v.refitUntil = performance.now() + 20000; v.follow = false; v.setFollow?.(false); }
  }
  if (store.map && frame === "map" && (!v.fitted || (v.refitUntil > performance.now() && v.fitSeq !== store.mapSeq))) {
    fitMap(v); v.fitSeq = store.mapSeq;
  }
  if (v.follow && pose) { v.cx = pose.x; v.cy = pose.y; }
  else if (!v.fitted && pose && !store.map) { v.cx = pose.x; v.cy = pose.y; v.fitted = true; }

  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = c["map-bg"];
  ctx.fillRect(0, 0, v.w, v.h);
  /** @param {number} x @param {number} y */
  const S = (x, y) => w2s(v, x, y);
  const ra = rot.a;                        // a world heading is drawn this much more counter-clockwise
  /** An image whose top-left corner is world (x0, y1), w x h m, drawn turned with the view. @param {any} img */
  const worldImage = (img, x0, y1, w, h) => {
    ctx.save();
    ctx.translate(v.w / 2, v.h / 2); ctx.rotate(-ra);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(img, (x0 - v.cx) * v.scale, -(y1 - v.cy) * v.scale, w * v.scale, h * v.scale);
    ctx.restore();
  };

  // 1 m grid (always: the catch field has no map)
  const step = v.scale < 12 ? 5 : 1;
  ctx.strokeStyle = c["map-grid"]; ctx.lineWidth = 1;
  ctx.beginPath();
  const rr = Math.hypot(v.w, v.h) / 2 / v.scale;            // the view's reach in any direction (it may be turned)
  const x0 = Math.floor((v.cx - rr) / step) * step, x1 = v.cx + rr;
  const y0 = Math.floor((v.cy - rr) / step) * step, y1 = v.cy + rr;
  for (let x = x0; x <= x1; x += step) { ctx.moveTo(...S(x, y0)); ctx.lineTo(...S(x, y1)); }
  for (let y = y0; y <= y1; y += step) { ctx.moveTo(...S(x0, y)); ctx.lineTo(...S(x1, y)); }
  ctx.stroke();

  if (v.img && frame === "map") {
    const i = store.map.info;
    worldImage(v.img, i.origin.position.x, i.origin.position.y + i.height * i.resolution, i.width * i.resolution,
      i.height * i.resolution);
  }
  // the D435's obstacles over it (only while the height map runs: its classes came in the last 10 s)
  const fl = store.floor;
  if (fl && frame === "map" && performance.now() - store.tFloor < 10000) {
    if (v.floorSeq !== store.floorSeq) { v.floorImg = floorImage(fl, c); v.floorSeq = store.floorSeq; }
    const i = fl.info;
    worldImage(v.floorImg, i.origin.position.x, i.origin.position.y + i.height * i.resolution, i.width * i.resolution,
      i.height * i.resolution);
  }

  const plan = store.plan;
  if (plan && plan.frame === frame && plan.xy.length >= 4 && ["GOTO", "EXPLORE", "PATROL"].includes(st?.mission)) {
    ctx.strokeStyle = c["map-plan"]; ctx.lineWidth = 2.5; ctx.setLineDash([]);
    ctx.beginPath();
    for (let k = 0; k < plan.xy.length; k += 2) { const [sx, sy] = S(plan.xy[k], plan.xy[k + 1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); }
    ctx.stroke();
  }

  const scan = store.scan;
  if (scan && scan.frame === frame) {
    ctx.fillStyle = c["map-scan"];
    const r = Math.max(1.2, Math.min(3, v.scale * 0.025));
    for (let k = 0; k < scan.xy.length; k += 2) { const [sx, sy] = S(scan.xy[k], scan.xy[k + 1]); ctx.fillRect(sx - r / 2, sy - r / 2, r, r); }
  }

  // the house's doors (status.doors, Nov 28): the doorway's line, by what the lidar last saw: shut (red, a no-go strip
  // for Nav2), ajar (orange), open (green, dashed), not yet seen (grey, dashed)
  if (frame === "map" && st?.doors) {
    ctx.font = "10px Segoe UI, system-ui, sans-serif";
    for (const [name, d] of Object.entries(st.doors)) {
      const col = { shut: c["red"], ajar: c["orange"], open: c["green"] }[d.state] || c["dim"];
      const [ax, ay] = S(d.hinge[0], d.hinge[1]);
      const [bx, by] = S(d.shut[0], d.shut[1]);
      ctx.strokeStyle = col; ctx.lineWidth = d.state === "shut" ? 4 : 2;
      ctx.setLineDash(d.state === "shut" || d.state === "ajar" ? [] : [4, 4]);
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke(); ctx.setLineDash([]);
      if (d.state !== "unknown" && v.scale > 25) {
        ctx.fillStyle = col;
        ctx.fillText(`${name}: ${d.state}`, (ax + bx) / 2 + 4, (ay + by) / 2 - 4);
      }
    }
  }
  // the Map edit tab's rooms (blue, named), slow zones (yellow), no-go zones (red) and floor edges (orange: a slow band
  // either side)
  if (frame === "map") {
    /** @param {number[][]} poly */
    const outline = (poly) => {
      ctx.beginPath();
      poly.forEach((q, k) => { const [sx, sy] = S(q[0], q[1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
      ctx.closePath();
    };
    /** @param {number[][]} poly @returns {number[]} */
    const middle = (poly) => S(poly.reduce((a, q) => a + q[0], 0) / poly.length, poly.reduce((a, q) => a + q[1], 0) / poly.length);
    for (const [name, poly] of Object.entries(p.rooms || {})) {
      outline(poly);
      ctx.fillStyle = c["blue"]; ctx.globalAlpha = 0.07; ctx.fill(); ctx.globalAlpha = 1;
      ctx.strokeStyle = c["blue"]; ctx.lineWidth = 1.5; ctx.setLineDash([5, 4]); ctx.stroke(); ctx.setLineDash([]);
      const [mx, my] = middle(poly);
      ctx.font = "600 13px Segoe UI, system-ui, sans-serif"; ctx.textAlign = "center";
      ctx.fillStyle = c["blue"]; ctx.fillText(name, mx, my); ctx.textAlign = "left";
    }
    ctx.font = "11px Segoe UI, system-ui, sans-serif";
    for (const [name, z] of Object.entries(p.slow || {})) {
      outline(z.points);
      ctx.fillStyle = c["yellow"]; ctx.globalAlpha = 0.18; ctx.fill(); ctx.globalAlpha = 1;
      ctx.strokeStyle = c["yellow"]; ctx.lineWidth = 2; ctx.stroke();
      const [lx, ly] = S(z.points[0][0], z.points[0][1]);
      ctx.fillStyle = c["yellow"]; ctx.fillText(`slow ${z.speed} m/s: ${name}`, lx + 4, ly - 4);
    }
    for (const [name, poly] of Object.entries(p.zones || {})) {
      ctx.beginPath();
      poly.forEach((q, k) => { const [sx, sy] = S(q[0], q[1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
      ctx.closePath();
      ctx.fillStyle = c["red"]; ctx.globalAlpha = 0.22; ctx.fill(); ctx.globalAlpha = 1;
      ctx.strokeStyle = c["red"]; ctx.lineWidth = 2; ctx.stroke();
      const [lx, ly] = S(poly[0][0], poly[0][1]);
      ctx.fillStyle = c["red"]; ctx.fillText(`no-go: ${name}`, lx + 4, ly - 4);
    }
    for (const [name, e] of Object.entries(p.edges || {})) {
      ctx.strokeStyle = c["orange"]; ctx.lineWidth = Math.max(4, 0.7 * v.scale); ctx.lineCap = "round";
      ctx.beginPath();
      e.points.forEach((q, k) => { const [sx, sy] = S(q[0], q[1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
      ctx.globalAlpha = 0.25; ctx.stroke(); ctx.globalAlpha = 1;          // the slow band: 35 cm either side
      ctx.lineWidth = 3; ctx.stroke(); ctx.lineCap = "butt";
      const [lx, ly] = S(e.points[0][0], e.points[0][1]);
      ctx.fillStyle = c["orange"]; ctx.fillText(`${name} (${e.kind}, ${e.height_mm} mm, ${e.speed} m/s)`, lx + 6, ly - 6);
    }
    if (p.draft && p.draft.length) {
      ctx.strokeStyle = c["blue"]; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
      ctx.beginPath();
      p.draft.forEach((q, k) => { const [sx, sy] = S(q[0], q[1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
      if (p.draftClosed && p.draft.length > 2) ctx.closePath();
      ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = c["blue"];
      for (const q of p.draft) { const [sx, sy] = S(q[0], q[1]); ctx.beginPath(); ctx.arc(sx, sy, 4, 0, 2 * Math.PI); ctx.fill(); }
    }
  }
  // the Logbook's replay: where the robot drove, and where it was at the slider's time
  if (p.trail && p.trail.length > 1) {
    ctx.strokeStyle = c["green"]; ctx.globalAlpha = 0.6; ctx.lineWidth = 2;
    ctx.beginPath();
    p.trail.forEach((q, k) => { const [sx, sy] = S(q[0], q[1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
    ctx.stroke(); ctx.globalAlpha = 1;
  }
  // a second path to compare against the first (the VIO page: VIO's path, dashed orange, beside SLAM's)
  if (p.trail2 && p.trail2.length > 1) {
    ctx.strokeStyle = c["orange"]; ctx.globalAlpha = 0.85; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
    ctx.beginPath();
    p.trail2.forEach((q, k) => { const [sx, sy] = S(q[0], q[1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
    ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
  }
  if (p.ghost) arrow(ctx, S, p.ghost, c["green"], v.scale, true);

  if (p.places && frame === "map") {
    ctx.font = "12px Segoe UI, system-ui, sans-serif";
    for (const [name, q] of Object.entries(p.places)) {
      const [sx, sy] = S(q[0], q[1]);
      ctx.fillStyle = c["map-place"];
      ctx.beginPath(); ctx.arc(sx, sy, 4, 0, 2 * Math.PI); ctx.fill();
      ctx.fillText(name, sx + 7, sy - 6);
    }
  }

  if (p.route && p.route.length && frame === "map") {
    ctx.strokeStyle = c["map-place"]; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
    ctx.beginPath();
    p.route.forEach((/** @type {number[]} */ q, /** @type {number} */ k) => { const [sx, sy] = S(q[0], q[1]); k ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
    ctx.stroke(); ctx.setLineDash([]);
    ctx.font = "bold 11px Segoe UI, system-ui, sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
    p.route.forEach((/** @type {number[]} */ q, /** @type {number} */ k) => {
      const [sx, sy] = S(q[0], q[1]);
      ctx.fillStyle = c["map-place"]; ctx.beginPath(); ctx.arc(sx, sy, 9, 0, 2 * Math.PI); ctx.fill();
      ctx.strokeStyle = c["map-place"]; ctx.beginPath(); ctx.moveTo(sx, sy);
      ctx.lineTo(sx + Math.cos((q[2] || 0) + ra) * 18, sy - Math.sin((q[2] || 0) + ra) * 18); ctx.stroke();
      ctx.fillStyle = c["map-bg"]; ctx.fillText(String(k + 1), sx, sy + 0.5);
    });
    ctx.textAlign = "start"; ctx.textBaseline = "alphabetic";
  }
  for (const m of p.marks || []) {
    const [sx, sy] = S(m.x, m.y);
    const mc = c[m.color || "dim"] || m.color;
    ctx.strokeStyle = mc; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(sx, sy, 6, 0, 2 * Math.PI); ctx.stroke();
    if (m.label) { ctx.fillStyle = mc; ctx.font = "11px Segoe UI, system-ui, sans-serif"; ctx.fillText(m.label, sx + 9, sy - 7); }
  }

  const pc = c[p.pendingColor || "map-pending"] || p.pendingColor;
  if (st?.goal && frame === "map") arrow(ctx, S, st.goal, c["map-goal"], v.scale, false);
  if (p.pending && frame === "map") arrow(ctx, S, p.pending, pc, v.scale, true);
  const d = v.drag;
  if (d && d.kind === "goal") arrow(ctx, S, { x: d.x, y: d.y, yaw: d.yaw ?? 0 }, pc, v.scale, true, d.yaw === null);

  if (p.catchView && st?.catch) {
    const t = st.catch.target;
    if (t) arrow(ctx, S, { x: t[0], y: t[1], yaw: t[2] }, c["blue"], v.scale, true);
    const b = st.catch.ball;
    if (b) {
      const [sx, sy] = S(b[0], b[1]);
      ctx.fillStyle = c["map-ball"];
      ctx.beginPath(); ctx.arc(sx, sy, Math.max(4, 0.037 * v.scale), 0, 2 * Math.PI); ctx.fill();
      ctx.fillStyle = c["text"]; ctx.font = "11px Segoe UI, system-ui, sans-serif";
      ctx.fillText(`${b[2].toFixed(1)} m up`, sx + 8, sy + 4);
    }
  }

  if (pose) {
    const [sx, sy] = S(pose.x, pose.y);
    const r = Math.max(6, ROBOT_R * v.scale);
    ctx.lineWidth = 2; ctx.strokeStyle = c["map-robot"];
    if (pose.assumed) {                     // where it was told, not yet found by the scan matcher
      ctx.setLineDash([3, 5]); ctx.globalAlpha = 0.7;
      ctx.fillStyle = c["yellow"]; ctx.font = "11px Segoe UI, system-ui, sans-serif";
      ctx.fillText("assumed position: finding it...", sx + r + 4, sy - r);
    }
    if (pose.stale) {                       // no odometry from the MCU: where the estimate guesses, not where it is
      ctx.setLineDash([4, 4]); ctx.globalAlpha = 0.5;
      ctx.fillStyle = c["red"]; ctx.font = "11px Segoe UI, system-ui, sans-serif";
      ctx.fillText("position stale (MCU silent)", sx + r + 4, sy - r);
    }
    ctx.fillStyle = "rgba(0, 230, 118, 0.18)";
    ctx.beginPath(); ctx.arc(sx, sy, r, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(sx + Math.cos(pose.yaw + ra) * r * 1.5, sy - Math.sin(pose.yaw + ra) * r * 1.5); ctx.stroke();
    ctx.setLineDash([]); ctx.globalAlpha = 1;
  }

  // scale bar
  const m = niceLength(80 / v.scale);
  ctx.strokeStyle = c["dim"]; ctx.fillStyle = c["dim"]; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(12, v.h - 14); ctx.lineTo(12 + m * v.scale, v.h - 14); ctx.stroke();
  ctx.font = "11px Segoe UI, system-ui, sans-serif";
  ctx.fillText(`${m < 1 ? m * 100 + " cm" : m + " m"}  (${frame})`, 12, v.h - 20);
  if (Math.abs(ra) > 1e-3) {               // turned: where the map's north (+y) points
    const cx = v.w - 22, cy = v.h - 26, ux = -Math.sin(ra), uy = -Math.cos(ra);
    ctx.strokeStyle = c["dim"]; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(cx - ux * 10, cy - uy * 10); ctx.lineTo(cx + ux * 10, cy + uy * 10); ctx.stroke();
    ctx.beginPath(); ctx.arc(cx + ux * 10, cy + uy * 10, 2.5, 0, 2 * Math.PI); ctx.fill();
    ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillText("N", cx + ux * 19, cy + uy * 19);
    ctx.textAlign = "start"; ctx.textBaseline = "alphabetic";
  }
}

/** @param {number} x */
function niceLength(x) {
  for (const n of [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50]) if (n >= x) return n;
  return 100;
}

/** @param {CanvasRenderingContext2D} ctx @param {any} S @param {Pose} g @param {string} col @param {number} scale
 *  @param {boolean} dashed @param {boolean} [noHead] */
function arrow(ctx, S, g, col, scale, dashed, noHead = false) {
  const [sx, sy] = S(g.x, g.y);
  const L = Math.max(22, 0.45 * scale);
  ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 2.5;
  ctx.setLineDash(dashed ? [5, 4] : []);
  ctx.beginPath(); ctx.arc(sx, sy, Math.max(5, ROBOT_R * scale), 0, 2 * Math.PI); ctx.stroke();
  ctx.setLineDash([]);
  if (noHead) return;
  const ex = sx + Math.cos(g.yaw + rot.a) * L, ey = sy - Math.sin(g.yaw + rot.a) * L;
  ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey); ctx.stroke();
  const a = Math.atan2(ey - sy, ex - sx);
  ctx.beginPath(); ctx.moveTo(ex, ey);
  ctx.lineTo(ex - 10 * Math.cos(a - 0.45), ey - 10 * Math.sin(a - 0.45));
  ctx.lineTo(ex - 10 * Math.cos(a + 0.45), ey - 10 * Math.sin(a + 0.45));
  ctx.closePath(); ctx.fill();
}
