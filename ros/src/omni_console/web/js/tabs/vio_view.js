// @ts-check
/* The VIO page's camera viewer (design.md 4.15, proposal): what the forward pair sees, with annotations you switch on
   and off. omni_vio's vio_view analyses a frame pair (at most 10 a second, only while this viewer is open) and
   publishes the two frames as JPEG (/vio/view/{left,right}/compressed, through web_video_server, never rosbridge) and,
   right after them, the frame's overlay (/vio/view/overlay, JSON). The page draws the overlay over the frames:

     Corners    FAST corners at OpenVINS's threshold on the image as it prepares it (equalized): where there is texture
     Tracks     the viewer's KLT tracks on the left image, yellow when new, green after ~2 s; Trails: their last 12 frames
     Stereo     each track found in the right image: kept (green; the line across in Both) or rejected (red: off the
                epipolar line, a bad depth, not found) — the pair's calibration at a glance
     VIO        OpenVINS's own features projected from its pose: magenta + used in the last update (MSCKF), cyan
                squares in its state (SLAM). Lined up on the corners they came from when its pose and extrinsics are right
     Grid       cells with no track shaded: where the image gives nothing
     HUD        VIO's health and counts on the frame

   Freeze (Space) keeps the last 3 s of frames with their overlays: step them with ◀ ▶ (the arrow keys) and hover a mark
   for its id, age and depth. The frames and the overlay leave the node together; they can arrive ~0.1 s apart
   (web_video_server and rosbridge), so the live overlay may lag the picture a little: freeze for exact frames. */
import { html, useEffect, useRef, useState } from "../../vendor/htm-preact-standalone.mjs";
import { act, useTopic } from "../ros.js";
import { streamUrl } from "./vision.js";

const RING = 30;                         // frames kept for Freeze (3 s at 10 Hz)
const TRAIL = 12;                        // frames of trail
const LAYERS = [                         // [id, label, colour, tip]
  ["corners", "Corners", "var(--dim)", "FAST corners at OpenVINS's threshold on its equalized image: texture there is to track"],
  ["tracks", "Tracks", "var(--yellow)", "The viewer's KLT tracks on the left image: yellow new, green old"],
  ["trails", "Trails", "var(--green)", "Each track's last 12 frames"],
  ["stereo", "Stereo", "var(--green)", "Tracks found in the right image on their epipolar line (the line across in Both)"],
  ["rejected", "Rejected", "var(--red)", "Stereo matches rejected: off the epipolar line, a bad depth, not found"],
  ["vio", "VIO features", "magenta", "OpenVINS's features projected from its pose: + MSCKF (last update), □ SLAM (in its state)"],
  ["grid", "Grid", "var(--orange)", "Cells of the left image with no track"],
  ["hud", "HUD", "var(--text)", "VIO's health and counts on the frame"],
];
const DEFAULT = { corners: false, tracks: true, trails: true, stereo: true, rejected: true, vio: true, grid: false, hud: true };
const KEY = "console.vio.layers";
const WHY = { 1: "off the epipolar line", 2: "bad depth", 3: "not found in the right image" };

function loadLayers() {
  try { return { ...DEFAULT, ...JSON.parse(localStorage.getItem(KEY) || "{}") }; } catch { return { ...DEFAULT }; }
}

/** The node's flat arrays (omni_vio.view: pixels in tenths, depths in cm) as rows: tracks [id, u, v, age], stereo
 *  [id, u, v, code, depth m | null] (one per track), vio sides [u, v, depth m]. @param {any} ov */
function decode(ov) {
  const rows = (/** @type {number[]} */ a, /** @type {number} */ n) => {
    const out = [];
    for (let i = 0; i + n <= (a || []).length; i += n) out.push(a.slice(i, i + n));
    return out;
  };
  const tracks = rows(ov.tracks, 4).map((t) => [t[0], t[1] / 10, t[2] / 10, t[3]]);
  const stereo = ov.stereo ? rows(ov.stereo, 4).map((s, i) => [tracks[i]?.[0], s[0] / 10, s[1] / 10, s[2], s[3] >= 0 ? s[3] / 100 : null]) : null;
  /** @type {Record<string, any>} */
  const vio = {};
  for (const [k, sides] of Object.entries(ov.vio || {})) {
    vio[k] = { l: rows(sides.l, 3).map((p) => [p[0] / 10, p[1] / 10, p[2] / 100]), r: rows(sides.r, 3).map((p) => [p[0] / 10, p[1] / 10, p[2] / 100]) };
  }
  return { ...ov, tracks, stereo, vio: ov.vio ? vio : null };
}

/** @param {number} age */
const ageColour = (age) => `hsl(${Math.round(55 + Math.min(age, 20) * 4.5)}, 95%, 55%)`;

/** Copy what an <img> shows now (an MJPEG stream's current frame) into a canvas; null when it has nothing yet.
 *  @param {HTMLImageElement | null} img */
function snap(img) {
  if (!img || !img.naturalWidth) return null;
  const c = document.createElement("canvas");
  c.width = img.naturalWidth;
  c.height = img.naturalHeight;
  const g = c.getContext("2d");
  if (!g) return null;
  try { g.drawImage(img, 0, 0); } catch { return null; }
  return c;
}

/** A frozen frame: the snapshot copied into a visible canvas. @param {{src: HTMLCanvasElement | null}} p */
function Frozen({ src }) {
  const ref = useRef(/** @type {HTMLCanvasElement | null} */ (null));
  useEffect(() => {
    const c = ref.current;
    if (!c || !src) return;
    c.width = src.width;
    c.height = src.height;
    c.getContext("2d")?.drawImage(src, 0, 0);
  }, [src]);
  return src ? html`<canvas ref=${ref} style="width: 100%; display: block" />`
    : html`<div class="dim" style="aspect-ratio: 16 / 10; display: grid; place-items: center">no picture kept</div>`;
}

/** The overlay's marks for one camera. @param {{ov: any, side: "l" | "r", ox: number, L: any, trails: Map<number, number[][]>,
 *  both: boolean}} p */
function Marks({ ov, side, ox, L, trails, both }) {
  const out = [];
  const st = new Map((ov.stereo || []).map((/** @type {any[]} */ s) => [s[0], s]));
  if (L.grid && side === "l" && ov.grid) {
    const rows = ov.grid.length, cols = ov.grid[0].length, cw = ov.w / cols, ch = ov.h / rows;
    ov.grid.forEach((/** @type {number[]} */ row, /** @type {number} */ r) => row.forEach((n, c) => {
      out.push(html`<rect x=${ox + c * cw} y=${r * ch} width=${cw} height=${ch}
        style=${`fill: ${n ? "transparent" : "color-mix(in srgb, var(--orange) 16%, transparent)"}; stroke: color-mix(in srgb, var(--orange) 45%, transparent); stroke-width: 1`}
        vector-effect="non-scaling-stroke"><title>${n} tracks</title></rect>`);
    }));
  }
  const cs = side === "l" ? ov.corners_l : ov.corners_r;
  if (L.corners && cs) {
    let d = "";
    for (let i = 0; i + 1 < cs.length; i += 2) d += `M${ox + cs[i] - 1.5} ${cs[i + 1]}h3M${ox + cs[i]} ${cs[i + 1] - 1.5}v3`;
    out.push(html`<path d=${d} style="stroke: color-mix(in srgb, white 75%, transparent); stroke-width: 1.2" vector-effect="non-scaling-stroke" />`);
  }
  if (L.trails && side === "l") {
    for (const t of ov.tracks || []) {
      const tr = trails.get(t[0]);
      if (tr && tr.length > 1) {
        out.push(html`<polyline points=${tr.map((p) => `${ox + p[0]},${p[1]}`).join(" ")}
          style=${`fill: none; stroke: ${ageColour(t[3])}; stroke-width: 1.5; opacity: .8`} vector-effect="non-scaling-stroke" />`);
      }
    }
  }
  if (side === "l") {
    for (const t of ov.tracks || []) {
      const s = st.get(t[0]);
      if (L.tracks) {
        out.push(html`<circle cx=${ox + t[1]} cy=${t[2]} r="3.5" style=${`fill: none; stroke: ${ageColour(t[3])}; stroke-width: 1.5`}
          vector-effect="non-scaling-stroke"><title>${`track ${t[0]}, ${t[3]} frames${s && s[4] != null ? `, ${s[4]} m` : ""}`}</title></circle>`);
      }
      if (!s) continue;
      if (s[3] === 0 && L.stereo) {
        if (both) {
          out.push(html`<line x1=${ox + t[1]} y1=${t[2]} x2=${ov.w + s[1]} y2=${s[2]}
            style="stroke: var(--green); stroke-width: 0.8; opacity: .55" vector-effect="non-scaling-stroke" />`);
        } else {
          out.push(html`<circle cx=${ox + t[1]} cy=${t[2]} r="1.6" style="fill: var(--green)"><title>${`stereo ok, ${s[4]} m`}</title></circle>`);
        }
      } else if (s[3] !== 0 && L.rejected) {
        out.push(html`<path d=${`M${ox + t[1] - 3} ${t[2] - 3}l6 6m0 -6l-6 6`} style="stroke: var(--red); stroke-width: 1.8"
          vector-effect="non-scaling-stroke"><title>${`track ${t[0]}: ${WHY[/** @type {1|2|3} */ (s[3])]}${s[4] != null ? ` (${s[4]} m)` : ""}`}</title></path>`);
        if (both && s[3] !== 3) {
          out.push(html`<line x1=${ox + t[1]} y1=${t[2]} x2=${ov.w + s[1]} y2=${s[2]}
            style="stroke: var(--red); stroke-width: 0.8; opacity: .5" vector-effect="non-scaling-stroke" />`);
        }
      }
    }
  } else {
    for (const s of ov.stereo || []) {
      if (s[3] === 3) continue;
      const ok = s[3] === 0;
      if (ok ? !L.stereo : !L.rejected) continue;
      out.push(html`<circle cx=${ox + s[1]} cy=${s[2]} r="3" style=${`fill: none; stroke: ${ok ? "var(--green)" : "var(--red)"}; stroke-width: 1.4`}
        vector-effect="non-scaling-stroke"><title>${`track ${s[0]}${ok ? "" : `: ${WHY[/** @type {1|2|3} */ (s[3])]}`}${s[4] != null ? `, ${s[4]} m` : ""}`}</title></circle>`);
    }
  }
  if (L.vio && ov.vio) {
    for (const p of ov.vio.msckf?.[side] || []) {
      out.push(html`<path d=${`M${ox + p[0] - 5} ${p[1]}h10M${ox + p[0]} ${p[1] - 5}v10`} style="stroke: magenta; stroke-width: 2"
        vector-effect="non-scaling-stroke"><title>${`OpenVINS MSCKF feature, ${p[2]} m`}</title></path>`);
    }
    for (const p of ov.vio.slam?.[side] || []) {
      out.push(html`<rect x=${ox + p[0] - 5} y=${p[1] - 5} width="10" height="10" style="fill: none; stroke: cyan; stroke-width: 2"
        vector-effect="non-scaling-stroke"><title>${`OpenVINS SLAM feature, ${p[2]} m`}</title></rect>`);
    }
  }
  return out;
}

/** VIO's health and counts on the frame. @param {{ov: any, v: any, frozen: boolean}} p */
function Hud({ ov, v, frozen }) {
  const n = ov?.stereo_n;
  const st = v?.state || "—";
  const col = st === "OK" ? "var(--green)" : st === "LOST" ? "var(--red)" : "var(--orange)";
  return html`<div style="position: absolute; left: 6px; top: 6px; padding: 4px 8px; border-radius: 5px; font: 12px/1.5 var(--mono);
      background: rgba(0, 0, 0, .6); color: #fff; pointer-events: none">
    <b style=${`color: ${col}`}>${st}</b>${frozen ? html` <b style="color: var(--yellow)">FROZEN</b>` : null}
    ${v?.features ? html` · VIO ${v.features.msckf} msckf / ${v.features.slam} slam` : null}<br />
    ${ov ? html`tracks ${ov.tracks.length}${n ? ` · stereo ${n.ok} ok, ${n.epipolar} epi, ${n.depth} depth, ${n.lost} lost` : ""}
      · ${ov.lost} ended<br />frame ${ov.seq} · ${ov.ms} ms${ov.pose ? "" : " · no VIO pose"}` : "no overlay yet"}
  </div>`;
}

/** @param {{v: any, host: string, port: number | undefined}} p */
export function VioViewer({ v, host, port }) {
  const [feed, setFeed] = useState(/** @type {"left" | "right" | "both" | "openvins"} */ ("left"));
  const [L, setL] = useState(loadLayers);
  const [frozen, setFrozen] = useState(false);
  const [idx, setIdx] = useState(0);                     // the shown ring entry while frozen
  const [, setTick] = useState(0);
  const ring = useRef(/** @type {{ov: any, l: HTMLCanvasElement | null, r: HTMLCanvasElement | null}[]} */ ([])).current;
  const imgs = useRef(/** @type {{l: HTMLImageElement | null, r: HTMLImageElement | null}} */ ({ l: null, r: null })).current;
  const frozenRef = useRef(false);
  frozenRef.current = frozen;
  const showL = feed === "left" || feed === "both", showR = feed === "right" || feed === "both";
  useTopic(feed === "openvins" ? "" : "/vio/view/overlay", (raw) => {
    if (frozenRef.current || !raw || !Array.isArray(raw.tracks)) return;
    const ov = decode(raw);
    ring.push({ ov, l: null, r: null });
    if (ring.length > RING) ring.shift();
    // the frame before this overlay's is on screen now; snapshot the pictures lazily (only what Freeze can show)
    const e = ring[ring.length - 1];
    e.l = showL ? snap(imgs.l) : null;
    e.r = showR ? snap(imgs.r) : null;
    setTick((n) => n + 1);
  });
  const setLayer = (/** @type {string} */ k) => {
    const n = { ...L, [k]: !L[k] };
    setL(n);
    try { localStorage.setItem(KEY, JSON.stringify(n)); } catch { /* */ }
  };
  const freeze = (/** @type {boolean} */ on) => {
    if (on && !ring.length) return;
    setFrozen(on);
    if (on) setIdx(ring.length - 1);
  };
  const step = (/** @type {number} */ d) => setIdx((i) => Math.max(0, Math.min(ring.length - 1, i + d)));
  useEffect(() => {                                      // Space: freeze; arrows: step (not while typing)
    /** @param {KeyboardEvent} e */
    const key = (e) => {
      const t = /** @type {HTMLElement} */ (e.target);
      if (t && (t.tagName === "INPUT" || t.tagName === "TEXTAREA" || t.tagName === "SELECT" || t.isContentEditable)) return;
      if (feed === "openvins") return;
      if (e.code === "Space") { e.preventDefault(); freeze(!frozenRef.current); }
      else if (frozenRef.current && e.code === "ArrowLeft") { e.preventDefault(); step(-1); }
      else if (frozenRef.current && e.code === "ArrowRight") { e.preventDefault(); step(1); }
    };
    window.addEventListener("keydown", key);
    return () => window.removeEventListener("keydown", key);
  }, [feed]);
  useEffect(() => { ring.length = 0; setFrozen(false); }, [feed]);

  const cur = frozen ? ring[Math.min(idx, ring.length - 1)] : ring[ring.length - 1];
  const ov = cur?.ov;
  // trails: each track's positions over the frames up to the shown one
  const trails = new Map();
  if (ov && L.trails) {
    const end = frozen ? Math.min(idx, ring.length - 1) : ring.length - 1;
    for (let j = Math.max(0, end - TRAIL); j <= end; j++) {
      for (const t of ring[j].ov.tracks) {
        const a = trails.get(t[0]);
        if (a) a.push([t[1], t[2]]); else trails.set(t[0], [[t[1], t[2]]]);
      }
    }
  }
  const both = feed === "both";
  const w = ov?.w || 640, h = ov?.h || 400;
  /** @param {"l" | "r"} side */
  const pane = (side) => {
    const topic = side === "l" ? "/vio/view/left/compressed" : "/vio/view/right/compressed";
    return html`<div style="flex: 1; min-width: 0; position: relative; background: var(--map-bg)">
      ${frozen ? html`<${Frozen} src=${cur?.[side] ?? null} />`
        : html`<img ref=${(/** @type {HTMLImageElement | null} */ el) => { imgs[side] = el; }} src=${streamUrl(host, /** @type {number} */ (port), topic)}
            style="width: 100%; display: block" />`}</div>`;
  };
  const tracksUrl = port ? streamUrl(host, port, `${v?.track_image || "/ov_msckf/trackhist"}/preview/compressed`) : "";
  return html`<div class="card" style="flex: 1 1 560px; min-width: 320px">
    <h2 style="display: flex; align-items: center; gap: 8px; flex-wrap: wrap">Cameras
      <span class="seg" style="margin: 0; flex: none">${[["left", "Left"], ["right", "Right"], ["both", "Both"], ["openvins", "OpenVINS"]].map(
        ([k, label]) => html`<button class=${feed === k ? "btn on" : "btn"} style="padding: 4px 10px; flex: none; overflow: visible"
          title=${k === "openvins" ? "OpenVINS's own track image (its annotations, fixed)" : `The ${label.toLowerCase()} camera${k === "both" ? "s side by side" : ""} with the overlay`}
          onClick=${() => setFeed(/** @type {any} */ (k))}>${label}</button>`)}</span>
      <span style="flex: 1"></span>
      ${feed !== "openvins" ? html`<button class=${frozen ? "btn small on" : "btn small"} onClick=${() => freeze(!frozen)}
          title="Hold the last 3 s of frames to step through (Space)">${frozen ? "▶ Live" : "❚❚ Freeze"}</button>
        ${frozen ? html`<button class="btn small" onClick=${() => step(-1)} title="The frame before (←)">◀</button>
          <span class="dim mono" style="font-size: 12px">${idx + 1} / ${ring.length}</span>
          <button class="btn small" onClick=${() => step(1)} title="The frame after (→)">▶</button>` : null}` : null}
      <button class="btn small" title="Record the pair's raw images, the IMU, the wheels, SLAM and VIO for replaying offline (the flight recorder's vio profile; stop it from the status band)"
        onClick=${() => act("record", { do: "start", profile: "vio", note: "VIO page" })}>● Record VIO</button>
    </h2>
    ${feed !== "openvins" ? html`<div class="row" style="gap: 6px; flex-wrap: wrap; margin-bottom: 6px">${LAYERS.map(([k, label, col, tip]) =>
      html`<button class=${L[k] ? "chip on" : "chip"} title=${tip} onClick=${() => setLayer(k)}>
        <span class="dot" style=${`background: ${col}; border-radius: 50%; opacity: ${L[k] ? 1 : 0.35}`}></span>${label}</button>`)}</div>` : null}
    ${!port ? html`<p class="dim">No video server (web_video_server) on the robot.</p>`
      : feed === "openvins" ? html`<img src=${tracksUrl} style="width: 100%; border-radius: 6px; background: var(--map-bg)" />`
      : html`<div style="position: relative; border-radius: 6px; overflow: hidden">
          <div style="display: flex">${showL ? pane("l") : null}${showR ? pane("r") : null}</div>
          ${ov ? html`<svg viewBox=${`0 0 ${both ? 2 * w : w} ${h}`} preserveAspectRatio="none"
              style=${`position: absolute; inset: 0; width: 100%; height: 100%; pointer-events: ${frozen ? "auto" : "none"}`}>
            ${showL ? html`<${Marks} ov=${ov} side="l" ox=${0} L=${L} trails=${trails} both=${both} />` : null}
            ${showR ? html`<${Marks} ov=${ov} side="r" ox=${both ? w : 0} L=${L} trails=${trails} both=${both} />` : null}
          </svg>` : null}
          ${L.hud ? html`<${Hud} ov=${ov} v=${v} frozen=${frozen} />` : null}
        </div>`}
    <div class="dim" style="font-size: 12px; margin-top: 4px">
      ${feed === "openvins" ? "OpenVINS's track image: its tracks and their history, left and right."
        : "The viewer's own look at the images (not OpenVINS's tracker) plus OpenVINS's features from its pose. Space freezes; ← → step; hover a mark when frozen."}
    </div>
  </div>`;
}
