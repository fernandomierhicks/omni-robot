// @ts-check
/* Sensors › Objects (design.md 4.16, proposal): what a camera names. omni_perception's objects_<camera> node runs a
   pretrained detector (YOLO: Open Images V7's 600 classes and COCO's 80, merged; no training) on the PC's GPU or the
   robot's CPU, places each box (the D435's depth, else the floor) and tracks it with an id. Here:

     Live      the node's frame (JPEG through web_video_server, never rosbridge: /objects/<cam>/view/compressed) with
               its boxes drawn over it (/objects/<cam>/view/overlay, JSON, both only while this page is open). Layers
               switch on and off; Freeze (Space) keeps the last ~6 s to step with ← →
     Act       right-click a box (or a row's ⋯ in Things): Go to in front of it, left, right, behind; Face it; Follow a
               person; Pick up a small thing (into the bin). The same verb the AI uses (object_act)
     Tweak     the node's live settings: on/off, where it runs (auto: the PC's GPU when connected), models, rate, least
               score, overlap, only / never these labels, memory
     Analyse   rate, latency (frame in to result out), the model's own time, the PC's share, raw and kept boxes per
               frame, the labels seen, charts over a minute */
import { html, useEffect, useRef, useState } from "../../vendor/htm-preact-standalone.mjs";
import { Chart, makeBuffer, push } from "../chart.js";
import { useGate } from "../features.js";
import { act, useStore, useTopic } from "../ros.js";
import { MissionPanel } from "../mission.js";
import { Banner, HelpBox } from "../ui.js";
import { streamUrl } from "./vision.js";

const RING = 30;                         // overlays kept for Freeze (6 s at 5 Hz)
const SPAN = 60;                         // s of charts
const LAYERS = [                         // [id, label, tip]
  ["boxes", "Boxes", "Each thing's box: blue a person, green small (Pick), orange anything else; dashed not tracked yet"],
  ["labels", "Labels", "Its name (the model's best label)"],
  ["scores", "Scores", "The detector's confidence"],
  ["ids", "Ids", "The track's id: what the actions and the AI name it by"],
  ["ranges", "Ranges", "How far it is from the robot (m)"],
  ["alts", "Other names", "The other labels the models gave the same box (Open Images names a thing several ways)"],
  ["hud", "HUD", "Rate, latency and where it runs, on the frame"],
];
const DEFAULT = { boxes: true, labels: true, scores: true, ids: true, ranges: true, alts: false, hud: true };
const KEY = "console.objects.layers";
const KIND_COL = /** @type {Record<string, string>} */ ({ person: "var(--blue)", small: "var(--green)", thing: "var(--orange)" });
const SIDES = [["front", "In front of it"], ["left", "To its left"], ["right", "To its right"], ["behind", "Behind it"]];

function loadLayers() {
  try { return { ...DEFAULT, ...JSON.parse(localStorage.getItem(KEY) || "{}") }; } catch { return { ...DEFAULT }; }
}

/** @param {number | null | undefined} v @param {number} [dp] @param {string} [unit] */
const num = (v, dp = 1, unit = "") => (v == null || !Number.isFinite(v) ? "—" : `${v.toFixed(dp)}${unit}`);

/** Copy what an <img> shows now into a canvas; null when it has nothing yet. @param {HTMLImageElement | null} img */
function snap(img) {
  if (!img || !img.naturalWidth) return null;
  const c = document.createElement("canvas");
  c.width = img.naturalWidth;
  c.height = img.naturalHeight;
  try { c.getContext("2d")?.drawImage(img, 0, 0); } catch { return null; }
  return c;
}

/** @param {{src: HTMLCanvasElement | null}} p */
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
    : html`<div class="dim" style="aspect-ratio: 4 / 3; display: grid; place-items: center">no picture kept</div>`;
}

/** One reading. @param {{label: string, value: any, cls?: string, tip?: string}} p */
function Tile({ label, value, cls = "", tip = "" }) {
  return html`<div class="card" style="min-width: 110px; flex: 1" title=${tip}>
    <div class="dim" style="font-size: 12px">${label}</div>
    <div class=${cls} style="font-size: 19px; font-weight: 600">${value}</div></div>`;
}

/** The actions for one thing (the right-click menu, a row's ⋯). @param {{o: any, cam: string, x: number, y: number,
 *  close: () => void}} p */
function ActMenu({ o, cam, x, y, close }) {
  const gGoto = useGate("goto"), gFollow = useGate("follow"), gPick = useGate("tidy");
  const s = useStore("status");
  const onMap = s.status?.pose?.frame === "map" && o?.map_x != null;
  /** @param {string} action @param {string} [side] */
  const go = (action, side) => { close(); act("object_act", { camera: cam, id: o.id, action, side }); };
  /** @param {string} label @param {{ok: boolean, why: string}} g @param {string} extra @param {() => void} fn */
  const item = (label, g, extra, fn) => {
    const why = !g.ok ? g.why : extra;
    return html`<button class=${why ? "item off" : "item"} title=${why || ""} onClick=${() => { if (!why) fn(); }}>${label}</button>`;
  };
  const style = `position: fixed; left: ${Math.min(x, innerWidth - 230)}px; top: ${Math.min(y, innerHeight - 280)}px;
    right: auto; border-radius: 8px; min-width: 210px; z-index: 50`;
  if (!o || o.pending) {
    const d = o?.pending;
    const why = !d ? "Nothing tracked here: right-click a box."
      : d.id == null ? `${d.l}: not placed (no depth, floor or lidar return under this box), so the robot can't act on it.`
      : `${d.l} #${d.id}: seen in too few frames yet to act on. Right-click it again in a moment.`;
    return html`<div class="menu" style=${style} onMouseLeave=${close}>
      <div class="dim" style="padding: 8px 12px; font-size: 13px; max-width: 260px">${why}</div></div>`;
  }
  const noMap = onMap ? "" : "The robot isn't localized on a map (or the thing has no map place)";
  return html`<div class="menu" style=${style} onMouseLeave=${close} onContextMenu=${(/** @type {Event} */ e) => e.preventDefault()}>
    <div style="padding: 6px 12px 4px; font-weight: 600">${o.label} <span class="dim mono">#${o.id}</span>
      <div class="dim" style="font-weight: 400; font-size: 12px">${o.kind} · ${num(o.range, 1, " m")} · ${o.in_view ? "in view" : `seen ${num(o.seen_s, 0, " s")} ago`}</div></div>
    ${o.kind === "person" ? item("Follow them", gFollow, "", () => go("follow")) : null}
    ${o.kind === "small" ? item("Pick it up (into the bin)", gPick, "", () => go("pick")) : null}
    ${SIDES.map(([k, label]) => item(`Go: ${label.toLowerCase()}`, gGoto, noMap, () => go("goto", k)))}
    ${item("Face it (turn here)", gGoto, noMap, () => go("look"))}
    ${o.kind !== "small" && o.kind !== "person" ? html`<div class="dim" style="padding: 4px 12px; font-size: 11px">Pick takes small things
      (top under the node's small_h, narrower than small_w)</div>` : null}
  </div>`;
}

/** The marks over the frame. @param {{ov: any, L: any, byId: Map<number, any>, hide: Set<string>,
 *  onMenu: (e: MouseEvent, o: any) => void}} p */
function Marks({ ov, L, byId, hide, onMenu }) {
  const dets = (ov.dets || []).filter((/** @type {any} */ d) => !hide.has(d.l))
    .slice().sort((/** @type {any} */ a, /** @type {any} */ b) =>
      (b.b[2] - b.b[0]) * (b.b[3] - b.b[1]) - (a.b[2] - a.b[0]) * (a.b[3] - a.b[1]));   // small on top
  const fs = Math.max(11, Math.round(ov.w / 48));
  return dets.map((/** @type {any} */ d) => {
    const o = d.id != null ? byId.get(d.id) : null;
    const col = KIND_COL[o?.kind || ""] || "var(--dim)";
    const [x0, y0, x1, y1] = d.b;
    const parts = [L.ids && d.id != null ? `#${d.id}` : "", L.labels ? d.l : "", L.scores ? d.s.toFixed(2) : "",
      L.ranges && d.r != null ? `${d.r.toFixed(1)} m` : ""].filter(Boolean);
    const text = parts.join(" ") + (L.alts && d.a?.length ? ` (${d.a.join(", ")})` : "");
    const tip = `${d.l} ${d.s.toFixed(2)}${d.id != null ? ` · track ${d.id} (${o?.kind || "?"})` : " · not tracked yet"}`
      + `${d.r != null ? ` · ${d.r} m` : ""}${d.sz ? ` · ${d.sz.map((/** @type {number} */ v) => v.toFixed(2)).join(" × ")} m` : ""}`
      + `${d.how ? ` · placed by ${d.how}` : ""}${d.a?.length ? ` · also ${d.a.join(", ")}` : ""} — right-click for actions`;
    const tw = text.length * fs * 0.58 + 8;
    const ty = y0 > fs + 4 ? y0 - fs - 4 : y0;
    return html`<g>
      ${L.boxes ? html`<rect x=${x0} y=${y0} width=${x1 - x0} height=${y1 - y0}
        style=${`fill: transparent; stroke: ${col}; stroke-width: 2.2; pointer-events: all; cursor: context-menu${d.id == null ? "; stroke-dasharray: 6 4" : ""}`}
        vector-effect="non-scaling-stroke" onContextMenu=${(/** @type {MouseEvent} */ e) => onMenu(e, o || { pending: d })}><title>${tip}</title></rect>` : null}
      ${text ? html`<rect x=${x0} y=${ty} width=${tw} height=${fs + 4} style=${`fill: ${col}; opacity: .85; pointer-events: none`} />
        <text x=${x0 + 4} y=${ty + fs} style=${`font: 600 ${fs}px var(--mono); fill: #000; pointer-events: none`}>${text}</text>` : null}
    </g>`;
  });
}

/** @param {{ov: any, st: any, frozen: boolean}} p */
function Hud({ ov, st, frozen }) {
  const pc = ov?.backend === "pc";
  return html`<div style="position: absolute; left: 6px; top: 6px; padding: 4px 8px; border-radius: 5px; font: 12px/1.5 var(--mono);
      background: rgba(0, 0, 0, .6); color: #fff; pointer-events: none">
    ${frozen ? html`<b style="color: var(--yellow)">FROZEN </b>` : null}
    ${ov ? html`<b style=${`color: ${pc ? "var(--green)" : "var(--orange)"}`}>${pc ? "PC GPU" : ov.backend === "robot" ? "robot CPU" : ov.backend}</b>
      · ${ov.dets.length} kept of ${ov.raw} · ${num(ov.ms, 0)} ms · frame ${ov.seq}<br />
      ${st ? `${num(st.hz, 1)} Hz · p95 ${num(st.ms_p95, 0)} ms · age ${num(st.age_p50 != null ? st.age_p50 * 1000 : null, 0)} ms` : ""}`
      : "no overlay yet"}
  </div>`;
}

/** The live frame with its boxes, Freeze and step, the right-click menu. @param {{cam: string, info: any, port: number | undefined}} p */
function Viewer({ cam, info, port }) {
  const [L, setL] = useState(loadLayers);
  const [frozen, setFrozen] = useState(false);
  const [idx, setIdx] = useState(0);
  const [, setTick] = useState(0);
  const [menu, setMenu] = useState(/** @type {{x: number, y: number, o: any} | null} */ (null));
  const [hide] = useState(() => new Set());
  const ring = useRef(/** @type {{ov: any, img: HTMLCanvasElement | null}[]} */ ([])).current;
  const imgRef = useRef(/** @type {HTMLImageElement | null} */ (null));
  const frozenRef = useRef(false);
  frozenRef.current = frozen;
  useTopic(port ? `/objects/${cam}/view/overlay` : "", (ov) => {
    if (frozenRef.current || !ov || !Array.isArray(ov.dets)) return;
    ring.push({ ov, img: null });
    if (ring.length > RING) ring.shift();
    ring[ring.length - 1].img = snap(imgRef.current);
    setTick((n) => n + 1);
  });
  useEffect(() => { ring.length = 0; setFrozen(false); }, [cam]);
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
  useEffect(() => {
    /** @param {KeyboardEvent} e */
    const key = (e) => {
      const t = /** @type {HTMLElement} */ (e.target);
      if (t && (t.tagName === "INPUT" || t.tagName === "TEXTAREA" || t.tagName === "SELECT" || t.isContentEditable)) return;
      if (e.code === "Escape") setMenu(null);
      else if (e.code === "Space") { e.preventDefault(); freeze(!frozenRef.current); }
      else if (frozenRef.current && e.code === "ArrowLeft") { e.preventDefault(); step(-1); }
      else if (frozenRef.current && e.code === "ArrowRight") { e.preventDefault(); step(1); }
    };
    const click = () => setMenu(null);
    window.addEventListener("keydown", key);
    window.addEventListener("click", click);
    return () => { window.removeEventListener("keydown", key); window.removeEventListener("click", click); };
  }, []);
  const cur = frozen ? ring[Math.min(idx, ring.length - 1)] : ring[ring.length - 1];
  const ov = cur?.ov;
  const byId = new Map((info?.objects || []).map((/** @type {any} */ o) => [o.id, o]));
  /** @param {MouseEvent} e @param {any} o */
  const onMenu = (e, o) => { e.preventDefault(); e.stopPropagation(); setMenu({ x: e.clientX, y: e.clientY, o }); };
  const w = ov?.w || 640, h = ov?.h || 480;
  return html`<div class="card" style="flex: 1 1 560px; min-width: 320px">
    <h2 style="display: flex; align-items: center; gap: 8px; flex-wrap: wrap">Live: ${cam}
      <span style="flex: 1"></span>
      <button class=${frozen ? "btn small on" : "btn small"} onClick=${() => freeze(!frozen)}
        title="Hold the last frames to step through (Space)">${frozen ? "▶ Live" : "❚❚ Freeze"}</button>
      ${frozen ? html`<button class="btn small" onClick=${() => step(-1)} title="The frame before (←)">◀</button>
        <span class="dim mono" style="font-size: 12px">${idx + 1} / ${ring.length}</span>
        <button class="btn small" onClick=${() => step(1)} title="The frame after (→)">▶</button>` : null}
    </h2>
    <div class="row" style="gap: 6px; flex-wrap: wrap; margin-bottom: 6px">${LAYERS.map(([k, label, tip]) =>
      html`<button class=${L[k] ? "chip on" : "chip"} title=${tip} onClick=${() => setLayer(k)}>
        <span class="dot" style=${`background: var(--text); border-radius: 50%; opacity: ${L[k] ? 1 : 0.3}`}></span>${label}</button>`)}</div>
    ${!port ? html`<p class="dim">No video server (web_video_server) on the robot.</p>`
      : html`<div style="position: relative; border-radius: 6px; overflow: hidden; background: var(--map-bg)"
          onContextMenu=${(/** @type {MouseEvent} */ e) => onMenu(e, null)}>
          ${frozen ? html`<${Frozen} src=${cur?.img ?? null} />`
            : html`<img ref=${imgRef} src=${streamUrl(location.hostname || "localhost", port, `/objects/${cam}/view/compressed`)}
                style="width: 100%; display: block; min-height: 120px" />`}
          ${ov ? html`<svg viewBox=${`0 0 ${w} ${h}`} preserveAspectRatio="none"
              style="position: absolute; inset: 0; width: 100%; height: 100%; pointer-events: none">
            <${Marks} ov=${ov} L=${L} byId=${byId} hide=${hide} onMenu=${onMenu} /></svg>` : null}
          ${L.hud ? html`<${Hud} ov=${ov} st=${info?.status} frozen=${frozen} />` : null}
        </div>`}
    <div class="dim" style="font-size: 12px; margin-top: 4px">Right-click a box for what the robot can do with it ·
      Space freezes, ← → step · hover a box for its details. The picture and its boxes travel separately and can be
      ~0.1 s apart live: freeze for exact frames.</div>
    ${menu ? html`<${ActMenu} o=${live(menu.o, byId)} cam=${cam} x=${menu.x} y=${menu.y} close=${() => setMenu(null)} />` : null}
  </div>`;
}

/** The menu's thing as the newest /objects has it (a box's track confirmed after the click, a range that changed).
 *  @param {any} o @param {Map<number, any>} byId */
function live(o, byId) {
  const id = o?.pending ? o.pending.id : o?.id;
  return (id != null && byId.get(id)) || o;
}

/** A setting sent on change (objects_set). @param {{cam: string, k: string, label: string, value: any, min?: number,
 *  max?: number, step?: number, unit?: string, tip?: string}} p */
function NumSet({ cam, k, label, value, min, max, step, unit = "", tip = "" }) {
  const [draft, setDraft] = useState(/** @type {string | null} */ (null));
  useEffect(() => { setDraft(null); }, [value]);
  const send = (/** @type {string} */ v) => { if (v !== "" && Number(v) !== value) act("objects_set", { camera: cam, key: k, value: Number(v) }, true); };
  return html`<label class="row" style="gap: 8px; align-items: center; margin: 4px 0" title=${tip}>
    <span style="flex: 1">${label}</span>
    <input type="number" style="width: 80px" min=${min} max=${max} step=${step} value=${draft ?? value ?? ""}
      onInput=${(/** @type {any} */ e) => setDraft(e.currentTarget.value)}
      onChange=${(/** @type {any} */ e) => send(e.currentTarget.value)} />
    <span class="dim" style="width: 28px; font-size: 12px">${unit}</span></label>`;
}

/** @param {{cam: string, k: string, label: string, value: string, tip?: string, rows?: number}} p */
function TextSet({ cam, k, label, value, tip = "", rows = 1 }) {
  const [draft, setDraft] = useState(/** @type {string | null} */ (null));
  useEffect(() => { setDraft(null); }, [value]);
  const v = draft ?? value ?? "";
  return html`<div style="margin: 6px 0" title=${tip}><div style="font-size: 13px">${label}</div>
    <div class="row" style="gap: 6px; align-items: flex-start">
      <textarea rows=${rows} style="flex: 1; font: 12px var(--mono); resize: vertical" value=${v}
        onInput=${(/** @type {any} */ e) => setDraft(e.currentTarget.value)} />
      <button class="btn small" disabled=${draft == null || draft === value}
        onClick=${() => act("objects_set", { camera: cam, key: k, value: v })}>Set</button></div></div>`;
}

/** The node's live settings. @param {{cam: string, st: any}} p */
function Settings({ cam, st }) {
  const models = /** @type {string[]} */ (st?.models || []);
  const avail = /** @type {string[]} */ (st?.available || models);
  const toggleModel = (/** @type {string} */ m) => {
    const n = models.includes(m) ? models.filter((x) => x !== m) : [...models, m];
    if (n.length) act("objects_set", { camera: cam, key: "models", value: n.join(",") });
  };
  return html`<div class="card"><h3 style="margin-top: 0">Settings <span class="dim" style="font-weight: 400; font-size: 12px">(live, objects_${cam})</span></h3>
    <label class="row" style="gap: 8px; align-items: center"><input type="checkbox" checked=${st?.enabled !== false}
      onChange=${(/** @type {any} */ e) => act("objects_set", { camera: cam, key: "enabled", value: e.currentTarget.checked })} />
      Search frames</label>
    <div style="font-size: 13px; margin-top: 8px">Runs on</div>
    <div class="seg">${[["auto", "Auto", "The PC's GPU while its detect server is connected, else the robot's CPU"],
      ["pc", "PC GPU", "Only the PC: frames wait for it (nothing found while it is away)"],
      ["robot", "Robot CPU", "The robot's own CPU (onnxruntime): slower, no Wi-Fi needed"]].map(([k, label, tip]) =>
      html`<button class=${st?.want === k ? "btn on" : "btn"} title=${tip}
        onClick=${() => act("objects_set", { camera: cam, key: "backend", value: k })}>${label}</button>`)}</div>
    <div style="font-size: 13px; margin-top: 8px">Models <span class="dim" style="font-size: 12px">(merged; oiv7: Open Images' 600 classes, the others COCO's 80)</span></div>
    <div class="row" style="gap: 6px; flex-wrap: wrap; margin: 4px 0">${avail.map((m) => html`<button
      class=${models.includes(m) ? "chip on" : "chip"} title=${`${models.includes(m) ? "Stop running" : "Also run"} ${m}${st?.model_ms?.[m] != null ? ` (${st.model_ms[m]} ms a frame)` : ""}`}
      onClick=${() => toggleModel(m)}><span class="dot" style=${`background: var(--green); border-radius: 50%; opacity: ${models.includes(m) ? 1 : 0.25}`}></span>${m}</button>`)}</div>
    <${NumSet} cam=${cam} k="rate" label="Frames searched at most" value=${st?.rate} min=${0.2} max=${30} step=${0.5} unit="Hz"
      tip="The camera's frames come at least this fast in the sim (the bridge follows it)" />
    <${NumSet} cam=${cam} k="min_score" label="Least score" value=${st?.min_score} min=${0.05} max=${0.95} step=${0.05}
      tip="Boxes the detector is less sure of are dropped" />
    <${NumSet} cam=${cam} k="nms_iou" label="Overlap that's one thing" value=${st?.nms_iou} min=${0.1} max=${0.95} step=${0.05}
      tip="Boxes overlapping more than this (any label, any model) are one thing, its other labels kept as alts" />
    <${NumSet} cam=${cam} k="memory_s" label="Remember things" value=${st?.memory_s} min=${1} max=${3600} step=${10} unit="s"
      tip="A thing out of view is kept this long (for Go To and the AI)" />
    <${NumSet} cam=${cam} k="person_memory_s" label="Remember people" value=${st?.person_memory_s} min=${0.5} max=${120} step=${1} unit="s" />
    <${NumSet} cam=${cam} k="view_width" label="Picture width" value=${st?.view_width} min=${160} max=${1920} step=${80} unit="px"
      tip="This page's JPEG (the detector always sees the full frame)" />
    <${TextSet} cam=${cam} k="allow" label="Only these labels" value=${st?.allow || ""} tip="Comma-separated, case ignored; empty: every label" />
    <${TextSet} cam=${cam} k="ignore" label="Never these labels" value=${st?.ignore || ""} rows=${3}
      tip="Matched against the best label only: body parts and clothes are boxed on every person" />
  </div>`;
}

/** The node's state and its times. @param {{st: any, info: any}} p */
function State({ st, info }) {
  const link = st?.link;
  return html`<div class="card" style="font-size: 13px; line-height: 1.7">
    <h3 style="margin-top: 0">Detector</h3>
    ${info?.idle ? html`<div class="warn">Idle: ${info.idle}</div>` : null}
    <div class="kv">
      <span class="k">runs on</span><span>${st?.backend === "pc" ? html`<span class="ok">the PC's GPU</span>` : st?.backend === "robot"
        ? "the robot's CPU" : st?.backend || "—"} <span class="dim">(${st?.want || "?"})</span></span>
      <span class="k">PC server</span><span>${link?.up ? html`<span class="ok">connected</span> ${link.provider} · ${link.device || ""}`
        : html`<span class="dim">not connected</span>`}${link ? html` <span class="dim">· ${link.ok} ok, ${link.failed} dropped · port ${link.port}</span>` : ""}</span>
      <span class="k">models</span><span class="mono">${(st?.models || []).map((/** @type {string} */ m) =>
        `${m}${st?.model_ms?.[m] != null ? ` ${st.model_ms[m]} ms` : ""}`).join(" · ") || "—"}</span>
      <span class="k">camera</span><span class="mono">${st?.image_topic || "—"}</span>
      <span class="k">placed by</span><span>${st?.depth ? "depth (registered to the frame)" : st?.depth_topic ? html`<span class="warn">no depth frame near it: the floor</span>` : "the floor under each box"}${st?.scan_topic ? " · the lidar where those can't (people)" : ""}</span>
      <span class="k">tracks</span><span>${st?.tracks ?? "—"}</span>
    </div>
    ${st?.error ? html`<div class="warn" style="font-size: 12px; margin-top: 4px">${st.error}</div>` : null}
    ${st?.local_errors ? html`<div class="warn" style="font-size: 12px">${Object.entries(st.local_errors).map(([k, v]) => html`<div>${k}: ${v}</div>`)}</div>` : null}
  </div>`;
}

/** The things the camera knows (in view and remembered). @param {{cam: string, info: any, onMenu: (e: MouseEvent, o: any) => void}} p */
function Things({ info, onMenu }) {
  const objs = info?.objects || [];
  return html`<div class="card" style="flex: 1 1 420px; min-width: 300px; max-height: 420px; overflow: auto">
    <h3 style="margin-top: 0">Things <span class="dim" style="font-weight: 400; font-size: 12px">${info ? `${info.n} known, people first, then nearest` : ""}</span></h3>
    ${objs.length ? html`<table class="t"><thead><tr><th>#</th><th>label</th><th>kind</th><th>score</th><th>range</th><th>bearing</th><th>seen</th><th></th></tr></thead>
      <tbody>${objs.map((/** @type {any} */ o) => html`<tr onContextMenu=${(/** @type {MouseEvent} */ e) => onMenu(e, o)}
          style=${o.in_view ? "" : "opacity: .6"} title=${`${o.alts?.length ? `also ${o.alts.join(", ")} · ` : ""}placed by ${o.how || "?"} ± ${num(o.sigma, 2, " m")}${o.map_x != null ? ` · map (${o.map_x.toFixed(2)}, ${o.map_y.toFixed(2)})` : ""}`}>
        <td class="mono">${o.id}</td><td>${o.label}</td>
        <td><span style=${`color: ${KIND_COL[o.kind] || "inherit"}`}>${o.kind}</span></td>
        <td class="mono">${num(o.score, 2)}</td><td class="mono">${num(o.range, 2, " m")}</td>
        <td class="mono">${num(o.bearing_deg, 0, "°")}</td>
        <td class="dim">${o.in_view ? "in view" : `${num(o.seen_s, 0, " s")} ago`}</td>
        <td><button class="btn small" title="What the robot can do with it" onClick=${(/** @type {MouseEvent} */ e) => onMenu(e, o)}>⋯</button></td>
      </tr>`)}</tbody></table>` : html`<p class="dim">Nothing tracked yet${info?.idle ? ` (${info.idle})` : ""}.</p>`}
  </div>`;
}

export function ObjectsTab() {
  const s = useStore("status");
  const all = s.status?.objects || {};
  const cams = Object.keys(all);
  const [pick, setPick] = useState("");
  const cam = cams.includes(pick) ? pick : cams[0] || "";
  const info = all[cam];
  const st = info?.status;
  const port = s.status?.vision?.video_port;
  const [menu, setMenu] = useState(/** @type {{x: number, y: number, o: any} | null} */ (null));
  const bufs = useRef(/** @type {Record<string, any>} */ ({})).current;
  if (cam && !bufs[cam]) bufs[cam] = { rate: makeBuffer(1, SPAN), time: makeBuffer(3, SPAN), boxes: makeBuffer(2, SPAN) };
  const b = bufs[cam];
  useEffect(() => {                      // a new status: into the charts
    if (!st || !b) return;
    const t = performance.now() / 1000;
    push(b.rate, t, [st.hz ?? null]);
    push(b.time, t, [st.ms_p50 ?? null, st.ms_p95 ?? null, st.run_ms_p50 ?? null]);
    push(b.boxes, t, [st.raw_mean ?? null, st.kept_mean ?? null]);
  }, [st]);
  useEffect(() => {
    const click = () => setMenu(null);
    window.addEventListener("click", click);
    return () => window.removeEventListener("click", click);
  }, []);
  /** @param {MouseEvent} e @param {any} o */
  const onMenu = (e, o) => { e.preventDefault(); e.stopPropagation(); setMenu({ x: e.clientX, y: e.clientY, o }); };
  const labels = Object.entries(st?.labels || {});
  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="objects">
        <ul><li>A camera's things, named by a pretrained detector (YOLO, no training: Open Images' 600 classes and COCO's 80),
          placed with the depth camera (or where they meet the floor, or by the lidar: people) and tracked with ids.</li>
          <li><b>Right-click</b> a box (or a row's ⋯): go in front of it, to its left or right, behind it; face it; follow a
            person; pick up a small thing. The AI does the same through robot_object_act.</li>
          <li><b>Runs on</b>: Auto uses the PC's GPU while its detect server is connected (the sim starts it), else the
            robot's CPU.</li>
          <li>Settings change the node at once; they last until it restarts (robot.yaml holds the robot's values).</li></ul>
      <//>
      ${!cams.length ? html`<${Banner} title="No objects node is running.">It runs in the arm step (detect:=auto: the D435, and the
          forward camera when it's on; detect:=d435,front picks). Models: ros/tools/detect/export_models.py.<//>` : null}
      ${cams.length > 1 ? html`<div class="seg">${cams.map((c) => html`<button class=${c === cam ? "btn on" : "btn"}
          onClick=${() => setPick(c)}>${c}</button>`)}</div>` : null}
      ${info && !info.up ? html`<${Banner} red title="Silent.">objects_${cam} said nothing for ${info.age_s} s.<//>` : null}
      ${cam ? html`<${State} st=${st} info=${info} /><${Settings} cam=${cam} st=${st} />` : null}
      ${labels.length ? html`<div class="card"><h3 style="margin-top: 0">Labels seen <span class="dim" style="font-weight: 400; font-size: 12px">(boxes since start)</span></h3>
        <div class="row" style="gap: 4px; flex-wrap: wrap">${labels.map(([k, v]) => html`<span class="chip">${k} <span class="dim">${v}</span></span>`)}</div></div>` : null}
    </div>
    <div class="main full">
      <${MissionPanel} missions=${["OBJECT"]} />
      ${cam ? html`<div class="row" style="gap: 8px; flex-wrap: wrap">
        <${Tile} label="Rate" value=${num(st?.hz, 1, " Hz")} tip=${`Frames searched a second (at most ${st?.rate ?? "?"})`} />
        <${Tile} label="Latency p50 (p95)" value=${st ? `${num(st.ms_p50, 0)} (${num(st.ms_p95, 0)}) ms` : "—"}
          tip="A frame's time in the node: decode, detect (the PC's round trip or the CPU), place, track" />
        <${Tile} label="Detector" value=${num(st?.run_ms_p50, 0, " ms")} tip="The models' part of it (the PC's round trip includes the JPEG over the link)" />
        <${Tile} label="Frame age" value=${num(st?.age_p50 != null ? st.age_p50 * 1000 : null, 0, " ms")} tip="From the camera's stamp to the result" />
        <${Tile} label="On the PC" value=${num(st?.pc_share != null ? st.pc_share * 100 : null, 0, " %")} cls=${st?.pc_share > 0.9 ? "ok" : ""} />
        <${Tile} label="Boxes / frame" value=${st ? `${num(st.kept_mean, 1)} of ${num(st.raw_mean, 1)}` : "—"} tip="Kept (after merging and the label filters) of the models' raw boxes" />
        <${Tile} label="Tracks" value=${st?.tracks ?? "—"} />
      </div>
      <div class="row" style="gap: 8px; align-items: flex-start; flex-wrap: wrap">
        <${Viewer} cam=${cam} info=${info} port=${port} />
        <${Things} cam=${cam} info=${info} onMenu=${onMenu} />
      </div>
      ${b ? html`<div class="charts">
        <div class="card"><${Chart} title="Rate" unit="Hz" span=${5} buf=${b.rate} series=${[{ label: "searched", color: "blue" }]} /></div>
        <div class="card"><${Chart} title="Latency" unit="ms" span=${50} buf=${b.time} series=${[
          { label: "p50", color: "blue" }, { label: "p95", color: "blue", dash: true }, { label: "detector", color: "orange" }]} /></div>
        <div class="card"><${Chart} title="Boxes per frame" unit="" span=${5} buf=${b.boxes} series=${[
          { label: "raw", color: "orange" }, { label: "kept", color: "green" }]} /></div>
      </div>` : null}` : null}
      ${menu ? html`<${ActMenu} o=${live(menu.o, new Map((info?.objects || []).map((/** @type {any} */ o) => [o.id, o])))}
        cam=${cam} x=${menu.x} y=${menu.y} close=${() => setMenu(null)} />` : null}
    </div>
  </div>`;
}
