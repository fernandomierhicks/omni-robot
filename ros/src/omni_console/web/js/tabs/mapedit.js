// @ts-check
/* Map edit: draw on the map and keep it with the map (omni_console/zones.py, the map's places file):
   - no-go zones (Nav2's keepout filter: it plans around them)
   - slow zones (an area with a top speed: Nav2's speed filter and the stick's cap, whoever drives)
   - floor edges (rug edges, thresholds: a slow band either side)
   - rooms (named areas: "go to the kitchen", Message's room search, labels on the map)
   Tap the points on the map; Save / Undo sit on the map too (an iPad has no right-click). */
import { html, useState } from "../../vendor/htm-preact-standalone.mjs";
import { MapView } from "../mapview.js";
import { act, useStore } from "../ros.js";
import { Banner, HelpBox } from "../ui.js";

const KINDS = ["rug", "threshold", "step", "other"];
/** @typedef {"zone" | "slow" | "edge" | "room"} Tool */
/** @type {Record<Tool, {label: string, what: string, need: number, closed: boolean, eg: string, verb: string}>} */
const TOOLS = {
  zone: { label: "No-go zone", what: "no-go zone", need: 3, closed: true, eg: "stairs", verb: "zone_save" },
  slow: { label: "Slow zone", what: "slow zone", need: 3, closed: true, eg: "kitchen", verb: "slow_save" },
  edge: { label: "Floor edge", what: "floor edge", need: 2, closed: false, eg: "hall rug", verb: "edge_save" },
  room: { label: "Room / area", what: "room", need: 3, closed: true, eg: "kitchen", verb: "room_save" },
};

export function MapEditTab() {
  const s = useStore("status", "schema", "map");
  const st = s.status;
  const sc = s.schema;
  const zones = sc?.zones || {}, edges = sc?.edges || {}, slow = sc?.slow || {}, rooms = sc?.rooms || {};
  const [tool, setTool] = useState(/** @type {Tool | null} */ (null));
  const [draft, setDraft] = useState(/** @type {number[][]} */ ([]));
  const [name, setName] = useState("");
  const [kind, setKind] = useState("rug");
  const [height, setHeight] = useState(12);
  const [speed, setSpeed] = useState(1.0);
  const [slowSpeed, setSlowSpeed] = useState(0.5);
  const onMap = st?.pose?.frame === "map" || !!s.map;
  const T = tool ? TOOLS[tool] : null;
  const ready = !!T && !!name.trim() && draft.length >= T.need;
  const begin = (/** @type {Tool} */ t) => { setTool(t); setDraft([]); setName(""); };
  const cancel = () => { setTool(null); setDraft([]); };
  const save = async () => {
    if (!T) return;
    const a = { name: name.trim(), points: draft };
    const extra = tool === "edge" ? { kind, height_mm: height, speed } : tool === "slow" ? { speed: slowSpeed } : {};
    const r = await act(T.verb, { ...a, ...extra });
    if (r.ok) { setTool(null); setDraft([]); setName(""); }
  };
  /** @param {string} title @param {Record<string, any>} book @param {string} del @param {(v: any) => string} info */
  const list = (title, book, del, info) => html`<h3>${title}</h3>
    ${Object.keys(book).length ? html`<ul class="list">${Object.entries(book).map(([n, v]) => html`<li>
      <span class="grow">${n} <span class="dim">${info(v)}</span></span>
      <button class="btn small danger" onClick=${() => { if (confirm(`Delete '${n}'?`)) act(del, { name: n }); }}>✕</button></li>`)}</ul>`
      : html`<p class="dim">None.</p>`}`;
  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="mapedit">
        <ol><li>Pick what to draw.</li><li>Tap its points on the map (<b>Undo</b> removes the last).</li><li>Name it and press <b>Save</b>.</li></ol>
      <//>
      ${!onMap && html`<${Banner} title="No map.">Draw on a map: load one in SLAM, or start mapping.<//>`}
      ${T ? html`<div class="card">
          <div class="row"><b class="grow">New ${T.what}: ${draft.length} points</b>
            <button class="btn small" disabled=${!draft.length} onClick=${() => setDraft(draft.slice(0, -1))}>Undo</button>
            <button class="btn small" onClick=${cancel}>Cancel</button></div>
          ${tool === "edge" && html`<div class="kv" style="margin: 8px 0">
            <span class="k">kind</span><select value=${kind} onChange=${(/** @type {any} */ e) => setKind(e.currentTarget.value)}>
              ${KINDS.map((k) => html`<option value=${k}>${k}</option>`)}</select>
            <span class="k">height</span><span><input type="number" min="0" max="60" step="1" value=${height}
              onChange=${(/** @type {any} */ e) => setHeight(+e.currentTarget.value)} /> mm</span>
            <span class="k">cross at</span><span><input type="number" min="0.1" max="2" step="0.1" value=${speed}
              onChange=${(/** @type {any} */ e) => setSpeed(+e.currentTarget.value)} /> m/s</span></div>`}
          ${tool === "slow" && html`<div class="kv" style="margin: 8px 0">
            <span class="k">top speed</span><span><input type="number" min="0.1" max="2" step="0.1" value=${slowSpeed}
              onChange=${(/** @type {any} */ e) => setSlowSpeed(+e.currentTarget.value)} /> m/s</span></div>`}
          <div class="row"><input type="text" class="grow" placeholder=${`Name, e.g. ${T.eg}`}
            value=${name} onInput=${(/** @type {any} */ e) => setName(e.currentTarget.value)} />
            <button class="btn primary small" disabled=${!ready} onClick=${save}>Save</button></div></div>`
        : html`<div class="toolgrid">${(/** @type {Tool[]} */ (Object.keys(TOOLS))).map((t) => html`
            <button class=${`btn tool-${t}`} disabled=${!onMap} onClick=${() => begin(t)}>${TOOLS[t].label}</button>`)}</div>`}
      ${list(`Rooms${sc?.map ? ` on '${sc.map}'` : ""}`, rooms, "room_delete", (v) => `(${v.length} corners)`)}
      ${list("No-go zones", zones, "zone_delete", (v) => `(${v.length} corners)`)}
      ${list("Slow zones", slow, "slow_delete", (v) => `${v.speed} m/s`)}
      ${list("Floor edges", edges, "edge_delete", (v) => `${v.kind}, ${v.height_mm} mm, ${v.speed} m/s`)}
      ${st?.slow && html`<div class="card warn">Slow now: ${st.slow.edge}, ${st.slow.speed} m/s</div>`}
    </div>
    <div class="main">
      <${MapView} zones=${zones} edges=${edges} slow=${slow} rooms=${rooms} draft=${tool ? draft : null}
        draftClosed=${!!T?.closed} pointMode=${!!tool} onPoint=${(/** @type {any} */ q) => setDraft(draft.concat([[q.x, q.y]]))}
        onClear=${() => setDraft(draft.slice(0, -1))}
        hint=${T ? `Tap to add point ${draft.length + 1}${draft.length >= T.need ? ", then name it and Save" : ""}`
          : "Pick what to draw"}>
        ${T && html`<div class="mapgo">
          <button class="btn go" disabled=${!ready} title=${ready ? "" : "Name it and add enough points first"} onClick=${save}>Save</button>
          <button class="btn" disabled=${!draft.length} onClick=${() => setDraft(draft.slice(0, -1))}>Undo</button>
          <button class="btn" onClick=${cancel}>Cancel</button></div>`}
      <//>
    </div>
  </div>`;
}
