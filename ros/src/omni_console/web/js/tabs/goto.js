// @ts-check
import { html, useEffect, useState } from "../../vendor/htm-preact-standalone.mjs";
import { useGate } from "../features.js";
import { MapView } from "../mapview.js";
import { act, useStore } from "../ros.js";
import { Gate, Banner, DrivingPicker, HelpBox, SettingsForm, deg } from "../ui.js";

export function GotoTab() {
  const s = useStore("status", "schema");
  const st = s.status;
  const g = useGate("goto");
  const places = s.schema?.places || {};
  const [pending, setPending] = useState(/** @type {{x: number, y: number, yaw: number, name?: string} | null} */ (null));
  const [name, setName] = useState("");
  const nav = !!st?.caps?.nav;
  const going = st?.mission === "GOTO";
  const go = () => { if (pending) act("goto", pending).then((r) => { if (r.ok) setPending(null); }); };
  useEffect(() => {
    /** @param {KeyboardEvent} e */
    const k = (e) => {
      const t = /** @type {HTMLElement} */ (e.target);
      if (t && t.tagName === "INPUT") return;
      if (e.key === "Enter") go();
      if (e.key === "Escape") setPending(null);
    };
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  });
  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="goto">
        <ol><li>Tap the map where to go (drag to set the heading).</li><li>Press <b>Go</b>.</li><li><b>Cancel</b> stops it; STOP disarms. Name a goal and <b>Save place</b> to reuse it.</li></ol>
      <//>
      ${!going && html`<${Gate} a=${g} />`}
      <${DrivingPicker} />
      ${going && st.goal && html`<div class="card">
        <div class="row"><b class="grow">${st.task}</b><button class="btn danger small" onClick=${() => act("cancel")}>Cancel</button></div>
        <div class="bar" style="margin-top: 6px"><div style=${`width: ${Math.round((st.progress || 0) * 100)}%`}></div></div></div>`}
      ${pending ? html`<div class="card">
          <div class="row"><b class="grow">New goal</b><button class="btn small" onClick=${() => setPending(null)}>Clear</button></div>
          <div class="mono dim" style="margin: 4px 0 8px">x ${pending.x.toFixed(2)} m, y ${pending.y.toFixed(2)} m, facing ${deg(pending.yaw)}°</div>
          <button class="btn go big" onClick=${go} disabled=${!g.ok}>Go</button>
          <div class="row" style="margin-top: 8px">
            <input type="text" class="grow" placeholder="Name, e.g. Kitchen" value=${name}
              onInput=${(/** @type {any} */ e) => setName(e.currentTarget.value)} />
            <button class="btn small" disabled=${!name.trim()}
              onClick=${() => act("place_save", { name: name.trim(), ...pending }).then((r) => { if (r.ok) setName(""); })}>Save place</button>
          </div></div>`
        : !going && html`<div class="card dim">Click the map to choose a goal.</div>`}
      <h3>Places</h3>
      ${Object.keys(places).length ? html`<ul class="list">${Object.entries(places).map(([n, p]) => html`<li>
          <span class="grow">${n}</span>
          <button class="btn small" disabled=${!nav} title="Go there now"
            onClick=${() => act("goto", { x: p[0], y: p[1], yaw: p[2], name: n })}>Go</button>
          <button class="btn small" title="Show it as the new goal" onClick=${() => setPending({ x: p[0], y: p[1], yaw: p[2], name: n })}>Show</button>
          <button class="btn small danger" title="Delete this place" onClick=${() => { if (confirm(`Delete '${n}'?`)) act("place_delete", { name: n }); }}>✕</button>
        </li>`)}</ul>`
        : html`<p class="dim">No saved places on this map yet.</p>`}
      <${SettingsForm} tab="goto" />
    </div>
    <div class="main">
      <${MapView} goalMode=${true} pending=${pending} places=${places} zones=${s.schema?.zones} edges=${s.schema?.edges}
        slow=${s.schema?.slow} rooms=${s.schema?.rooms}
        onGoal=${(/** @type {any} */ g) => setPending(g)} onClear=${() => setPending(null)}
        hint=${pending ? "Tap Go to send it. Tap again to move it." : "Tap where to go; drag to set the heading."}
        empty=${nav ? "Waiting for the robot's position on the map..." : "No map: start 'Navigate (Nav2)' or 'Localize on map'."}>
        ${(pending || going) && html`<div class="mapgo">
          ${pending && !g.ok && html`<div class="why">${g.why}</div>`}
          ${pending && html`<button class="btn go" onClick=${go} disabled=${!g.ok}>Go</button>
            <button class="btn" onClick=${() => setPending(null)}>Clear</button>`}
          ${going && !pending && html`<button class="btn danger" onClick=${() => act("cancel")}>Cancel</button>`}
        </div>`}
      <//>
    </div>
  </div>`;
}
