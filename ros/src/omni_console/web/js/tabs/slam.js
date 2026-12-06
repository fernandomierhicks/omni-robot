// @ts-check
import { html, useEffect, useState } from "../../vendor/htm-preact-standalone.mjs";
import { MapView } from "../mapview.js";
import { act, useStore } from "../ros.js";
import { Banner, HelpBox } from "../ui.js";

const MATCH_GRACE_S = 20;        // s after the position is given before a poor match is called a problem
const SLAM_SLOW_S = 40;          // s of slam_toolbox starting before it is called a problem (the console restarts it)
const SEARCH_SLOW_S = 45;        // s of loc_monitor searching the whole map before it is called a problem

/** The way from Load to driving (Dec 2, Fernando: load, don't try to localize; the operator says where the robot is;
 *  then a clear progress and what to do): each step ok / working / todo / problem, its words and what to do.
 *  @param {any} st @param {number} placedAgo s since the position was given (Infinity: unknown, long ago)
 *  @param {number} loadingAgo s since this page saw the load start */
export function localizeSteps(st, placedAgo, loadingAgo) {
  const slam = st?.slam || {};
  const loc = st?.localization;
  const nav = st?.nav;
  const lidarOk = !!st?.lidar && st.lidar.age != null && st.lidar.age < 2;
  /** @type {{id: string, title: string, state: string, text: string, fix?: string}[]} */
  const out = [];
  // 1. the map: slam_toolbox up on it
  const mapUp = slam.mode === "localization" && !slam.busy;
  out.push({ id: "map", title: `Map '${slam.map || "?"}'`, state: mapUp ? "ok" : loadingAgo > SLAM_SLOW_S ? "problem" : "working",
    text: mapUp ? "loaded: SLAM is running on it" : "loading: starting SLAM on the saved map",
    fix: loadingAgo > SLAM_SLOW_S && !mapUp ? `SLAM hasn't come up in ${Math.round(loadingAgo)} s. The console starts it again by itself; `
      + "if it keeps failing, read Robot › System's log, and check the lidar (Sensors › Lidar)." : undefined });
  // 2. where the robot is: the operator says
  const waiting = !!slam.await_pose;
  out.push({ id: "pose", title: "Robot's position", state: waiting ? (mapUp ? "todo" : "waiting") : "ok",
    text: waiting ? "tell it where the robot is: click it on the map, or 'At the map's start'" : "given" });
  // 3. the scan against the map, once placed
  const pct = loc?.explained != null ? ` (the map explains ${Math.round(loc.explained * 100)}% of the scan)` : "";
  let match = { state: "waiting", text: "after the position is given" };
  /** @type {string | undefined} */
  let fix;
  if (!waiting && mapUp) {
    if (!lidarOk) {
      match = { state: "problem", text: "no lidar scans are arriving" };
      fix = "Nothing to match: check Sensors › Lidar (the robot step's Lidar switch, the cable).";
    } else if (loc?.relocalize === "searching" && placedAgo < SEARCH_SLOW_S) {
      match = { state: "working", text: "searching the whole map" };
    } else if (loc?.relocalize && loc?.level !== "OK") {
      // loc_monitor can't settle it: still searching, or why its fixes aren't taken ("too little of the room in view")
      match = { state: "problem", text: loc.relocalize === "searching" ? `still searching after ${Math.round(placedAgo)} s${pct}`
        : `can't place it: ${loc.relocalize}${pct}` };
      fix = "Set the position yourself (click where the robot is and drag the way it faces). If the lidar sees little "
        + "here (a corner, furniture close round it), drive it by hand to an open spot that shows several walls, then "
        + "set it again.";
    } else if (loc?.level === "OK") {
      match = { state: "ok", text: `matches${pct}` };
    } else if (placedAgo < MATCH_GRACE_S || loc?.level === "DEGRADED") {
      match = { state: "working", text: `matching${pct}` };
    } else {
      match = { state: "problem", text: `poor match: ${String(loc?.level || "unknown").toLowerCase()}${pct}` };
      fix = "Check the robot's position and which way it faces on the map, and set it again. A moved room (furniture, "
        + "open or shut doors, people) matches less: drive slowly half a metre so it can lock on. Or let it search the "
        + "whole map.";
    }
  }
  out.push({ id: "match", title: "Scan matches the map", ...match, fix });
  // 4. Nav2
  const ns = nav?.state;
  const navState = ns === "active" ? "ok" : ns === "off" || ns === "failed" || ns === "stalled" ? "problem"
    : nav ? "working" : "waiting";
  out.push({ id: "nav", title: "Navigation (Nav2)", state: navState,
    text: !nav ? "no word from the console yet" : ns === "starting" ? `${nav.text} (${nav.done}/${nav.total})` : nav.text,
    fix: ns === "off" ? "Turn Navigation on in Robot › System and Restart the robot step."
      : ns === "failed" || ns === "stalled" ? "The console resets and starts Nav2 again by itself (once a minute). If it "
        + "never comes up, read Robot › System's log for lifecycle_manager_navigation." : undefined });
  return out;
}

const MARK = /** @type {Record<string, [string, string]>} */ ({
  ok: ["✓", "var(--green)"], working: ["…", "var(--blue)"], todo: ["→", "var(--orange, #f80)"],
  problem: ["!", "var(--red)"], waiting: ["·", "var(--dim, #888)"],
});

export function SlamTab() {
  const s = useStore("status", "map");
  const st = s.status;
  const slam = st?.slam || {};
  const maps = slam.maps || [];
  const [name, setName] = useState("");
  const [pick, setPick] = useState("");
  const [placing, setPlacing] = useState(false);
  // when this page saw the load start and the position given (page clock): the steps' patience
  const [tLoad, setTLoad] = useState(0);
  const [tPlaced, setTPlaced] = useState(0);
  const [now, setNow] = useState(Date.now());
  useEffect(() => { const id = setInterval(() => setNow(Date.now()), 1000); return () => clearInterval(id); }, []);
  useEffect(() => { if (slam.busy && !tLoad) setTLoad(Date.now()); if (!slam.busy && tLoad && slam.mode) setTLoad(0); }, [slam.busy, slam.mode]);
  useEffect(() => {                          // waiting again (a new Load): forget; given before this page opened: long ago
    if (slam.await_pose) setTPlaced(0);
    else if (slam.await_pose === false && !tPlaced) setTPlaced(Date.now() - 60000);
  }, [slam.await_pose]);
  const placedAgo = tPlaced ? (now - tPlaced) / 1000 : Infinity;
  const loadingAgo = tLoad ? (now - tLoad) / 1000 : 0;
  const placeAt = (/** @type {any} */ g) => { setTPlaced(Date.now()); act("initial_pose", g); };
  const showSteps = slam.mode === "localization" || (slam.busy && (slam.await_pose || slam.placed_t != null));
  const steps = showSteps ? localizeSteps(st, placedAgo, loadingAgo) : [];
  const ready = steps.length > 0 && steps.every((x) => x.state === "ok");
  const sel = pick || maps[0] || "";
  const state = slam.busy ? "Starting slam_toolbox..." : slam.mode === "mapping" ? "Making a new map"
    : slam.mode === "localization" ? `Localizing on '${slam.map || "?"}'` : "Not running";
  const area = s.map ? (() => {
    let n = 0;
    for (const v of s.map.data) if (v >= 0) n++;
    return Math.round(n * s.map.info.resolution ** 2);
  })() : null;
  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="slam">
        <ol><li><b>New map</b>, then drive or Explore.</li><li><b>Save as</b> a name.</li><li><b>Load</b> a saved map, then say where the robot is: click it on the map, or <b>At the map's start</b>. The checklist shows the map, the match and Nav2 until it's ready.</li></ol>
      <//>
      ${!slam.managed && html`<${Banner} title="This step runs SLAM itself.">Saving works here; new maps and loading need 'Arm robot' in the Launcher.<//>`}
      <div class="card">
        <div style="font-size: 16px"><b>${state}</b></div>
        <div class="kv" style="margin-top: 6px">
          <span class="k">map frame</span><span>${st?.pose?.frame === "map" ? "yes: positions are on the map" : "not yet"}</span>
          <span class="k">known area</span><span>${area != null ? `${area} m²` : "–"}</span>
          ${s.map && html`<span class="k">size</span><span>${(s.map.info.width * s.map.info.resolution).toFixed(1)} × ${(s.map.info.height * s.map.info.resolution).toFixed(1)} m, ${Math.round(s.map.info.resolution * 100)} cm cells</span>`}
        </div>
      </div>
      ${steps.length > 0 && html`<div class="card" style="margin-top: 10px; margin-bottom: 4px">
        <div style="font-size: 15px; margin-bottom: 6px"><b style=${ready ? "color: var(--green)" : ""}>${ready
          ? "Ready to drive: Go To, Patrol, Explore" : steps.some((x) => x.state === "problem") ? "Needs attention" : "Getting ready..."}</b></div>
        ${steps.map((x) => html`<div key=${x.id} style="display: grid; grid-template-columns: 22px 1fr; gap: 2px 6px; padding: 4px 0">
          <span style=${`font-weight: 700; text-align: center; color: ${MARK[x.state][1]}`}>${MARK[x.state][0]}</span>
          <span><b>${x.title}</b> <span class=${x.state === "problem" ? "err" : x.state === "ok" ? "" : "dim"}>${x.text}</span></span>
          ${x.id === "nav" && st?.nav?.state === "starting" && html`<span></span><div style="height: 6px; border-radius: 3px; background: var(--surface-2, #333); overflow: hidden">
            <div style=${`height: 100%; width: ${Math.round(100 * st.nav.done / Math.max(1, st.nav.total))}%; background: var(--blue); transition: width 0.4s`}></div></div>`}
          ${x.id === "pose" && x.state === "todo" && html`<span></span><div class="row" style="gap: 6px; flex-wrap: wrap; margin-top: 4px">
            <button class=${placing ? "btn primary" : "btn primary"} onClick=${() => setPlacing(!placing)}>${placing ? "Click where it is on the map..." : "Set position on the map"}</button>
            <button class="btn" disabled=${!slam.has_start} title=${slam.has_start ? "The robot is where it was when this map was started"
              : "This map was saved without its start (before Dec 1): set the position on the map"}
              onClick=${() => placeAt({ start: true })}>At the map's start</button></div>`}
          ${x.fix && html`<span></span><div class="warn" style="font-size: 13px">${x.fix}</div>`}
          ${x.id === "match" && x.state === "problem" && html`<span></span><div class="row" style="gap: 6px; flex-wrap: wrap">
            <button class="btn small" onClick=${() => setPlacing(true)}>Set position again</button>
            <button class="btn small" onClick=${() => { setTPlaced(Date.now()); act("relocalize"); }}>Search the whole map</button></div>`}
        </div>`)}
      </div>`}
      <h3>New map</h3>
      <button class="btn big" disabled=${!slam.managed || slam.busy}
        onClick=${() => { if (confirm("Start a new map? The current one is lost unless you saved it.")) act("slam_new"); }}>New map</button>
      <h3>Save as</h3>
      <div class="row"><input type="text" class="grow" placeholder="Map name, e.g. house" value=${name}
        onInput=${(/** @type {any} */ e) => setName(e.currentTarget.value)} />
        <button class="btn primary" disabled=${!name.trim() || slam.mode !== "mapping"}
          onClick=${() => act("slam_save", { name: name.trim() }).then((r) => { if (r.ok) setName(""); })}>Save</button></div>
      ${slam.mode === "localization" && html`<div class="hint">Saving is for a map being made: '${slam.map}' is already saved.</div>`}
      <h3>Load a saved map</h3>
      <div class="hint">Load: then you say where the robot is (nothing is guessed). Load here: the same map, but the robot keeps the position it has now (when you just saved the map you are standing in).</div>
      ${maps.length ? html`<div class="row">
          <select class="grow" value=${sel} onChange=${(/** @type {any} */ e) => setPick(e.currentTarget.value)}>
            ${maps.map((/** @type {string} */ m) => html`<option value=${m}>${m}</option>`)}</select>
          <button class="btn" disabled=${!slam.managed || slam.busy} title="Load it, then say where the robot is"
            onClick=${() => { setTLoad(Date.now()); setTPlaced(0); act("slam_load", { name: sel }); }}>Load</button>
          <button class="btn" disabled=${!slam.managed || slam.busy || st?.pose?.frame !== "map"} title="Keep the robot's current position (the map you are on now, just saved)"
            onClick=${() => { setTLoad(Date.now()); setTPlaced(Date.now()); act("slam_load", { name: sel, here: true }); }}>Load here</button></div>`
        : html`<p class="dim">No saved maps yet.</p>`}
      <h3>Robot position</h3>
      <button class=${placing ? "btn primary big" : "btn big"} disabled=${slam.mode !== "localization"}
        onClick=${() => setPlacing(!placing)}>${placing ? "Click where the robot is..." : "Set position"}</button>
    </div>
    <div class="main">
      <${MapView} goalMode=${placing} pendingColor="blue"
        onGoal=${(/** @type {any} */ g) => { setPlacing(false); placeAt(g); }}
        onClear=${() => setPlacing(false)}
        hint=${placing ? "Click where the robot really is; drag to show which way it faces" : state} />
    </div>
  </div>`;
}
