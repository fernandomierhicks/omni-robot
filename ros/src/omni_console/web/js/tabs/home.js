// @ts-check
/* Home, the console's mission control and the first page a person sees (the iPad too). Dec 5 overhaul
   (https://claude.ai/artifact/SfaHorgGpoLU9Ahyu11uWp): the tasks as one-line rows with icons, in the robot's fixed
   order by complexity (console_defs HOME_ORDER: Move, Errands, Play and talk), greyed in place with the robot's reason
   when they can't start; a row opens its Start (or Stop, Cancel) and its page. The map takes the middle (Dec 5,
   Fernando: rectangular, as large as fits; turn it with ⟲ / ⟳) and is Go To's too: tap where to go (drag for the
   heading), Go; a saved place from the list. The camera and the activity (what ran, whoever started it, and the
   latest messages) take a narrow column on the right. The status
   band above has the health, the limits and STOP. When the robot's software isn't running, the supervisor starts it
   from here. */
import { html, useEffect, useState } from "../../vendor/htm-preact-standalone.mjs";
import { availability, features, start, useGate, visible } from "../features.js";
import { Icon } from "../icons.js";
import { MapView } from "../mapview.js";
import { act, command, useStore } from "../ros.js";
import { runningStep, startStep, stepArgs } from "../system.js";
import { clock } from "../ui.js";
import { streamUrl } from "./vision.js";

const NAV = ["GOTO", "EXPLORE", "PATROL"];
const STATE_CLS = { running: "green", done: "", failed: "red", stopped: "orange", replaced: "" };

/** The camera Home shows: the floor camera's colour first. @param {string[]} imgs */
export function mainCamera(imgs) {
  const score = (/** @type {string} */ t) => (/depth|ir|infra/i.test(t) ? 0 : /d435.*colou?r|color|front/i.test(t) ? 3
    : /arm_cam|wrist/i.test(t) ? 1 : 2);
  return imgs.slice().sort((a, b) => score(b) - score(a))[0];
}

export function HomeTab() {
  const s = useStore("status", "conn", "supervisor", "schema");
  const st = s.status;
  const sup = s.supervisor;
  const run = runningStep();
  const list = features();
  const stepOf = (/** @type {string} */ id) => sup?.steps?.find((/** @type {any} */ x) => x.id === id);
  const startSw = (/** @type {string} */ id) => { const step = stepOf(id); if (step) startStep(id, stepArgs(step)); };
  const up = s.conn === "open" && !!st;
  const robotStep = sup && (stepOf("arm") ? "arm" : stepOf("robot") ? "robot" : sup.steps?.[0]?.id);
  const homeStep = stepOf("arm") ? "arm" : stepOf("robot") ? "robot" : "";
  // the robot's order (an older robot without it: its cards, as listed)
  const ranked = list.filter((x) => x.home && visible(x, st)).sort((a, b) => (a.rank ?? 0) - (b.rank ?? 0));
  const tasks = ranked.length ? ranked : list.filter((x) => x.card && visible(x, st)).map((x) => ({ ...x, home: "Tasks" }));
  const live = tasks.find((x) => !!x.mission && st?.mission === x.mission);
  const [sel, setSel] = useState(/** @type {string | null} */ (null));
  const chosen = sel ?? live?.id ?? null;
  const motorsF = list.find((x) => x.id === "motors");
  const testOnly = up && !!motorsF && tasks.some((x) => x.id === "manual" && !availability(x, st).ok)
    && availability(motorsF, st).ok && (st.mcu?.dm_err || []).some((/** @type {number} */ e) => e !== 255);
  const catchWorld = up && !list.some((x) => x.id === "catch" && availability(x, st).ok) && stepOf("catch");
  const v = st?.vision;
  const cam = v?.video_port && v.images?.length ? mainCamera(v.images) : null;
  let section = "";
  return html`<div class="home2">
    <div class="card tasks">
      ${!up && html`<div class="start-sw">
        <b>${run ? "Starting the robot's software..." : "The robot's software isn't running"}</b>
        <div class="dim">${run ? `${run.label}: ${run.state}, ${run.uptime_s ?? 0} s (System: its log)` : sup ? "" : "Start a step in the Launcher (or omni.sh)."}</div>
        ${!run && robotStep && html`<button class="btn go" onClick=${() => startSw(robotStep)}>Start the robot</button>`}</div>`}
      ${tasks.map((x) => {
        const head = x.home !== section ? (section = x.home, html`<div class="grp" key=${`g-${x.home}`}>${x.home}</div>`) : null;
        return html`${head}<${TaskRow} key=${x.id} x=${x} st=${st} open=${chosen === x.id}
          onSel=${() => setSel(chosen === x.id ? "" : x.id)} />`;
      })}
      ${testOnly && html`<div class="tr warnrow"><${Icon} name="motor" /><span class="nm">Motor test
        <span class="why">Driving is off until all four motors answer: turn the ones that do, wheels off the ground</span></span>
        <a class="btn small" href="#motors">Open</a></div>`}
      ${catchWorld && html`<p class="dim small">The parked catch robot plays in its own sim world:
        <button class="btn small" onClick=${() => startSw("catch")}>Switch to the catch world</button></p>`}
      ${up && list.some((x) => x.id === "catch" && availability(x, st).ok) && run?.step === "catch" && homeStep && html`<p class="dim small">
        <button class="btn small" onClick=${() => startSw(homeStep)} title="Back to the home, where the other modes are">Back to the home</button></p>`}
    </div>
    <div class="card map-sq"><${HomeMap} st=${st} up=${up} schema=${s.schema} /></div>
    <div class="hside">
      <div class="card view-cam">
        ${cam ? html`<img alt=${cam} title=${cam} src=${streamUrl(location.hostname || "localhost", v.video_port, cam)} />`
          : html`<p class="dim">${up ? (v?.video_port ? "No camera stream" : "No camera: web_video_server isn't running") : "–"}</p>`}
        ${cam && html`<div class="dim mono" style="font-size: 11px">${cam} · <a href="#cameras">all cameras</a></div>`}
      </div>
      <div class="card activity"><${Activity} n=${st?.activity_n} up=${up} /><${Messages} /></div>
    </div>
  </div>`;
}

/** Home's map, Go To's too (Dec 5, Fernando: no trip to the Map workspace): tap where to go, drag for the heading,
 *  then Go (or Enter); Clear (or Esc, or a right-click). A saved place goes from the list on the map. Cancel while it
 *  drives. Greyed with the robot's reason, like Go To's page (features.js useGate).
 *  @param {{st: any, up: boolean, schema: any}} p */
function HomeMap({ st, up, schema }) {
  const g = useGate("goto");
  const places = schema?.places || {};
  const [pending, setPending] = useState(/** @type {{x: number, y: number, yaw: number, name?: string} | null} */ (null));
  const going = st?.mission === "GOTO";
  const nav = !!st?.caps?.nav;
  const go = () => { if (pending && g.ok) act("goto", pending).then((r) => { if (r.ok) setPending(null); }); };
  useEffect(() => {
    /** @param {KeyboardEvent} e */
    const k = (e) => {
      const t = /** @type {HTMLElement} */ (e.target);
      if (t && ["INPUT", "SELECT", "TEXTAREA"].includes(t.tagName)) return;
      if (e.key === "Enter") go();
      if (e.key === "Escape") setPending(null);
    };
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  });
  const names = Object.keys(places);
  const hint = !up ? "" : pending ? "Go sends it; tap again to move it" : going ? `Going to ${st.goal?.name || "a point"}${st.task ? ` · ${st.task}` : ""}`
    : nav ? "Tap where to go (drag for the heading)" : st.task || "";
  return html`<${MapView} goalMode=${up && nav} pending=${pending} places=${places} zones=${schema?.zones} edges=${schema?.edges}
    slow=${schema?.slow} rooms=${schema?.rooms} onGoal=${(/** @type {any} */ p) => setPending(p)} onClear=${() => setPending(null)}
    hint=${hint}>
    <div class="mapgo">
      ${pending && !g.ok && html`<div class="why">${g.why}</div>`}
      ${pending && html`<button class="btn go" onClick=${go} disabled=${!g.ok}>Go</button>
        <button class="btn" onClick=${() => setPending(null)}>Clear</button>`}
      ${going && !pending && html`<button class="btn danger" onClick=${() => act("cancel")} title="Stop going there; the motors stay on">Cancel</button>`}
      ${!pending && !going && up && nav && names.length > 0 && html`<select class="places" value="" title="Go to a saved place"
        onChange=${(/** @type {any} */ e) => { const n = e.currentTarget.value; const q = places[n]; if (q) setPending({ x: q[0], y: q[1], yaw: q[2], name: n }); }}>
        <option value="">Go to a place…</option>${names.map((n) => html`<option value=${n}>${n}</option>`)}</select>`}
    </div>
  <//>`;
}

/** One task: its icon, name and state (or why it can't start); open: its Start / Stop / Cancel and its page.
 *  @param {{x: any, st: any, open: boolean, onSel: () => void}} p */
function TaskRow({ x, st, open, onSel }) {
  const a = availability(x, st);
  const live = !!x.mission && st?.mission === x.mission;
  // what it waits on ("Motors · IMU · Lidar"); the whole reason on hover and on its page
  const short = a.why.split("; ").map((w) => (/^[A-Z][\w ]{1,24}: /.test(w) ? w.split(": ")[0] : w)).join(" · ");
  const cls = `tr${live ? " live" : ""}${open ? " sel" : ""}${a.ok || live ? "" : " off"}`;
  return html`<div class=${cls}>
    <button class="trh" onClick=${onSel} title=${a.ok || live ? x.card : a.why}>
      <${Icon} name=${x.id} />
      <span class="nm">${x.label}${live ? html`<span class="why">${st.task || "running"}</span>`
        : !a.ok ? html`<span class="why">${short}</span>` : null}</span>
      <span class="st">${live ? html`<span class="run">running</span>` : a.ok ? html`<span class="dim">ready</span>` : "—"}</span>
    </button>
    ${open && html`<div class="go">
      ${x.card && html`<div class="dim small">${x.card}</div>`}
      <div class="row" style="gap: 6px">
        ${x.start && !live && html`<button class="btn go small" disabled=${!a.ok} title=${a.ok ? "" : a.why} onClick=${() => start(x, act)}>Start</button>`}
        ${live && NAV.includes(st.mission) && html`<button class="btn small" onClick=${() => act("cancel")} title="Stop the task; the motors stay on">Cancel</button>`}
        ${live && html`<button class="btn danger small" onClick=${() => act("stop")}>Stop</button>`}
        <a class=${`btn small${x.start || !a.ok ? "" : " primary"}`} href=${`#${x.id}`}>${x.start ? "Page" : "Open"}</a>
      </div></div>`}
  </div>`;
}

/** What ran, newest first. Asked for again when the status's activity_n changes. @param {{n: number | undefined, up: boolean}} p */
function Activity({ n, up }) {
  const [items, setItems] = useState(/** @type {any[]} */ ([]));
  useEffect(() => {
    if (!up) return;
    command("activity").then((r) => { if (r.ok) setItems(r.data.items); });
  }, [n, up]);
  return html`<h3>Activity</h3>
    ${items.length ? items.slice(0, 8).map((x) => html`<div class="ev" key=${x.n}>
      <span class="mono dim">${clock(x.t0)}</span>
      <span>${x.label}${x.result && x.result !== x.label ? html`<span class="dim"> → ${x.result}</span>` : ""}
        <span class="dim"> · ${x.who}${x.t1 ? ` · ${fmtUp(Math.round(x.t1 - x.t0))}` : ""}</span></span>
      <span class=${`badge ${STATE_CLS[/** @type {keyof typeof STATE_CLS} */ (x.state)] ?? ""}`}>${x.state}</span></div>`)
      : html`<p class="dim small">Nothing has run yet.</p>`}`;
}

/** The latest messages (the band's ticker has them all). */
function Messages() {
  const s = useStore("events");
  const evs = s.events.slice(-6).reverse();
  if (!evs.length) return null;
  return html`<h3>Messages</h3>${evs.map((/** @type {any} */ e, /** @type {number} */ i) => html`<div class="ev" key=${i}>
    <span class="mono dim">${clock(e.t)}</span><span>${e.text}</span>
    <span class=${`dim ${e.level === "error" ? "err" : e.level === "warn" ? "warn" : ""}`}>${e.level}</span></div>`)}`;
}

/** @param {number} s */
export function fmtUp(s) {
  if (s < 90) return `${s} s`;
  if (s < 5400) return `${Math.round(s / 60)} min`;
  return `${(s / 3600).toFixed(1)} h`;
}
