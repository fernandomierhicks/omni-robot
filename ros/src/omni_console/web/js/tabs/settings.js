// @ts-check
/* Robot › Settings: every console setting in one place, grouped by the feature it belongs to (the same rows the
   feature pages show), and every robot node's ROS 2 parameters drawn from the node's own descriptions (omni_cpp
   params.hpp / omni_params: description, range, read-only or live; their robot values come from omni_bringup's
   robot.yaml). The parameters are read through each node's standard rcl_interfaces services over rosbridge, on
   demand: a new node or parameter appears here with no page change. A live parameter can be changed once edits are
   unlocked; the node checks its range and says no otherwise. A change lasts until the node restarts: put a value that
   should stay in robot.yaml.
   Driving aids (Dec 2, Fernando: one place for them): the lidar drive guard, traction control, the D435's obstacles
   (the robot step's depth switch: it takes a restart) and the mood's pace, each with what it is doing now. Their
   settings carry the tab "settings". */
import { html, useEffect, useState } from "../../vendor/htm-preact-standalone.mjs";
import { features } from "../features.js";
import { getRos, note, store, useStore } from "../ros.js";
import { runningStep, saveStepArgs, startStep, stepArgs } from "../system.js";
import { HelpBox, SettingsForm } from "../ui.js";
import { tractionCard } from "./base.js";

const TRACTION = ["traction.on", "traction.slip", "traction.shortfall", "traction.a_min", "traction.recover"];

/** The driving aids, side by side: each one's switch, its tuning and what it is doing now. */
function DrivingAids() {
  const s = useStore("status", "supervisor");
  const st = s.status;
  const row = st?.preflight?.rows?.find((/** @type {any} */ r) => r.id === "guard");
  return html`<h2 style="margin: 0 0 6px">Driving aids</h2>
    <div class="row" style="align-items: stretch; gap: 10px; flex-wrap: wrap; margin-bottom: 10px">
      <div class="card" style="flex: 1 1 260px">
        <h2>Lidar drive guard</h2>
        <div class="kv"><span class="k">now</span>${!row || row.state === "na" ? html`<span class="dim">${row?.detail || "no status yet"}</span>`
          : html`<span class=${row.state === "ok" ? "ok" : "warn"}>${row.detail}</span>`}</div>
        <${SettingsForm} tab="settings" title="" only=${["manual.obstacle_stop"]} />
      </div>
      <div class="card" style="flex: 1 1 300px">
        <h2>Traction control</h2>
        ${tractionCard(st?.traction)}
        <${SettingsForm} tab="settings" title="" only=${["traction.on"]} />
        <details class="group"><summary class="dim" style="font-weight: 400">Tuning</summary>
          <${SettingsForm} tab="settings" title="" only=${TRACTION.slice(1)} /></details>
        <p class="dim" style="font-size: 12px; margin: 6px 0 0">Its chart: <a href="#base">Sensors › Base</a>.</p>
      </div>
      <${DepthObstacles} st=${st} sup=${s.supervisor} />
      <div class="card" style="flex: 1 1 240px">
        <h2>Mood and pace</h2>
        <${SettingsForm} tab="settings" title="" only=${["emotion.nav"]} />
      </div>
    </div>`;
}

/** The D435's obstacles (the height map: what the lidar misses, drops). On the robot a part of the robot step
 *  (robot_steps.json "depth", off by default for the Pi's CPU), so switching it takes a restart; the sim's arm step
 *  always runs it (depth_layer:=height). @param {{st: any, sup: any}} p */
function DepthObstacles({ st, sup }) {
  const step = (sup?.steps || []).find((/** @type {any} */ x) => (x.args || []).some((/** @type {any} */ a) => a.key === "depth"));
  const [args, setArgs] = useState(() => (step ? stepArgs(step) : {}));
  useEffect(() => { if (step) setArgs(stepArgs(step)); }, [step?.id]);
  const run = runningStep();
  const live = run && step && run.step === step.id ? run.args?.depth ?? "false" : null;
  const want = args.depth ?? "false";
  const f = st?.floor;
  const now = !st ? html`<span class="dim">no status yet</span>`
    : !f ? html`<span class="dim">not running: no height map</span>`
      : f.blind ? html`<span class="warn">blind: ${f.blind}</span>` : html`<span class="ok">seeing the floor</span>`;
  /** @param {boolean} on */
  const set = (on) => { const n = { ...args, depth: on ? "true" : "false" }; setArgs(n); saveStepArgs(step.id, n); };
  return html`<div class="card" style="flex: 1 1 280px">
    <h2>D435 obstacles</h2>
    <p class="dim" style="font-size: 12px; margin: 0 0 6px">The depth camera's height map: toys, shoes and drops the
      lidar can't see, as a Nav2 layer. Costs CPU on the Pi (the driver ~7% of a core, the map ~15%).</p>
    <div class="kv"><span class="k">now</span>${now}</div>
    ${sup?.sim ? html`<p class="dim" style="font-size: 12px">Always on in the sim's arm robot (depth_layer:=height).</p>`
      : !step ? html`<p class="dim" style="font-size: 12px">${sup === false ? "Needs the robot's supervisor (Robot › System)." : "No robot step with a depth switch."}</p>`
      : html`<label class="row" style="gap: 6px; margin-top: 6px"><input type="checkbox" checked=${want === "true"}
            onChange=${(/** @type {any} */ e) => set(e.currentTarget.checked)} /> Run the D435's depth with the robot</label>
          ${live !== null && live !== want && html`<div class="row" style="margin-top: 6px; gap: 6px">
            <span class="warn" style="font-size: 12px">Running ${live === "true" ? "with" : "without"} it: takes a restart.</span>
            <button class="btn small" onClick=${() => { if (confirm("Restart the robot's software? The robot ramps to a stop.")) startStep(step.id, args); }}>
              Restart now</button></div>`}
          ${live === null && html`<p class="dim" style="font-size: 12px">Applies at the next start.</p>`}`}
  </div>`;
}

const ROSLIB = /** @type {any} */ (window).ROSLIB;
const TYPE = ["unset", "bool", "integer", "double", "string", "bytes", "bool[]", "integer[]", "double[]", "string[]"];
const FIELD = [null, "bool_value", "integer_value", "double_value", "string_value", "byte_array_value", "bool_array_value",
  "integer_array_value", "double_array_value", "string_array_value"];
const ROS_OWN = /^(use_sim_time|qos_overrides\.|start_type_description_service)/;

/** Call a node's parameter service. @param {string} node @param {string} srv @param {string} type @param {any} req
 *  @returns {Promise<any>} */
function call(node, srv, type, req) {
  return new Promise((resolve, reject) => {
    const ros = getRos();
    if (!ros || store.conn !== "open") { reject(new Error("not connected")); return; }
    const timer = setTimeout(() => reject(new Error("no answer")), 4000);
    new ROSLIB.Service({ ros, name: `${node}/${srv}`, serviceType: `rcl_interfaces/srv/${type}` }).callService(
      new ROSLIB.ServiceRequest(req), (/** @type {any} */ r) => { clearTimeout(timer); resolve(r); },
      (/** @type {any} */ e) => { clearTimeout(timer); reject(new Error(String(e))); });
  });
}

export function SettingsTab() {
  const s = useStore("schema", "conn");
  const list = features();
  const tabs = new Set((s.schema?.settings || []).flatMap((/** @type {any} */ x) => x.tabs));
  tabs.delete("settings");                       // the driving aids: drawn on their own, on the right
  const groups = [...list.filter((x) => tabs.has(x.id)).map((x) => [x.id, x.label]),
    ...[...tabs].filter((t) => !list.some((x) => x.id === t)).map((t) => [t, t === "ai" ? "AI control" : t])];
  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="settings">
        <ul><li>Left: console settings, applied at once.</li><li>Right: each node's ROS parameters, until it restarts.</li></ul>
      <//>
      ${!s.schema && html`<p class="dim">Settings appear when the robot answers.</p>`}
      ${groups.map(([id, label]) => html`<details key=${id} class="group" open=${id === "manual"}>
        <summary>${label}</summary><${SettingsForm} tab=${id} title="" /></details>`)}
    </div>
    <div class="main full"><${DrivingAids} /><${RosParams} /></div>
  </div>`;
}

function RosParams() {
  const s = useStore("conn");
  const [nodes, setNodes] = useState(/** @type {string[]} */ ([]));
  const [node, setNode] = useState("");
  const [rows, setRows] = useState(/** @type {any[] | null} */ (null));
  const [err, setErr] = useState("");
  const [filter, setFilter] = useState("");
  const [own, setOwn] = useState(false);
  const [edit, setEdit] = useState(false);
  useEffect(() => {
    const ros = getRos();
    if (!ros || s.conn !== "open") return;
    ros.getNodes((/** @type {string[]} */ n) => {
      const sorted = n.filter((x) => !x.includes("_ros2cli_") && !x.startsWith("/rosapi") && !x.startsWith("/rosbridge")).sort();
      setNodes(sorted);
      setNode((cur) => cur || sorted.find((x) => /mode_manager|mcu_link|omni/.test(x)) || sorted[0] || "");
    }, () => {});
  }, [s.conn]);
  const load = async (/** @type {string} */ n) => {
    setRows(null); setErr("");
    try {
      const names = (await call(n, "list_parameters", "ListParameters", { prefixes: [], depth: 0 })).result.names.sort();
      const [d, v] = await Promise.all([call(n, "describe_parameters", "DescribeParameters", { names }),
        call(n, "get_parameters", "GetParameters", { names })]);
      setRows(names.map((name, i) => ({ name, d: d.descriptors[i] || {}, v: v.values[i] || {} })));
    } catch (e) { setErr(`${n}: ${/** @type {Error} */ (e).message}`); setRows([]); }
  };
  useEffect(() => { if (node) load(node); }, [node, s.conn]);
  const shown = (rows || []).filter((r) => (own || !ROS_OWN.test(r.name)) && r.name.toLowerCase().includes(filter.toLowerCase()));
  return html`<div class="card">
    <h2>ROS parameters</h2>
    <div class="row" style="flex-wrap: wrap; gap: 8px">
      <select value=${node} onChange=${(/** @type {any} */ e) => setNode(e.currentTarget.value)}>
        ${nodes.map((n) => html`<option value=${n}>${n}</option>`)}</select>
      <input type="text" placeholder="filter" value=${filter} onInput=${(/** @type {any} */ e) => setFilter(e.currentTarget.value)} />
      <label class="row"><input type="checkbox" checked=${own} onChange=${(/** @type {any} */ e) => setOwn(e.currentTarget.checked)} /> ROS's own</label>
      <label class="row" title="Live parameters can be changed while the node runs; it checks the range"><input type="checkbox" checked=${edit}
        onChange=${(/** @type {any} */ e) => setEdit(e.currentTarget.checked)} /> allow edits</label>
      <button class="btn small" onClick=${() => node && load(node)}>Refresh</button>
    </div>
    ${err && html`<p class="err">${err}</p>`}
    ${rows === null ? html`<p class="dim">${s.conn === "open" ? "Reading..." : "Not connected to the robot."}</p>`
      : html`<table class="params">${shown.map((r) => html`<${Param} key=${r.name} node=${node} r=${r} edit=${edit} reload=${() => load(node)} />`)}</table>
        ${!shown.length && html`<p class="dim">No parameters${filter ? " match" : ""}.</p>`}`}
  </div>`;
}

/** @param {{node: string, r: any, edit: boolean, reload: () => void}} p */
function Param({ node, r, edit, reload }) {
  const t = r.v.type ?? r.d.type ?? 0;
  const field = FIELD[t];
  const val = field ? r.v[field] : null;
  const [draft, setDraft] = useState(/** @type {string | null} */ (null));
  const fr = r.d.floating_point_range?.[0], ir = r.d.integer_range?.[0];
  const range = fr ? `${fr.from_value} … ${fr.to_value}` : ir ? `${ir.from_value} … ${ir.to_value}` : "";
  const scalar = t >= 1 && t <= 4;
  const canEdit = edit && !r.d.read_only && scalar;
  const send = async () => {
    if (draft === null) return;
    const value = { type: t, [field || "string_value"]: t === 1 ? draft === "true" : t === 2 ? parseInt(draft, 10) : t === 3 ? parseFloat(draft) : draft };
    try {
      const res = await call(node, "set_parameters", "SetParameters", { parameters: [{ name: r.name, value }] });
      const ok = res.results?.[0]?.successful;
      note(ok ? "info" : "error", ok ? `${node} ${r.name} = ${draft}` : `${node} ${r.name}: ${res.results?.[0]?.reason || "refused"}`);
      setDraft(null);
      reload();
    } catch (e) { note("error", `${node} ${r.name}: ${/** @type {Error} */ (e).message}`); }
  };
  const shownVal = Array.isArray(val) ? `[${val.join(", ")}]` : String(val);
  return html`<tr>
    <td class="mono">${r.name}<div class="dim" style="font-size: 12px; font-family: var(--sans)">${r.d.description || ""}</div></td>
    <td class="mono">${canEdit
      ? html`<input type="text" style="width: 9em" value=${draft ?? shownVal} onInput=${(/** @type {any} */ e) => setDraft(e.currentTarget.value)}
          onKeyDown=${(/** @type {any} */ e) => { if (e.key === "Enter") send(); }} onBlur=${send} />`
      : shownVal}</td>
    <td class="dim" style="font-size: 12px">${TYPE[t] || t}${range ? ` · ${range}` : ""}</td>
    <td>${r.d.read_only ? html`<span class="badge">read-only</span>` : html`<span class="badge green">live</span>`}</td>
  </tr>`;
}
