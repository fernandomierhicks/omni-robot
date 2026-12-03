// @ts-check
/* The Calibrate tab's first section (Dec 2: merged from the Sensor mounts page): where the lidar and the IMU really
   sit on the robot and how the odometry scales, measured by driving (omni_console mount_cal.py, omni_calib mounts.py).
   One button runs it (about 4 minutes, on the spot); each run is kept with its numbers so repeat runs show how well
   they agree. "Use these" hands the last passed mounts to robot_frames (its next start); the odometry's factors are
   numbers to put into the firmware's wheel geometry (no parameter takes them yet). The scan plane's height and tilt
   need a board leant on a wall, else they stay the drawing's. The drawn poses (CAD) are the start and the yardstick. */
import { html, useEffect, useState } from "../../vendor/htm-preact-standalone.mjs";
import { useGate } from "../features.js";
import { act, command } from "../ros.js";
import { clock } from "../ui.js";

const NAMES = /** @type {Record<string, string>} */ ({ laser: "Lidar (laser)", imu_link: "IMU (imu_link)",
  d435_link: "D435 (d435_link)" });
const MOUNTED = ["laser", "imu_link", "d435_link"];
const SHORT = /** @type {Record<string, string>} */ ({ laser: "lidar", imu_link: "IMU", d435_link: "D435" });
const mm = (/** @type {number} */ v) => (v * 1000).toFixed(1);
const deg = (/** @type {number} */ v) => v.toFixed(2);

/** The section: measure, results (mounts and odometry), scan plane, drawn poses. */
export function SensorCalibration() {
  const g = useGate("calibrate");
  const [s, setS] = useState(/** @type {any} */ (null));
  const refresh = () => command("calib_mounts").then((r) => { if (r.ok) setS(r.data); });
  useEffect(() => { refresh(); const t = setInterval(refresh, 1000); return () => clearInterval(t); }, []);
  /** @param {string} verb @param {Record<string, any>} [a] */
  const run = async (verb, a = {}) => { const r = await act(verb, a); if (r.ok && r.data) setS(r.data); return r; };
  const live = s?.run;
  const busy = live && ["start", "run", "solving"].includes(live.phase);
  return html`<div class="calib">
      <div class="card">
        <h2>Sensors and odometry</h2>
        <p class="dim" style="margin: 0 0 8px">Open floor with about 1.2 m clear all round and walls or furniture in the
          lidar's view. It turns in 30° steps both ways, drives 1 m out and back in four directions and spins at up to
          2 rad/s, stopping to measure: about 4 minutes, <kbd>Space</kbd> stops it. In order: the lidar's place (the
          circle it draws round the spin centre) and heading (its travel), the IMU's tilt (gravity, the floor's slope
          taken out), heading (the legs) and place (the spin's pull), then the odometry against the lidar. With the
          D435's depth on (Robot › System), the camera too: its height and tilt from the floor, its place and heading
          from the walls the lidar sees. Run it two or three times; when they agree, <b>Use these</b> and restart the
          robot step.</p>
        ${busy ? html`<div class="row"><b class="grow">${live.text}</b>
              <button class="btn small danger" onClick=${() => run("stop")}>Stop</button></div>
            <progress max="1" value=${live.progress} style="width: 100%"></progress>`
          : html`<button class="btn go" disabled=${!g.ok} title=${g.why || ""} onClick=${() => {
              if (confirm("Start the sensor mount run? It turns, drives 0.5 m each way and spins fast: 1 m clear all round.")) run("calib_mounts_start");
            }}>Start</button>`}
        ${live?.phase === "failed" && html`<div class="banner" style="margin-top: 6px">${live.error}</div>`}
      </div>
      ${s && html`<${Results} s=${s} run=${run} />`}
      ${s && html`<${Board} s=${s} run=${run} busy=${busy} gate=${g} />`}
      ${s && html`<${Odometry} s=${s} />`}
      ${s && html`<${Priors} s=${s} run=${run} />`}
    </div>`;
}

/** The odometry against the lidar: forward, sideways and turn factors, the shear, the runs before.
 *  @param {{s: any}} p */
function Odometry({ s }) {
  const runs = s.runs?.odometry || [];
  const r = runs[runs.length - 1];
  const pct = (/** @type {number} */ k) => (k == null || !Number.isFinite(k) ? "–" : `${k.toFixed(4)} (${(100 * (k - 1)).toFixed(1)}%)`);
  return html`<div class="card">
    <h2>Odometry</h2>
    <p class="dim" style="margin: 0 0 8px">How far the robot really moves for what its odometry says (the lidar is the
      yardstick, after its own mount). Put the factors into the firmware's wheel geometry when repeat runs agree: no
      parameter takes them yet, and the firmware is flashed only with you there.</p>
    ${!r ? html`<p class="dim">No run yet.</p>` : html`
      <table class="t"><tbody class="mono">
        <tr><td>Forward</td><td>×${pct(r.value.k_x)}</td><td class="dim">spread ${r.value.k_x_spread ?? "–"}</td></tr>
        <tr><td>Sideways</td><td>×${pct(r.value.k_y)}</td><td class="dim">spread ${r.value.k_y_spread ?? "–"}</td></tr>
        <tr><td>Turning</td><td>×${pct(r.value.k_turn)}</td><td class="dim">spread ${r.value.k_turn_spread ?? "–"}</td></tr>
        <tr><td>Shear</td><td>${r.value.shear != null ? `${(1000 * r.value.shear).toFixed(0)} mm/m` : "–"}</td>
          <td class="dim">sideways slip going forward + forward slip going sideways</td></tr>
      </tbody></table>
      <div class="result"><span class=${r.passed ? "badge green" : "badge"}>${r.passed ? "passed" : "failed"}</span>
        <span class="dim">${clock(r.time)}:</span> ${r.value.summary}
        ${!r.passed && html`<div class="dim">${r.failures.join("; ")}</div>`}</div>
      ${runs.length > 1 && html`<details><summary class="dim">${runs.length} runs</summary>${runs.slice().reverse().map((/** @type {any} */ x) => html`<div class="dim mono" style="font-size: 12px">${clock(x.time)} fwd ${pct(x.value.k_x)} side ${pct(x.value.k_y)} turn ${pct(x.value.k_turn)}</div>`)}</details>`}`}
  </div>`;
}

/** The last run of each sensor against the drawing, its uncertainty, and the runs before it.
 *  @param {{s: any, run: any}} p */
function Results({ s, run }) {
  const rows = MOUNTED.map((k) => ({ k, runs: s.runs?.[k] || [] }));
  const any = rows.some((r) => r.runs.length);
  return html`<div class="card" style="grid-column: span 2">
    <h2>Results</h2>
    ${!any ? html`<p class="dim">No run yet.</p>` : html`
      <${TopView} s=${s} />
      <table class="t"><thead><tr><th></th><th>x</th><th>y</th><th>z (mm)</th><th>roll</th><th>pitch</th><th>yaw (°)</th>
        <th>from drawing</th><th>±</th><th></th></tr></thead><tbody>
        ${rows.map(({ k, runs }) => {
          const r = runs[runs.length - 1];
          if (!r) return html`<tr><td>${NAMES[k]}</td><td colspan="9" class="dim">–</td></tr>`;
          const f = r.value.frame;
          const sg = f.sigma || {};
          const fixed = f.measured?.from_drawing;
          return html`<tr class="mono"><td><b>${NAMES[k]}</b><div class="dim" style="font-size: 11px">${clock(r.time)}</div></td>
            ${f.xyz.map((/** @type {number} */ v) => html`<td>${mm(v)}</td>`)}
            ${f.rpy_deg.map((/** @type {number} */ v) => html`<td>${deg(v)}</td>`)}
            <td>${f.moved_mm} mm, ${f.turned_deg}°</td>
            <td class="dim" style="font-size: 12px">${sg.xy_mm != null ? `xy ${sg.xy_mm} mm` : ""}${sg.yaw_deg != null ? `, yaw ${sg.yaw_deg}°` : ""}${sg.z_mm != null ? `, z ${sg.z_mm} mm` : ""}</td>
            <td><span class=${r.passed ? "badge green" : "badge"}>${r.passed ? "passed" : "failed"}</span></td></tr>
            ${!r.passed && html`<tr><td></td><td colspan="9" class="dim" style="font-size: 12px">${r.failures.join("; ")}</td></tr>`}
            ${fixed && html`<tr><td></td><td colspan="9" class="dim" style="font-size: 12px">${fixed}: the drawing's (not measured by this run)</td></tr>`}`;
        })}
      </tbody></table>
      <${Repeat} rows=${rows} />
      <div class="row" style="margin-top: 8px"><span class="grow dim" style="font-size: 12px">${s.applied
          ? `In use from the next start (${s.applied.frames.join(", ")}, ${clock(s.applied.t)}): ${s.applied.path}`
          : "Not handed to the robot yet. robot_frames takes a passed run within 20 mm and 3° of the drawing below."}</span>
        <button class="btn primary small" onClick=${() => run("calib_mounts_use")}>Use these</button></div>
      <details style="margin-top: 6px"><summary class="dim">What the last runs measured</summary>
        ${rows.map(({ k, runs }) => runs.length ? html`<div style="font-size: 12px; margin-top: 4px"><b>${NAMES[k]}</b>
          <pre class="mono" style="white-space: pre-wrap; margin: 2px 0">${JSON.stringify(runs[runs.length - 1].value.frame.measured, null, 1)}</pre></div>` : "")}
      </details>`}
  </div>`;
}

/** How the recent runs agree: each one's x, y and yaw. @param {{rows: any[]}} p */
function Repeat({ rows }) {
  const many = rows.filter((r) => r.runs.length > 1);
  if (!many.length) return "";
  return html`<details style="margin-top: 6px" open><summary class="dim">Repeat runs (spread shows how well they agree)</summary>
    ${many.map(({ k, runs }) => {
      const xs = runs.map((/** @type {any} */ r) => r.value.frame.xyz), ys = runs.map((/** @type {any} */ r) => r.value.frame.rpy_deg[2]);
      const spread = (/** @type {number[]} */ a) => Math.max(...a) - Math.min(...a);
      return html`<div style="font-size: 12px; margin-top: 4px"><b>${NAMES[k]}</b>: ${runs.length} runs, spread x
        ${mm(spread(xs.map((/** @type {number[]} */ v) => v[0])))} mm, y ${mm(spread(xs.map((/** @type {number[]} */ v) => v[1])))} mm,
        yaw ${deg(spread(ys))}°
        <div class="dim mono">${runs.slice().reverse().map((/** @type {any} */ r) => html`<div>${clock(r.time)} x ${mm(r.value.frame.xyz[0])} y ${mm(r.value.frame.xyz[1])} yaw ${deg(r.value.frame.rpy_deg[2])} ${r.passed ? "" : "(failed)"}</div>`)}</div></div>`;
    })}
  </details>`;
}

/** The robot from above (x forward = up): the drawing's and the measured places, each sensor's x axis.
 *  @param {{s: any}} p */
function TopView({ s }) {
  const R = 0.2325, k = 300;                                     // the bumper's radius (m), px per m
  const P = (/** @type {number[]} */ xyz) => [-xyz[1] * k, -xyz[0] * k];
  /** @param {number[]} xyz @param {number} yawDeg @param {string} cls @param {string} label */
  const mark = (xyz, yawDeg, cls, label) => {
    const [px, py] = P(xyz);
    const a = (yawDeg * Math.PI) / 180;
    const ex = px - Math.sin(a) * 22, ey = py - Math.cos(a) * 22;
    return html`<g class=${cls}><circle cx=${px} cy=${py} r="5" /><line x1=${px} y1=${py} x2=${ex} y2=${ey} />
      <text x=${px + 8} y=${py + 4} font-size="11">${label}</text></g>`;
  };
  const items = [];
  for (const kname of MOUNTED) {
    const d = s.priors?.[kname];
    if (d) items.push(mark(d.xyz, d.rpy_deg[2], "drawn", `${SHORT[kname]} (drawn)`));
    const r = (s.runs?.[kname] || []).slice(-1)[0];
    if (r) items.push(mark(r.value.frame.xyz, r.value.frame.rpy_deg[2], "meas", SHORT[kname]));
  }
  return html`<svg viewBox="-80 -80 160 160" style="width: 260px; float: right; margin: 0 0 8px 12px"
      class="mounts-top"><style>
      .mounts-top .drawn { stroke: var(--dim, #888); fill: none; stroke-dasharray: 2 2 }
      .mounts-top .drawn text { fill: var(--dim, #888); stroke: none }
      .mounts-top .meas { stroke: var(--accent, #2a8); fill: var(--accent, #2a8) }
      .mounts-top .meas line { stroke-width: 2 }
      .mounts-top .meas text { stroke: none }</style>
    <g transform="scale(0.5)">
      <circle cx="0" cy="0" r=${R * k} fill="none" stroke="currentColor" stroke-opacity="0.35" />
      <line x1="0" y1="0" x2="0" y2=${-R * k} stroke="currentColor" stroke-opacity="0.2" />
      <text x="4" y=${-R * k + 14} font-size="12" fill="currentColor" opacity="0.5">front</text>
      <circle cx="0" cy="0" r="3" fill="currentColor" opacity="0.5" />
      ${items}
    </g></svg>`;
}

/** The scan plane: a board leant on a wall, measured from two distances. @param {{s: any, run: any, busy: any, gate: any}} p */
function Board({ s, run, busy, gate }) {
  const [foot, setFoot] = useState("0.55");
  const [top, setTop] = useState("0.40");
  const pl = s.plane;
  return html`<div class="card">
    <h2>Scan plane (height and tilt)</h2>
    <p class="dim" style="margin: 0 0 8px">Lean a stiff flat board (40 cm wide or more) on a wall, its foot square to the
      wall. Measure on its face: how far its foot stands out from the wall, and how high it touches the wall. Put the
      robot about 0.8 m from the board, facing it, with wall showing beside the board, and press Measure: it turns
      round in four steps. Then again from about 2.5 m. The beam's height where it meets the board gives the lidar's
      height and tilt over the floor.</p>
    <div class="row">Foot out <input type="number" step="0.005" style="width: 70px" value=${foot}
        onInput=${(/** @type {any} */ e) => setFoot(e.currentTarget.value)} /> m
      Touches at <input type="number" step="0.005" style="width: 70px" value=${top}
        onInput=${(/** @type {any} */ e) => setTop(e.currentTarget.value)} /> m up
      <button class="btn go small" disabled=${busy || !gate.ok} title=${gate.why || ""}
        onClick=${() => run("calib_board", { foot: parseFloat(foot), top: parseFloat(top) })}>Measure here</button></div>
    ${(s.boards || []).length > 0 && html`<div class="dim" style="font-size: 12px; margin-top: 6px">
      ${s.boards.map((/** @type {any} */ b, /** @type {number} */ i) => html`<div>${i + 1}. ${clock(b.t)}: board ${b.gap_mm.join(" / ")} mm out from the wall at the beam (the wall ${b.wall_m.map((/** @type {number} */ w) => w.toFixed(2)).join(" / ")} m away)</div>`)}
      <button class="btn small" style="margin-top: 4px" onClick=${() => run("calib_board_clear")}>Clear</button></div>`}
    ${pl ? html`<div class="result">Scan plane ${mm(pl.z)} mm over the floor (±${mm(pl.sigma_z_m)}), roll
        ${deg((pl.roll * 180) / Math.PI)}°, pitch ${deg((pl.pitch * 180) / Math.PI)}° (±${deg(pl.sigma_tilt_deg)}),
        ${pl.n} points from ${pl.places} views, rms ${mm(pl.rms_m)} mm. The next mount run uses it.</div>`
      : (s.boards || []).length > 0 && html`<div class="dim" style="margin-top: 4px">Measure from a second distance to fit the plane.</div>`}
  </div>`;
}

/** The drawn poses (CAD), mm and degrees. @param {{s: any, run: any}} p */
function Priors({ s, run }) {
  const [v, setV] = useState(/** @type {any} */ (null));
  useEffect(() => {
    if (!v && s.priors) {
      setV(Object.fromEntries(Object.entries(s.priors).map(([k, p]) => [k, {
        xyz: p.xyz.map((/** @type {number} */ x) => (x * 1000).toFixed(1)), rpy: p.rpy_deg.map(String) }])));
    }
  }, [s.priors]);
  if (!v) return "";
  /** @param {string} k @param {"xyz"|"rpy"} part @param {number} i @param {string} val */
  const set = (k, part, i, val) => setV({ ...v, [k]: { ...v[k], [part]: v[k][part].map((/** @type {string} */ x, /** @type {number} */ j) => (j === i ? val : x)) } });
  const save = () => run("calib_priors", Object.fromEntries(Object.entries(v).map(([k, p]) => [k, {
    xyz: p.xyz.map((/** @type {string} */ x) => parseFloat(x) / 1000), rpy_deg: p.rpy.map(parseFloat) }])));
  return html`<div class="card">
    <h2>Drawn poses (CAD)</h2>
    <p class="dim" style="margin: 0 0 8px">On base_link: the floor under the spin centre, x forward, y left, z up. The
      run starts from these and compares with them; robot_frames refuses a result more than 20 mm or 3° away (a wrong
      drawing or a moved sensor). The lidar's yaw is where its 0° mark points; the IMU's axes are its board's x, y, z;
      the D435's place is its depth origin (the left imager) and its pitch the mount's tilt down (10, 15 or 20°).</p>
    <table class="t"><thead><tr><th></th><th>x</th><th>y</th><th>z (mm)</th><th>roll</th><th>pitch</th><th>yaw (°)</th></tr></thead><tbody>
      ${Object.keys(v).map((k) => html`<tr><td>${NAMES[k] || k}</td>
        ${[0, 1, 2].map((i) => html`<td><input type="number" step="0.5" style="width: 64px" value=${v[k].xyz[i]}
          onInput=${(/** @type {any} */ e) => set(k, "xyz", i, e.currentTarget.value)} /></td>`)}
        ${[0, 1, 2].map((i) => html`<td><input type="number" step="0.5" style="width: 56px" value=${v[k].rpy[i]}
          onInput=${(/** @type {any} */ e) => set(k, "rpy", i, e.currentTarget.value)} /></td>`)}</tr>`)}
    </tbody></table>
    <button class="btn small primary" style="margin-top: 6px" onClick=${save}>Save</button>
  </div>`;
}
