// @ts-check
/* Sensors › VIO (design.md 4.15, proposal): the stereo visual-inertial odometry as the robot runs it. OpenVINS on the
   forward pair and its IMU, started and judged by omni_vio's vio_monitor (/vio/status, 2 Hz, in the console's status as
   `vio`; /vio/path, 1 Hz). The track image (OpenVINS's trackhist) comes through web_video_server as image_preview's JPEG
   (never rosbridge). Charts: features per update, update rate, latency and processing time, speed from VIO against the
   wheels, slip; tiles: health, drift against SLAM (and the sim's truth), the wheels' factors VIO measures. The map shows
   VIO's path (dashed orange) beside SLAM's (green). Cameras (vio_view.js): the pair's frames with switchable
   annotations, Freeze and step, OpenVINS's own track image. Only with the VIO pair (vio:=true); "VIO odometry" (Settings, and
   the status band's guards) sets whether it feeds the EKF. */
import { html, useEffect, useRef, useState } from "../../vendor/htm-preact-standalone.mjs";
import { Chart, makeBuffer, push } from "../chart.js";
import { MapView } from "../mapview.js";
import { act, useStore, useTopic } from "../ros.js";
import { Banner, HelpBox } from "../ui.js";
import { VioViewer } from "./vio_view.js";

const SPAN = 60;                         // s of charts

/** @param {number | null | undefined} v @param {number} [dp] @param {string} [unit] */
const num = (v, dp = 1, unit = "") => (v == null || !Number.isFinite(v) ? "—" : `${v.toFixed(dp)}${unit}`);
/** @param {number[] | null | undefined} v */
const speed = (v) => (v ? Math.hypot(v[0], v[1]) : null);

/** One reading in a tile. @param {{label: string, value: any, cls?: string, tip?: string}} p */
function Tile({ label, value, cls = "", tip = "" }) {
  return html`<div class="card" style="min-width: 120px; flex: 1" title=${tip}>
    <div class="dim" style="font-size: 12px">${label}</div>
    <div class=${cls} style="font-size: 20px; font-weight: 600">${value}</div></div>`;
}

export function VioTab() {
  const s = useStore("status", "conn");
  const v = s.status?.vio;
  const bufs = useRef({ feat: makeBuffer(2, SPAN), rate: makeBuffer(1, SPAN), time: makeBuffer(4, SPAN),
    speed: makeBuffer(2, SPAN), slip: makeBuffer(1, SPAN) }).current;
  const slamTrail = useRef(/** @type {number[][]} */ ([]));
  const [vioPath, setVioPath] = useState(/** @type {number[][]} */ ([]));
  useTopic("/vio/path", (d) => { if (d && Array.isArray(d.xy)) setVioPath(d.xy); });
  useEffect(() => {                      // a new status: into the charts (2 Hz)
    if (!v) return;
    const t = performance.now() / 1000;
    push(bufs.feat, t, [v.features?.msckf ?? null, v.features?.slam ?? null]);
    push(bufs.rate, t, [v.update_hz ?? null]);
    push(bufs.time, t, [v.latency_ms ?? null, v.latency_p95_ms ?? null, v.proc_ms ?? null, v.track_ms ?? null]);
    push(bufs.speed, t, [speed(v.v_vio), speed(v.v_wheels)]);
    push(bufs.slip, t, [v.slip_pct ?? null]);
  }, [v]);
  const pose = s.status?.pose;
  useEffect(() => {                      // SLAM's path while the page is open, for the map
    if (!pose || pose.frame !== "map") return;
    const tr = slamTrail.current, last = tr[tr.length - 1];
    if (!last || Math.hypot(pose.x - last[0], pose.y - last[1]) > 0.05) tr.push([pose.x, pose.y]);
    if (tr.length > 3000) tr.splice(0, tr.length - 3000);
  }, [pose?.x, pose?.y]);
  const host = location.hostname || "localhost";
  const port = s.status?.vision?.video_port;
  const st = v?.state;
  const cls = st === "OK" ? "ok" : st === "LOST" ? "err" : "warn";
  const d = v?.drift || {};
  /** @param {string} k */
  const drift = (k) => (d[k]?.pct != null ? `${d[k].pct.toFixed(1)} %` : "—");
  /** @param {string} k */
  const yawd = (k) => (d[k]?.yaw_deg_m != null ? `${d[k].yaw_deg_m.toFixed(2)} °/m` : "");
  const f = v?.factors;
  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="vio">
        <ul><li>The forward stereo pair and its IMU give the robot's motion from what the cameras see (OpenVINS).</li>
          <li>While it is <b>OK</b> and <b>VIO odometry</b> is on, its velocity goes into the odometry beside the wheels,
            and the SLAM speed guard trusts odometry further (1.5 m instead of 0.6).</li>
          <li>It starts when the robot stands still; <b>Restart</b> starts it again (hold the robot still).</li>
          <li>Map: SLAM's path green, VIO's dashed orange.</li></ul>
      <//>
      ${!v ? html`<${Banner} title="VIO isn't running.">It runs only with the VIO pair: the arm step with
          <span class="mono">vio:=true</span> (the sim; design.md 4.15). The real robot has no cameras for it yet.<//>`
        : st === "LOST" ? html`<${Banner} red title="VIO lost.">${v.why || "No usable tracking"}. Its velocity is out of the
          odometry; it restarts by itself once the robot stands still.<//>` : null}
      ${v ? html`<div class="card">
        <b class=${cls}>${st}</b>${v.why ? html` <span class="dim">· ${v.why}</span>` : null}
        <div class="dim" style="font-size: 13px; margin-top: 4px; line-height: 1.6">
          ${v.fused ? html`<span class="ok">fused into the odometry</span>` : v.enabled === false ? "VIO odometry off (Settings)"
            : "not fused"}<br />
          running ${v.running ? `since ${num(v.since_init_s, 0, " s")}` : "no"} · restarts ${v.restarts ?? 0}<br />
          IMU <span class="mono">${v.imu_topic || v.imu || "?"}</span> · ${num(v.odom_hz, 0, " Hz")}<br />
          cameras <span class="mono">${(v.cameras || []).join(", ")}</span><br />
          path ${num(v.path_m, 1, " m")}
        </div>
        <div class="seg" style="margin-top: 8px">
          <button class="btn" onClick=${() => act("vio_reset")}
            title="Restart OpenVINS: it starts again from where the robot is (hold it still)">Restart VIO</button>
        </div>
      </div>` : null}
      ${v ? html`<div class="card" style="font-size: 13px; line-height: 1.7">
        <h3 style="margin-top: 0">Odometry factors (VIO measures the wheels)</h3>
        ${f && f.kx != null ? html`forward kx <b>${f.kx.toFixed(3)}</b> · sideways ky <b>${f.ky != null ? f.ky.toFixed(3) : "—"}</b>
          <div class="dim">VIO's travel over the wheels' (${(f.n || []).join(" / ")} samples); 1.000: the wheels read true</div>`
          : html`<span class="dim">Needs driving straight for a while (50 samples each way)</span>`}
      </div>` : null}
    </div>
    <div class="main full">
      <div class="row" style="gap: 8px; flex-wrap: wrap">
        <${Tile} label="Health" value=${st || "—"} cls=${v ? cls : ""} />
        <${Tile} label="Features (MSCKF / SLAM)" value=${v?.features ? `${v.features.msckf} / ${v.features.slam}` : "—"} />
        <${Tile} label="Updates" value=${num(v?.update_hz, 1, " Hz")} />
        <${Tile} label="Latency (p95)" value=${v ? `${num(v.latency_ms, 0)} (${num(v.latency_p95_ms, 0)}) ms` : "—"}
          tip="From a camera frame's exposure to VIO's pose for it" />
        <${Tile} label="Processing" value=${num(v?.proc_ms, 1, " ms")} tip="OpenVINS's time per frame pair (tracking + update)" />
        <${Tile} label="Drift vs SLAM" value=${drift("vio:slam")} tip=${`VIO's position error per metre driven against SLAM, over ~2 m windows ${yawd("vio:slam")}; the wheels': ${drift("wheels:slam")}`} />
        <${Tile} label="Wheels vs SLAM" value=${drift("wheels:slam")} tip="The wheel odometry's error per metre against SLAM, the same windows" />
        <${Tile} label="EKF vs SLAM" value=${drift("ekf:slam")} tip="The robot's odometry (the EKF: wheels, IMU and VIO while fused) per metre against SLAM" />
        ${d["vio:truth"] ? html`<${Tile} label="VIO vs truth (sim)" value=${drift("vio:truth")} tip=${`Against the sim's ground truth ${yawd("vio:truth")}; SLAM's: ${drift("slam:truth")}`} />` : null}
        <${Tile} label="Off SLAM now" value=${num(v?.divergence_m != null ? v.divergence_m * 100 : null, 0, " cm")}
          tip="VIO's position against SLAM's since the last anchor" />
        <${Tile} label="Slip" value=${num(v?.slip_pct, 0, " %")} tip="The wheels' speed over VIO's: braking slides, spinning wheels" />
      </div>
      <div class="row" style="gap: 8px; align-items: flex-start; flex-wrap: wrap">
        ${v ? html`<${VioViewer} v=${v} host=${host} port=${port} />` : null}
        <div class="card" style="flex: 1 1 320px; min-width: 300px; height: 420px; position: relative; overflow: hidden; padding: 0">
          <${MapView} trail=${slamTrail.current} trail2=${vioPath} hint="SLAM green · VIO dashed orange" />
        </div>
      </div>
      <div class="charts">
        <div class="card"><${Chart} title="Features per update" unit="" span=${20} buf=${bufs.feat} series=${[
          { label: "MSCKF", color: "blue" }, { label: "SLAM", color: "green" }]} /></div>
        <div class="card"><${Chart} title="Updates" unit="Hz" span=${5} buf=${bufs.rate} series=${[{ label: "VIO", color: "blue" }]} /></div>
        <div class="card"><${Chart} title="Timing" unit="ms" span=${20} buf=${bufs.time} series=${[
          { label: "latency", color: "blue" }, { label: "p95", color: "blue", dash: true },
          { label: "processing", color: "orange" }, { label: "tracking", color: "green" }]} /></div>
        <div class="card"><${Chart} title="Speed" unit="m/s" span=${0.5} buf=${bufs.speed} series=${[
          { label: "VIO", color: "orange" }, { label: "wheels", color: "blue" }]} /></div>
        <div class="card"><${Chart} title="Slip" unit="%" span=${10} buf=${bufs.slip} series=${[{ label: "slip", color: "red" }]} /></div>
      </div>
    </div>
  </div>`;
}
