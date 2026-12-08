// @ts-check
import { html, useRef } from "../../vendor/htm-preact-standalone.mjs";
import { decodeFloat32MultiArray } from "../cdr.js";
import { Chart, makeBuffer, push } from "../chart.js";
import { useRawTopic, useStore } from "../ros.js";
import { HelpBox } from "../ui.js";

const RAD = 180 / Math.PI;

// firmware/lib/omni_fw/dm_motor.h DmErr: the DM-2325's state byte (the AK40-10's status errors map onto it)
export const DM = {
  0: ["off", "Disabled (motors off: IDLE, or not yet enabled)"], 1: ["ok", "Enabled"],
  8: ["over-voltage", "Supply too high"], 9: ["under-voltage", "Battery too low under load"],
  10: ["over-current", "Drew too much current: stall or short"], 11: ["driver hot", "Its MOSFETs overheated"],
  12: ["coil hot", "Its winding overheated: let it cool"], 13: ["no link", "It lost the CAN messages"],
  14: ["overload", "Overloaded for too long"],
  255: ["not answering", "No reply on CAN: not connected, unpowered, or another CAN id (protocol 8)"],
};
export const NO_REPLY = 255;             // protocol.h DM_NO_REPLY
const DRIVE = ["idle", "velocity (driving)", "go-to (catch move)", "coast / brake after a catch", "wheels (motor test)"];

export function BaseTab() {
  const s = useStore("status", "schema");
  const W = /** @type {any[]} */ (s.schema?.wheels ?? []);
  const st = s.status;
  const m = st?.mcu;
  const b = useRef({ v: makeBuffer(4), w: makeBuffer(2), slip: makeBuffer(1), tilt: makeBuffer(2), tc: makeBuffer(2), t0: 0 }).current;
  // mcu_link's 200 Hz samples, straight from the robot (omni_cpp's mcu_link, its SAMPLE_COLS): the command comes in the
  // odom frame and is turned into the body frame here
  useRawTopic("/mcu/samples", "std_msgs/msg/Float32MultiArray", (bytes) => {
    const { dims, data } = decodeFloat32MultiArray(bytes);
    const cols = (dims[1]?.label || "").split(",");
    const n = cols.length;
    const k = Object.fromEntries(cols.map((c, i) => [c, i]));
    for (let o = 0; o + n <= data.length; o += n) {
      const t = data[o + k.t], yaw = data[o + k.yaw];
      const c = Math.cos(yaw), s = Math.sin(yaw), ox = data[o + k.v_cmd_x], oy = data[o + k.v_cmd_y];
      push(b.v, t, [data[o + k.vx], c * ox + s * oy, data[o + k.vy], -s * ox + c * oy]);
      push(b.w, t, [data[o + k.wz], data[o + k.w_cmd]]);
      push(b.slip, t, [data[o + k.slip]]);
      push(b.tilt, t, [data[o + k.roll] * RAD, data[o + k.pitch] * RAD]);
      if (k.tc_cap !== undefined) push(b.tc, t, [data[o + k.tc_short], data[o + k.tc_cap]]);   // Dec 1: traction
    }
  });
  return html`<div class="full">
    <${HelpBox} tab="base">
      <ul><li>Charts: <b>solid</b> measured, <b>dashed</b> asked, the last 10 s.</li><li>A gap while driving: acceleration limit or slip.</li><li>A wheel not "ok" while armed stops the robot.</li><li>Traction: "wheels ahead" rising as it speeds up is the wheels spinning past the body (by the IMU); the cap is the acceleration it allows then (0 = none).</li></ul>
    <//>
    <div class="row" style="align-items: stretch; gap: 10px">
      <div class="card" style="min-width: 280px">
        <h2>Wheels</h2>
        ${m ? html`<table class="t"><tbody>${m.dm_err.map((/** @type {number} */ e, /** @type {number} */ i) => {
          const d = DM[/** @type {keyof typeof DM} */ (e)] || [`error ${e}`, "Unknown code (dm_motor.h)"];
          const cls = e === 1 ? "ok" : e === 0 ? "dim" : "err";
          return html`<tr><td>${W[i] ? `${W[i].name} (CAN ${W[i].can})` : `Wheel ${i + 1}`}</td><td class=${cls} title=${d[1]}>${d[0]}</td></tr>`;
        })}</tbody></table>` : html`<p class="dim">No MCU state yet.</p>`}
      </div>
      ${canCard(st?.can, W)}
      <div class="card grow">
        <h2>Body</h2>
        ${m ? html`<div class="kv">
          <span class="k">speed (fwd, left)</span><span class="mono">${m.vx?.toFixed(2)}, ${m.vy?.toFixed(2)} m/s</span>
          <span class="k">turn rate</span><span class="mono">${((m.wz ?? 0) * 57.3).toFixed(0)} °/s</span>
          <span class="k">slip</span><span class="mono">${m.slip?.toFixed(3)} m/s</span>
          <span class="k">roll, pitch</span><span class="mono">${((m.roll ?? 0) * 57.3).toFixed(1)}°, ${((m.pitch ?? 0) * 57.3).toFixed(1)}°</span>
          <span class="k">doing</span><span>${DRIVE[m.drive_mode] ?? m.drive_mode}</span>
          <span class="k">firmware profile</span><span>${m.profile} (${m.profile === "kid" ? "gentle: the Slow speed mode" : "Medium and Fast speed modes"})</span>
          <span class="k">pose (${st.pose?.frame || "?"})</span><span class="mono">${st.pose ? `${st.pose.x.toFixed(2)}, ${st.pose.y.toFixed(2)} m, ${(st.pose.yaw * 57.3).toFixed(0)}°` : "–"}</span>
          <span class="k">link round trip</span><span class="mono">${m.sync_rtt_ms != null ? `${m.sync_rtt_ms.toFixed(2)} ms` : "–"}</span>
        </div>` : html`<p class="dim">No MCU state yet.</p>`}
      </div>
      <div class="card" style="min-width: 300px; max-width: 420px">
        <h2>Traction control</h2>
        ${tractionCard(st?.traction)}
        <p class="dim" style="font-size: 12px; margin: 6px 0 0">Switch and triggers: <a href="#settings">Robot › Settings</a> (Driving aids).</p>
      </div>
    </div>
    <div class="charts">
      <div class="card"><${Chart} title="Speed" unit="m/s" span=${0.5} buf=${b.v} series=${[
        { label: "forward", color: "blue" }, { label: "forward asked", color: "blue", dash: true },
        { label: "sideways", color: "green" }, { label: "sideways asked", color: "green", dash: true }]} /></div>
      <div class="card"><${Chart} title="Turn rate" unit="rad/s" span=${0.5} buf=${b.w} series=${[
        { label: "turn", color: "orange" }, { label: "turn asked", color: "orange", dash: true }]} /></div>
      <div class="card"><${Chart} title="Wheel slip" unit="m/s" span=${0.05} buf=${b.slip} series=${[{ label: "slip", color: "red" }]} /></div>
      <div class="card"><${Chart} title="Body tilt" unit="deg" span=${2} buf=${b.tilt} series=${[
        { label: "roll", color: "yellow" }, { label: "pitch", color: "blue" }]} /></div>
      <div class="card"><${Chart} title="Traction" unit="m/s, m/s²" span=${1} buf=${b.tc} series=${[
        { label: "wheels ahead (m/s)", color: "red" }, { label: "acceleration cap (m/s²)", color: "blue", dash: true }]} /></div>
    </div>
  </div>`;
}

/** mcu_link's traction control (/traction/state, omni_cpp traction.hpp): on or off, a cap in force and why, what it
 *  sees. @param {any} t */
export function tractionCard(t) {
  if (!t) return html`<p class="dim">No traction status (mcu_link not running, or built before Dec 1).</p>`;
  const state = !t.enabled ? html`<span class="dim">off: the firmware's own acceleration</span>`
    : t.active ? html`<span class="warn">slipping: acceleration capped at ${t.cap.toFixed(1)} m/s²</span>`
      : html`<span class="ok">watching: no cap</span>`;
  return html`<div class="kv">
    <span class="k">now</span>${state}
    <span class="k">sees</span><span class="mono">wheel slip ${t.slip.toFixed(3)} m/s · wheels ahead ${t.shortfall.toFixed(2)} m/s</span>
    <span class="k">from</span><span class=${t.imu ? "" : "warn"}>${t.imu ? "the wheels and the IMU" : "the wheels only (no IMU mount on TF, or no IMU)"}</span>
    <span class="k">cuts</span><span>${t.events ? `${t.events} since start · last: ${t.last}` : "none since start"}</span>
  </div>`;
}

const CAN_ERRS = ["bit-0", "bit-1", "ACK", "CRC", "form", "stuff"];
const FLTCONF = ["error active", "error passive", "BUS OFF"];

/** The drive motors' and CAN1's health (mcu_link /mcu/diag, protocol 11, the latest 100 ms): each motor's frames and
 *  its longest silence (an AK40-10 sends ~50 frames per 100 ms, 2 ms apart), the times it went silent since boot, and
 *  what the CAN controller saw. @param {any} c @param {any[]} W */
function canCard(c, W) {
  if (!c) return html`<div class="card" style="min-width: 260px"><h2>CAN bus</h2>
    <p class="dim">No CAN health from the MCU (firmware before protocol 11, or no link).</p></div>`;
  const errs = (c.can_err_ticks || []).map((/** @type {number} */ n, /** @type {number} */ k) => (n ? `${n} ${CAN_ERRS[k]}` : "")).filter(Boolean);
  return html`<div class="card" style="min-width: 300px" title="Updated every 100 ms. A motor quiet for 50 ms stops the base (MOTOR_SILENT)">
    <h2>CAN bus</h2>
    <table class="t"><tbody>
      <tr class="dim"><td></td><td>frames</td><td>longest gap</td><td>went silent</td></tr>
      ${(c.rx_frames || []).map((/** @type {number} */ n, /** @type {number} */ i) => html`<tr>
        <td>${W[i] ? `${W[i].short} (CAN ${W[i].can})` : `wheel ${i + 1}`}</td>
        <td class=${n < 40 ? "warn" : ""}>${n}</td>
        <td class=${c.max_gap_ms[i] > 20 ? "err" : ""}>${c.max_gap_ms[i]} ms</td>
        <td class=${c.silent_events[i] ? "warn" : "dim"}>${c.silent_events[i]}×</td></tr>`)}
    </tbody></table>
    <div class="kv" style="margin-top: 6px">
      <span class="k">bus</span><span class=${c.fltconf ? "err" : "ok"}>${FLTCONF[Math.min(c.fltconf, 2)]} · TX ${c.tec} RX ${c.rec} errors${c.bus_off ? ` · bus off ${c.bus_off}× since boot` : ""}</span>
      <span class="k">error flags</span><span class=${errs.length ? "warn" : "dim"}>${errs.length ? errs.join(", ") : "none"}</span>
      <span class="k">lost / queued</span><span class=${c.rx_overrun || c.tx_full ? "warn" : "dim"}>${c.rx_overrun} lost frames, ${c.tx_full} sends queued</span>
      <span class="k">MCU</span><span class="dim">loop max ${(c.tick_max_us / 1000).toFixed(1)} ms · last command ${c.cmd_age_ms === 65535 ? "none" : `${c.cmd_age_ms} ms ago`}</span>
    </div></div>`;
}
