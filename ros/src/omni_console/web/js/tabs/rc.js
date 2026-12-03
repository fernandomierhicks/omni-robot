// @ts-check
import { html } from "../../vendor/htm-preact-standalone.mjs";
import { useStore } from "../ros.js";
import { HelpBox } from "../ui.js";

// what the firmware does with each channel (firmware.cpp: MANUAL mode drives from rc[0], rc[1], rc[3]; rc[4] > 0.5
// takes over)
const CH = ["sideways (right +)", "forward", "ch 3", "turn", "MANUAL switch", "ch 6", "ch 7", "ch 8"];

export function RcTab() {
  const s = useStore("status");
  const st = s.status;
  const rc = st?.rc;
  return html`<div class="full">
    <${HelpBox} tab="rc">
      <ul><li><b>SD</b> down: the RC drives, through the lidar guard (nothing else can drive).</li><li><b>SA</b> down: direct, no guard, 1 m/s.</li><li><b>SC</b>: speed slow / medium / fast.</li><li>Link lost: the sticks are ignored.</li></ul>
    <//>
    <div class="card" style="max-width: 640px">
      <h2>Receiver
        ${rc && html`<span class=${rc.ok ? "badge green" : "badge orange"} style="margin-left: 8px">${rc.ok ? "link up" : "no link"}</span>`}
        ${rc?.manual && html`<span class="badge red" style="margin-left: 6px">MANUAL: RC has control</span>`}</h2>
      ${!rc ? html`<p class="dim">No INFO from the MCU: its link is down, or its firmware predates the console (protocol 2).</p>`
        : html`${!rc.ok && html`<p class="dim">The MCU hears no receiver. In the sim there is none; on the robot, check the
            transmitter is on and bound.</p>`}
          ${rc.ch.map((/** @type {number} */ v, /** @type {number} */ i) => {
            const left = v < 0 ? 50 + v * 50 : 50, width = Math.abs(v) * 50;
            return html`<div class="axis" style="grid-template-columns: 150px 1fr 56px">
              <span class=${i === 4 ? "" : "dim"}>${i + 1}: ${CH[i]}</span>
              <div class="track"><div style=${`left: ${left}%; width: ${width}%`}></div></div>
              <span class="mono">${v.toFixed(2)}</span></div>`;
          })}`}
    </div>
  </div>`;
}
