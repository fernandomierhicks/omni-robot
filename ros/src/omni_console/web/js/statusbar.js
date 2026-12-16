// @ts-check
/* The status band (Dec 5 overhaul, https://claude.ai/artifact/SfaHorgGpoLU9Ahyu11uWp): always at the top, whatever the
   page. Row 1: the link, the mission strip (Dec 14: who drives, the whole ladder in its tooltip; the mission, its
   steps and loops, what it does now, for how long: progress.py), the limits mode_manager enforces now and why (click:
   the stack), the speed mode, pack and Wi-Fi in %, Rec, the latest message (click for the list).
   Row 2: a rack per computer (the Teensy, the robot computer, the main PC), each device and module an icon in the rack
   of the computer it really runs on (host_agent's reports: SLAM moved to the PC moves its icon), coloured by its
   preflight row (green ok, orange degraded, red failed, grey not running); each computer's CPU, slack and busiest
   core in its header; then the guards and protections, with ON/OFF switches for the lidar guard and traction control
   (the watchdogs are the MCU icon's). Device icons
   open their test page; software icons a popover (state, where, a link; SLAM's says where it runs and moves it).
   STOP, the band's height, also on the space bar. On a phone row 2 folds away. */
import { html, useEffect, useState } from "../vendor/htm-preact-standalone.mjs";
import { Icon } from "./icons.js";
import { act, update, useStore } from "./ros.js";
import { clock } from "./ui.js";

const QUIET_S = 1.0;                // no status for this long: the robot (or the Wi-Fi) has gone quiet

export function stop() { act("stop", {}, true); }

export function StatusBar() {
  const s = useStore("status", "conn", "events", "rtt", "supervisor", "schema");
  const [drawer, setDrawer] = useState(false);
  const [pop, setPop] = useState(/** @type {string | null} */ (null));
  const [gone, setGone] = useState("");         // the mission ending dismissed here (its key)
  const [, tick] = useState(0);
  useEffect(() => {
    const t = setInterval(() => tick((n) => n + 1), 250);       // notices when updates *stop*
    /** @param {KeyboardEvent} e */
    const key = (e) => {
      const el = /** @type {HTMLElement} */ (e.target);
      if (e.code === "Escape") setPop(null);
      if (e.code !== "Space" || (el && ["INPUT", "TEXTAREA", "SELECT"].includes(el.tagName))) return;
      e.preventDefault();
      stop();
    };
    window.addEventListener("keydown", key);
    return () => { clearInterval(t); window.removeEventListener("keydown", key); };
  }, []);

  const st = s.status;
  const age = (performance.now() - s.tStatus) / 1000;
  const mcu = st?.mcu;
  const last = s.events[s.events.length - 1];
  const toggle = (/** @type {string} */ id) => setPop(pop === id ? null : id);
  return html`
    <div class="statusbar">
      ${drawer && html`<${Drawer} close=${() => setDrawer(false)} />`}
      ${pop && st && html`<${Popover} id=${pop} st=${st} close=${() => setPop(null)} />`}
      <div class="cells">
        <div class="line">
          ${conn(s, st, age)}
          ${st?.strip ? missionStrip(st, gone, setGone) : html`${control(st)}
            <span class="sb task" title=${st?.task || ""}><span class="k">Task</span>${st ? missionName(st.mission) : "?"}
              <span class="dim">${st?.task || ""}</span>
              ${st?.progress != null && html`<span class="bar"><div style=${`width: ${Math.round(st.progress * 100)}%`}></div></span>`}</span>`}
          ${limitsChip(st, () => toggle("limits"))}
          ${speedMode(st)}
          ${battery(mcu)}
          ${wifi(st, s.rtt)}
          ${recButton(st)}
          <span class="sb ticker" onClick=${() => setDrawer(!drawer)} title="All messages">
            ${last ? html`<span class=${levelClass(last.level)}>${last.level === "info" ? "•" : "⚠"}</span>
              ${clock(last.t)} ${last.text}` : "No messages yet"}</span>
        </div>
        ${st && html`<div class="racks">
          ${teensyRack(st, toggle)}
          ${computerRacks(st, toggle)}
          ${protections(st, s.schema)}
        </div>`}
      </div>
      <button class="stop" onClick=${stop} disabled=${!st} title=${st
        ? "Software stop: the robot ramps to a stop and disarms its motors (mode IDLE). The red button on the robot is the hardware e-stop (it cuts power)."
        : "The robot's software isn't answering, so there is nothing to stop from here (its motors are off without it; the MCU stops by itself 0.5 s after its last command). The red button on the robot is the hardware e-stop."}>
        STOP<small>space bar</small></button>
    </div>
    ${takeover(st)}`;
}

/** The link to the robot. @param {any} s @param {any} st @param {number} age */
function conn(s, st, age) {
  const sup = s.supervisor;
  const cur = sup?.current;
  const running = cur && (cur.state === "running" || cur.state === "stopping");
  if (s.conn !== "open" && sup && !sup.unreachable && !running) {
    return html`<span class="sb" title="The page server answers, but the robot's software isn't running">
      <span class="dot err"></span>Robot software stopped${cur?.state === "exited" && cur.code ? ` (exit ${cur.code})` : ""}
      <a href="#home">Start</a></span>`;
  }
  if (s.conn !== "open" && running) {
    return html`<span class="sb" title=${`${cur.label}: waiting for rosbridge ${s.url}`}><span class="dot warn"></span>
      Starting ${cur.label}... <a href="#system">log</a></span>`;
  }
  if (s.conn !== "open") {
    return html`<span class="sb" title=${`rosbridge ${s.url}`}><span class="dot err"></span>
      ${s.conn === "connecting" ? "Connecting..." : "OFFLINE: reconnecting"}</span>`;
  }
  if (!st || age > QUIET_S) {
    return html`<span class="sb" title="Connected to rosbridge, but the console node isn't sending (omni_console stopped, or the Wi-Fi is struggling)">
      <span class="dot warn"></span>NO DATA ${st ? `(${age.toFixed(1)} s)` : ""}</span>`;
  }
  return html`<span class="sb" title=${`rosbridge ${s.url}${st.consoles > 1 ? `\n${st.consoles} pages open on this robot` : ""}`}>
    <span class="dot ok"></span>${location.hostname || "robot"}</span>`;
}

/** @param {{close: () => void}} p */
function Drawer({ close }) {
  const s = useStore("events");
  const evs = s.events.slice().reverse();
  return html`<div class="drawer">
    <div class="row"><h2 class="grow">Messages from the robot and this page</h2>
      <button class="btn small" onClick=${() => { update({ events: [] }); close(); }}>Clear</button>
      <button class="btn small" onClick=${close}>Close</button></div>
    ${evs.length ? evs.map((/** @type {any} */ e) => html`<div class="ev">
      <span class="mono dim">${clock(e.t)}</span><span class=${`lvl ${levelClass(e.level)}`}>${e.level}</span>
      <span class="src dim">${e.source}</span><span>${e.text}</span></div>`) : html`<p class="dim">Nothing yet.</p>`}
  </div>`;
}

/** @param {string} m */
export const missionName = (m) => ({ GOTO: "GO TO", THROWER: "THROWER TEST", MOTORS: "MOTOR TEST" })[m] || m;
/** @param {string} l */
const levelClass = (l) => (l === "error" ? "err" : l === "warn" ? "warn" : "ok");

/** Pack: % with the battery icon (volts in the tooltip); click: Health. @param {any} mcu */
function battery(mcu) {
  if (!mcu) return null;
  const pct = mcu.battery_pct;
  const cls = mcu.battery_low || (pct != null && pct < 15) ? "err" : pct != null && pct < 35 ? "warn" : "ok";
  return html`<a class=${`sb chip ${cls}`} href="#health" title=${`${mcu.v_bus.toFixed(1)} V. Estimated from the pack voltage (6S): reads low while the motors pull hard. The base stops below 21 V. Currents and temperatures: Power in the Teensy's rack. Click: Health`}>
    <${Icon} name="batt" size=${18} /><b>${pct != null ? `${pct}%` : `${mcu.v_bus.toFixed(1)} V`}</b></a>`;
}

/** Wi-Fi as Windows shows it: -50 dBm or better 100 %, -100 dBm 0 %, with the page's round trip. @param {any} st @param {number|null} rtt */
function wifi(st, rtt) {
  if (!st) return null;
  const w = st.wifi;
  const r = rtt != null ? ` · ${rtt} ms` : "";
  if (!w) {
    return html`<span class="sb chip" title="The robot reports no Wi-Fi interface (in the sim it runs in WSL). The time is this page's round trip to the robot">
      <${Icon} name="wifi" size=${18} /><span class="dim">n/a${r}</span></span>`;
  }
  const pct = Math.max(0, Math.min(100, Math.round(2 * (w.dbm + 100))));
  const cls = pct >= 70 ? "ok" : pct >= 40 ? "warn" : "err";
  return html`<span class=${`sb chip ${cls}`} title=${`${w.iface}: ${w.dbm} dBm, link quality ${w.quality}. Round trip ${rtt ?? "?"} ms`}>
    <${Icon} name="wifi" size=${18} /><b>${pct}%</b><span class="dim">${r}</span></span>`;
}

const WHO_CLS = { estop: "red", rc: "orange", stick: "green", ai: "blue", task: "green", ready: "", idle: "" };

/** Who has the robot, and the override ladder (the highest first) in the tooltip. @param {any} st */
function control(st) {
  const c = st?.control;
  if (!c) return null;
  const ladder = c.ladder.map((/** @type {any} */ x, /** @type {number} */ i) =>
    `${i + 1}. ${x.label}${x.id === c.who ? "  ◀ now" : ""}`).join("\n");
  const tip = `Who drives the robot, highest first (each one beats those below it):\n${ladder}` +
    (c.ai_hold_s ? `\n\nA person took over: the AI waits ${c.ai_hold_s} s more.` : "") +
    (c.ai_lease ? "\nAn AI client holds a lease." : "");
  return html`<span class=${`sb chip who ${WHO_CLS[/** @type {keyof typeof WHO_CLS} */ (c.who)] ?? ""}`} title=${tip}>
    <span class="k">Control</span><b>${c.text}</b>
    ${c.ai_hold_s && html`<span class="dim">AI held ${Math.ceil(c.ai_hold_s)} s</span>`}</span>`;
}

const WHO_SHORT = { estop: "E-STOP", rc: "RC", stick: "Sticks", ai: "AI", task: "Robot", ready: "Console", idle: "Nobody" };
const STEP_TIP = { done: "done", now: "now", retry: "trying again", fail: "stopped here", next: "to come" };

/** h:mm:ss or m:ss. @param {number} s */
const hms = (s) => (s >= 3600 ? `${Math.floor(s / 3600)}:${String(Math.floor(s / 60) % 60).padStart(2, "0")}:${String(Math.floor(s % 60)).padStart(2, "0")}` : mmss(s));

/** The mission strip (Dec 14, Fernando; progress.py; mockup https://claude.ai/artifact/247An4DW8uScdLydPSyrSf): who
 *  drives, the mission, its steps (green done, blue now, orange a retry, red where it stopped), the loop back and its
 *  count, what it is doing in words, a count and how long it has run. An ending stays until dismissed (×) or something
 *  new starts. Click: the mission's page. @param {any} st @param {string} gone @param {(k: string) => void} setGone */
function missionStrip(st, gone, setGone) {
  const c = st.control || {};
  let m = st.strip;
  if (m.ended && m.ended.key === gone) {
    m = { mission: st.mission, name: st.mission === "MANUAL" ? "Ready" : missionName(st.mission), page: "home",
          steps: [], loop: null, now: st.task, count: "", frac: null, elapsed_s: null, ended: null };
  }
  const ladder = (c.ladder || []).map((/** @type {any} */ x, /** @type {number} */ i) =>
    `${i + 1}. ${x.label}${x.id === c.who ? "  ◀ now" : ""}`).join("\n");
  const steps = (m.steps || []).map((/** @type {any} */ s) => `${s.label}: ${STEP_TIP[/** @type {keyof typeof STEP_TIP} */ (s.state)] ?? s.state}`).join("\n");
  const tip = `${m.now || ""}${steps ? `\n\n${m.name}'s steps:\n${steps}` : ""}${m.loop ? `\nLooped back ${m.loop.n} times` : ""}` +
    `\n\nWho drives: ${c.text || "?"}\n${ladder}` +
    (c.ai_hold_s ? `\nA person took over: the AI waits ${c.ai_hold_s} s more.` : "") + `\n\nClick: ${m.name}'s page`;
  const end = m.ended;
  const go = () => { location.hash = `#${m.page || "home"}`; };
  return html`<div class=${`sb mstrip${end ? ` end-${end.state}` : ""}`} title=${tip} role="link" tabIndex="0"
      onClick=${go} onKeyDown=${(/** @type {KeyboardEvent} */ e) => e.key === "Enter" && go()}>
    <span class=${`who ${WHO_CLS[/** @type {keyof typeof WHO_CLS} */ (c.who)] ?? ""}`}>${WHO_SHORT[/** @type {keyof typeof WHO_SHORT} */ (c.who)] ?? c.who ?? "?"}</span>
    <b class="mname">${m.name}</b>
    ${m.steps?.length ? html`<span class="msteps">${m.steps.map((/** @type {any} */ s) =>
      html`<span class=${`mstep ${s.state}`}><i></i><small>${s.label}</small></span>`)}</span>` : null}
    ${m.loop && html`<span class=${`mloop${m.loop.lit ? " lit" : ""}`} title="Loops back after each one">
      <svg width="16" height="14" viewBox="0 0 22 18" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" aria-hidden="true"><path d="M18 4v4a5 5 0 0 1-5 5H5"></path><path d="M8 10l-3 3 3 3"></path></svg>×${m.loop.n}</span>`}
    ${!m.steps?.length && m.frac != null && html`<span class="bar"><div style=${`width: ${Math.round(m.frac * 100)}%`}></div></span>`}
    <span class="mnow">${m.now || ""}</span>
    ${m.count && html`<span class="dim">${m.count}</span>`}
    ${c.ai_hold_s && html`<span class="dim">AI held ${Math.ceil(c.ai_hold_s)} s</span>`}
    ${m.elapsed_s != null && !end && html`<span class="mono dim">${hms(m.elapsed_s)}</span>`}
    ${end && html`<button class="btn small x" title="Dismiss" onClick=${(/** @type {Event} */ e) => { e.stopPropagation(); setGone(end.key); }}>×</button>`}
  </div>`;
}

// crawl (Dec 14, Fernando: "a super slow mode for testing"): the console's only; it holds whatever the radio says
const SPEEDS = [["crawl", "Crawl"], ["slow", "Slow"], ["medium", "Med"], ["fast", "Fast"]];

/** The speed mode (Dec 1): slow / medium / fast for all driving. The radio's switch C sets it while the radio is
 *  linked (the buttons grey out and say so); otherwise these do. @param {any} st */
function speedMode(st) {
  const sp = st?.speed;
  if (!sp) return null;
  const radio = sp.source === "radio";
  const tip = (/** @type {string} */ m) => radio && m !== "crawl"
    ? `The radio's switch C sets the speed while the radio is linked (up slow, middle medium, down fast); Crawl still works from here`
    : `${m === "crawl" ? "Crawl (super slow, for testing; held whatever the radio says)" : m}: up to ${sp.caps?.[m] ?? "?"} m/s${sp.turns_deg?.[m] ? `, ${sp.turns_deg[m]}°/s` : ""}` +
      `${sp.arms?.[m] != null ? `, the arm at ${Math.round(sp.arms[m] * 100)}% of its servos' speed` : ""}${m === "slow" || m === "crawl" ? ", gentle starts and stops" : ""}. Every driver obeys it: sticks, RC, navigation, tasks, the AI.`;
  return html`<span class="sb" title=${radio ? "Set by the radio's switch C" : "The speed mode: every way of driving obeys it"}>
    <${Icon} name="gauge" size=${18} />
    <span class="seg" style="margin: 0; flex: none">${SPEEDS.map(([m, label]) => html`<button
      class=${`btn small${sp.mode === m ? " on" : ""}`} style="flex: none; padding: 3px 9px; overflow: visible"
      disabled=${radio && sp.mode !== m && m !== "crawl"} title=${tip(m)}
      onClick=${() => (!radio || m === "crawl") && sp.mode !== m && act("speed", { mode: m })}>${label}</button>`)}</span>
    ${radio && html`<span class="dim" title="Switch C on the TX15">radio</span>`}
    ${!sp.known && html`<span class="dim" title="The mode manager hasn't reported yet">?</span>`}</span>`;
}

const BY = { mode: "speed mode", ceiling: "ceiling", arm_out: "arm out", guard: "guard", firmware: "firmware", localization: "localization" };
const by = (/** @type {string} */ k) => BY[/** @type {keyof typeof BY} */ (k)] || k;

/** What mode_manager enforces now (/drive_limits): the lowest of its layers, and which set it; else the console's own
 *  view (status "cap"). Click: the stack. @param {any} st @param {() => void} onClick */
function limitsChip(st, onClick) {
  const l = st?.limits;
  if (l) {
    const why = l.speed_by === l.turn_by ? by(l.speed_by) : `${by(l.speed_by)} · ${by(l.turn_by)}`;
    return html`<button class="sb chip lim" onClick=${onClick} title="The fastest any driver may go now (mode_manager applies it to every drive). Click: the whole stack">
      <span class="k">Limits</span><b class="mono">${l.speed.toFixed(2)} m/s · ${l.turn_deg}°/s</b><span class="dim">${why}</span></button>`;
  }
  const c = st?.cap;
  if (!c) return null;
  return html`<span class="sb chip" title="The mode manager isn't reporting its limits (/drive_limits): the console's estimate">
    <span class="k">Max</span><span class="mono">${c.speed} m/s</span> <span class="dim">${c.reason}</span></span>`;
}

/** @param {number} s */
const mmss = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, "0")}`;

/** The flight recorder (mission_node, recorder.py): everything on the robot's ROS graph but pictures, up to 5 min.
 *  @param {any} st */
function recButton(st) {
  const r = st?.rec;
  if (!r) return null;
  if (!r.on) {
    return html`<button class="btn small rec" title="Record everything the robot's software sees and does (motors, IMU, lidar, commands, SLAM, logs) for up to ${mmss(r.max_s)}: for troubleshooting. Logbook lists the recordings"
      onClick=${() => act("record", { do: "start" })}>● Rec</button>`;
  }
  return html`<span class="sb recording" title=${`Recording ${r.name}: it stops by itself at ${mmss(r.max_s)}`}>
    <span class="dot"></span><b>REC ${mmss(r.t)}</b><span class="dim">/ ${mmss(r.max_s)} · ${Math.round(r.bytes / 1e6)} MB</span>
    <button class="btn small" onClick=${() => act("record", { do: "stop" })}>Stop</button></span>`;
}

/** Another control has the robot (Dec 1): the RC's SD or SA switch down. A strip under the band, in the RC check's
 *  own words. @param {any} st */
function takeover(st) {
  if (st?.control?.who !== "rc") return null;
  const row = st.preflight?.rows?.find((/** @type {any} */ r) => r.id === "rc");
  return html`<div class=${`takeover${st.mcu?.mode === "MANUAL" ? " direct" : ""}`}>
    <b>${st.control.text}</b> ${row?.detail ? `— ${row.detail}` : "— switch it up to drive from here"}</div>`;
}

// -- the racks -------------------------------------------------------------------------------------------------

const ST_CLS = { ok: "", warn: "w", fail: "f", na: "x" };

/** A preflight row by id. @param {any} st @param {string} id */
const row = (st, id) => st?.preflight?.rows?.find((/** @type {any} */ r) => r.id === id);

/** The worst of some preflight rows (missing ones skipped), as an icon state. @param {any} st @param {string[]} ids */
function worst(st, ids) {
  const rows = ids.map((id) => row(st, id)).filter(Boolean);
  if (!rows.length) return { state: "na", detail: "" };
  const order = ["fail", "warn", "ok", "na"];
  rows.sort((a, b) => order.indexOf(a.state) - order.indexOf(b.state));
  return { state: rows[0].state, detail: rows.filter((r) => r.detail).map((r) => `${r.label}: ${r.detail}`).join("\n") };
}

/** One icon: a link to its page, or a button for its popover. @param {{name: string, label: string, state: string,
 *  tip: string, href?: string, onClick?: () => void, blue?: boolean}} p */
function Ic({ name, label, state, tip, href, onClick, blue }) {
  const cls = `ic ${blue && state === "ok" ? "a" : ST_CLS[/** @type {keyof typeof ST_CLS} */ (state)] ?? "x"}`;
  return href
    ? html`<a class=${cls} href=${href} title=${tip}><${Icon} name=${name} /><span>${label}</span></a>`
    : html`<button class=${cls} onClick=${onClick} title=${tip}><${Icon} name=${name} /><span>${label}</span></button>`;
}

/** The Teensy: the MCU link and firmware, the drive motors, the IMU, the RC, the e-stop, power (the pack's volts and
 *  amps, each motor's amps and temperatures: a popover). @param {any} st @param {(id: string) => void} toggle */
function teensyRack(st, toggle) {
  const mcu = st.mcu;
  const link = worst(st, ["mcu_link", "firmware", "faults"]);
  const estop = mcu?.mode === "ESTOP";
  const hd = !mcu ? "no link" : `${mcu.mode} · ${mcu.profile}${mcu.sync_rtt_ms != null ? ` · sync ${mcu.sync_rtt_ms.toFixed(1)} ms` : ""}`;
  // the watchdogs (Dec 14: was a guards row): the MCU stops the base 0.5 s after its last command, the motors after
  // their own timeout; a silent MCU or a fault turns this icon red
  const faults = (mcu?.faults || []).map((/** @type {any} */ f) => f.name);
  const wd = !mcu ? "no MCU" : mcu.age > 1 ? `MCU silent ${mcu.age.toFixed(0)} s` : faults.length ? faults.join(", ") : "link, MCU, motors ok";
  const mcuState = mcu && mcu.age > 1 ? "fail" : link.state;
  return html`<div class="rack"><div class="hd"><b>Teensy 4.1</b><span title=${mcu?.mode_hint || ""}>${hd}</span></div>
    <div class="icons">
      <${Ic} name="mcu" label="MCU" state=${mcuState} tip=${`The MCU link, its firmware and faults${link.detail ? `\n${link.detail}` : ": ok"}\nWatchdogs: ${wd} (the MCU stops the base 0.5 s after its last command; the motors after their own timeout)\nClick: Preflight`} href="#preflight" />
      <${Ic} name="motor" label="Motors" ...${rowIc(st, "drive", "The drive motors (CAN)")} href="#motors" />
      <${Ic} name="imu" label="IMU" ...${rowIc(st, "imu", "The IMU (BNO085)")} href="#imu" />
      <${Ic} name="rc" label="RC" ...${rowIc(st, "rc", "The RC receiver")} href="#rc" />
      <${Ic} name="estop" label="E-stop" state=${!mcu ? "na" : estop ? "fail" : "ok"}
        tip=${estop ? "E-STOP: a person has to clear it" : "Not pressed"} href="#preflight" />
      <${Ic} name="batt" label="Power" state=${rowIc(st, "battery", "").state} tip=${powerTip(st)} onClick=${() => toggle("power")} />
    </div></div>`;
}

/** An icon's state and tooltip from one preflight row. @param {any} st @param {string} id @param {string} what */
function rowIc(st, id, what) {
  const r = row(st, id);
  return { state: r?.state ?? "na", tip: `${what}: ${r ? (r.detail || r.state) : "not reported"}. Click: its page` };
}

/** Which rack a module's icon goes in: the computer host_agent saw it running on (role robot | pc), else the robot.
 *  @param {any[]} hosts @param {string[]} ids */
function hostOf(hosts, ids) {
  // the robot computer first: in the sim both agents run on one machine and see every module
  const order = hosts.slice().sort((a, b) => (a.role === "robot" ? 0 : 1) - (b.role === "robot" ? 0 : 1));
  for (const h of order) if ((h.ids || []).some((/** @type {string} */ m) => ids.includes(m))) return h.role;
  return "robot";
}

/** The robot computer and the main PC: their modules where they run, their CPU. @param {any} st @param {(id: string) => void} toggle */
function computerRacks(st, toggle) {
  const hosts = st.hosts || [];
  const sl = st.slam || {};
  const onPc = sl.host === "pc";
  const arb = sl.arbiter;
  const caps = st.caps || {};
  const floor = st.floor;
  const icons = { robot: /** @type {any[]} */ ([]), pc: /** @type {any[]} */ ([]) };
  const put = (/** @type {string} */ where, /** @type {any} */ el) => icons[where === "pc" ? "pc" : "robot"].push(el);
  put("robot", html`<${Ic} name="lidar" label="Lidar" ...${rowIc(st, "lidar", "The lidar (RPLIDAR A2M8)")} href="#lidar" />`);
  const cam = worst(st, ["floor_camera", "cameras"]);
  put("robot", html`<${Ic} name="cam" label="D435" state=${cam.state} tip=${`The RealSense D435 and the camera streams${cam.detail ? `\n${cam.detail}` : ""}\nClick: Cameras`} href="#cameras" />`);
  // the robot's own SLAM: in standby (the fallback) while the PC's runs
  const slamState = sl.busy ? "warn" : sl.mode ? "ok" : sl.managed ? "fail" : "na";
  put("robot", html`<${Ic} name="slam" label=${onPc ? "SLAM ⇄" : "SLAM"} state=${slamState}
    tip=${`SLAM: ${sl.busy ? "starting" : sl.mode || "not running"}${sl.map ? ` on ${sl.map}` : ""}${onPc ? " (standby: the fallback while the main PC's runs)" : ""}. Click: where it runs`}
    onClick=${() => toggle("slam")} />`);
  if (onPc) {
    const pc = sl.pc || {};
    const using = arb?.source === "pc";
    put("pc", html`<${Ic} name="slam" label="SLAM 2" state=${pc.state === "running" ? (using ? "ok" : "warn") : pc.state === "failed" ? "fail" : "warn"}
      blue=${using}
      tip=${`The main PC's SLAM: ${pc.state || "no word"}${pc.detail ? ` (${pc.detail})` : ""}. ${using ? "The robot uses it now" : "The robot uses its own (the PC's isn't steady yet, or went quiet)"}. Click: where it runs`}
      onClick=${() => toggle("slam")} />`);
  }
  put("robot", html`<${Ic} name="loc" label="Loc" ...${rowIc(st, "localization", "Localization")} href="#slam" />`);
  put(hostOf(hosts, ["nav2"]), html`<${Ic} name="nav" label="Nav2" ...${rowIc(st, "nav", "Navigation")} href="#goto" />`);
  if (floor) {
    put(hostOf(hosts, ["height_map"]), html`<${Ic} name="height" label="Height" state=${floor.blind ? "warn" : "ok"}
      tip=${`The height map (floor camera): ${floor.blind ? `blind: ${floor.blind}` : "sees the floor"}. Click: Cameras`} href="#cameras" />`);
  }
  if (st.vio) {                                       // design.md 4.15: only with the VIO pair (vio:=true)
    const v = st.vio;
    put(hostOf(hosts, ["vio"]), html`<${Ic} name="vio" label="VIO" state=${v.state === "OK" ? "ok" : v.state === "OFF" ? "na" : v.state === "LOST" ? "fail" : "warn"}
      tip=${`Stereo VIO (OpenVINS): ${v.state}${v.why ? ` (${v.why})` : ""}${v.fused ? ", fused into the odometry" : ""}. Click: VIO`} href="#vio" />`);
  }
  if (row(st, "arm")) put(hostOf(hosts, ["arm"]), html`<${Ic} name="arm" label="Arm" ...${rowIc(st, "arm", "The arm")} href="#arm" />`);
  put(hostOf(hosts, ["face"]), html`<${Ic} name="face" label="Face" state=${caps.face ? "ok" : "na"}
    tip=${caps.face ? "The face is running. Click: Face" : "The face is off. Click: Face"} href="#face" />`);
  put(hostOf(hosts, ["console"]), html`<${Ic} name="web" label="Console" state="ok" tip="The console's node (it sends this status). Click: System" href="#system" />`);
  const lease = !!st.control?.ai_lease;
  put("pc", html`<${Ic} name="ai" label="AI" state=${lease ? "ok" : "na"} blue=${true}
    tip=${lease ? "An AI client holds the lease (it may drive)" : "No AI client holds a lease"} href="#settings" />`);
  const robotHost = hosts.find((/** @type {any} */ h) => h.role === "robot");
  const pcHost = hosts.find((/** @type {any} */ h) => h.role === "pc");
  // Dec 14 (Fernando: vertical room): each computer's CPU in its rack's header line, not a line of its own
  return html`
    <div class="rack"><div class="hd"><b>Robot computer${robotHost ? ` · ${robotHost.host}` : ""}</b>${robotHost ? cpuLine(robotHost, st) : keepsUp(robotHost, st)}</div>
      <div class="icons">${icons.robot}</div></div>
    <div class="rack"><div class="hd"><b>Main PC${pcHost ? ` · ${pcHost.host}` : ""}</b>
      ${pcHost ? cpuLine(pcHost, null) : html`<span><span class="dim" title="Start ros/tools/pc_agent.sh on the main PC (same ROS domain) to see it here and run SLAM on it">no agent</span></span>`}</div>
      <div class="icons">${icons.pc}</div></div>`;
}

/** @param {any} h */
const keepsUpText = (h) => {
  const k = h?.keeps_up;
  if (!k) return "";
  return html`<span class=${k.state === "ok" ? "ok" : k.state === "na" ? "dim" : k.state === "busy" ? "warn" : "err"}>${k.text}</span>`;
};

/** The robot computer's header: host_agent's verdict, else the console's own load. @param {any} h @param {any} st */
function keepsUp(h, st) {
  if (h) return html`<span>${keepsUpText(h)}</span>`;
  const s = st.sys;
  return html`<span class="dim" title="No host_agent on the robot computer: the load average only">${s?.load != null ? `load ${s.load}` : ""}</span>`;
}

/** A computer's CPU in its rack's header (Dec 14): busy %, slack, host_agent's verdict, the busiest core and
 *  temperature (cut first when narrow); click: System. @param {any} h @param {any} st */
function cpuLine(h, st) {
  if (!h) {
    const s = st?.sys;
    return s?.temp_c != null ? html`<span class="dim">${s.temp_c} °C</span>` : null;
  }
  const k = h.keeps_up || {};
  const pct = h.cpu_pct ?? 0;
  const col = k.state === "ok" ? "var(--green)" : k.state === "busy" ? "var(--orange)" : k.state === "over" ? "var(--red)" : "var(--dim)";
  const top = (h.modules || []).slice(0, 5).map((/** @type {any} */ m) => `${m.label} ${m.cpu_pct}%`).join(", ");
  return html`<a class="load" href="#system" title=${`${k.text || ""}\n${h.cpus} cores, memory ${h.mem_used_pct ?? "?"}% used\nBusiest here (100% = one core): ${top || "none seen"}\nClick: System`}>
    <span class="k">CPU</span><span class="bar"><i style=${`width: ${Math.min(100, pct)}%; background: ${col}`}></i></span>
    <span class="mono">${h.cpu_pct == null ? "…" : `${Math.round(pct)}% · ${k.slack_pct}% slack`}</span>
    ${keepsUpText(h)}
    ${h.wifi_warn ? html`<span class="warn" title=${h.wifi_warn}>2.4 GHz Wi-Fi</span>` : null}
    <span class="dim">${k.top_core != null ? `core ${k.top_core}%` : ""}${h.temp_c != null ? ` · ${h.temp_c} °C` : ""}</span></a>`;
}

// -- protections ---------------------------------------------------------------------------------------------

/** A setting's value from the schema. @param {any} schema @param {string} key */
const setting = (schema, key) => (schema?.settings || []).find((/** @type {any} */ x) => x.key === key)?.value;

/** An ON/OFF switch for a boolean setting. @param {{schema: any, k: string, what: string}} p */
function Switch({ schema, k, what }) {
  const v = setting(schema, k);
  if (v == null) return html`<span></span>`;       // keeps the grid's three cells a guard
  return html`<button class=${`sw${v ? " on" : ""}`} title=${`${what}: ${v ? "on (click to turn it off)" : "OFF (click to turn it on)"}`}
    onClick=${() => act("set", { key: k, value: !v })}>${v ? "ON" : "OFF"}</button>`;
}

/** The guards and protections: each a dot, a line, and a switch where the operator may turn it off. @param {any} st @param {any} schema */
function protections(st, schema) {
  const g = st.guard;
  const gr = row(st, "guard");
  const gCls = !gr || gr.state === "na" ? "" : gr.state === "ok" ? "ok" : "err";
  const free = g?.free != null && isFinite(g.free) ? `${g.free.toFixed(1)} m free ahead` : "";
  const gText = st.mcu?.mode === "MANUAL" ? "OFF: RC direct" : !g ? "no word" : g.status === "off" || g.on === false ? "OFF"
    : g.status === "bypass" ? "held off" : ["no_lidar", "lidar_lost", "no_odom"].includes(g.status) ? "BLIND"
      : g.status === "clear" ? `clear${free ? ` · ${free}` : ""}`
        : `${g.status}${g.limit != null ? ` to ${(+g.limit).toFixed(2)} m/s` : ""}${free ? ` · ${free}` : ""}`;
  const fl = st.floor;
  const cells = fl?.cells || {};
  const marked = (cells.obstacle || 0) + (cells.drop || 0) + (cells.step || 0) + (cells.low || 0);
  const flText = !fl ? "not on this robot" : fl.blind ? `blind: ${fl.blind}` : fl.cells
    ? `${marked} cells marked${cells.drop ? ` (${cells.drop} drop)` : ""}${fl.limit ? ` · ${fl.limit} m/s` : ""}` : "sees the floor";
  const lim = st.limits;
  const tr = st.traction;
  const loc = row(st, "localization");
  const ls = st.loc_speed;
  const lsNow = lim?.speed_by === "localization" && lim?.limiting?.speed;      // slowing a drive this moment
  const lsWhy = ls?.why && ls.why !== "off" ? ls.why : ls?.latency_s != null ? `SLAM ${ls.latency_s.toFixed(2)} s late` : "";
  const lsText = !ls ? "not running (needs navigation)" : ls.on === false
    ? `OFF${ls.would != null ? ` · would cap ${ls.would.toFixed(2)} m/s` : ""}${lsWhy ? ` · ${lsWhy}` : ""}`
    : ls.cap == null ? `clear${lsWhy ? ` · ${lsWhy}` : ""}`
      : `${lsNow ? "slowing to" : "caps"} ${ls.cap.toFixed(2)} m/s · ${lsWhy}`;
  const lsCls = !ls ? "" : ls.on === false ? "err" : ls.cap == null ? "ok" : "warn";
  const off = gr?.state === "warn" || tr?.enabled === false || ls?.on === false;
  return html`<div class="rack prot-rack"><div class="hd"><b>Guards and protections</b>
      <span class=${off ? "warn" : ""}>${off ? "not all on" : "all on"}</span></div>
    <div class="prot">
      <span title=${gr?.detail || "The lidar drive guard: every drive stops ~10 cm short of what the lidar sees"}><span class=${`dot ${gCls}`}></span>Lidar guard</span>
      <span class="dim">${gText}</span><${Switch} schema=${schema} k="manual.obstacle_stop" what="The lidar drive guard" />
      <span title="The height map from the floor camera: steps, drops and low obstacles the lidar can't see"><span class=${`dot ${!fl ? "" : fl.blind ? "warn" : "ok"}`}></span>Height layer</span>
      <span class="dim">${flText}</span><span></span>
      <span title="The arm out of its stowed pose caps the base"><span class=${`dot ${lim?.arm_out ? "warn" : "ok"}`}></span>Arm out</span>
      <span class="dim">${lim ? (lim.arm_out ? "capping the base" : "stowed") : "?"}</span><span></span>
      <span title="mcu_link's traction control: caps acceleration when the wheels slip"><span class=${`dot ${!tr ? "" : !tr.enabled ? "err" : tr.active ? "warn" : "ok"}`}></span>Traction</span>
      <span class="dim">${!tr ? "no word" : !tr.enabled ? "OFF" : tr.active ? `slipping · ${tr.cap.toFixed(1)} m/s²` : "no slip"}</span>
      <${Switch} schema=${schema} k="traction.on" what="Traction control" />
      <span title="loc_monitor: the robot drives itself slower while SLAM is late or correcting a lot (navigation, tasks, the AI; never the sticks or the RC)"><span class=${`dot ${lsCls}`}></span>SLAM speed</span>
      <span class="dim" title=${ls ? `source ${ls.source}; lateness ${ls.latency_s ?? "–"} s; largest correction ${ls.correction_m != null ? Math.round(ls.correction_m * 100) : "–"} cm` : ""}>${lsText}</span>
      <${Switch} schema=${schema} k="nav.slam_speed" what="The SLAM speed guard" />
      ${st.vio ? html`<span title="omni_vio: the stereo cameras' odometry into the EKF while healthy (and 1.5 m for the SLAM speed guard instead of 0.6)"><span class=${`dot ${st.vio.enabled === false ? "err" : st.vio.fused ? "ok" : "warn"}`}></span>VIO odometry</span>
      <span class="dim">${st.vio.enabled === false ? `OFF · ${st.vio.state}` : st.vio.fused ? "fused" : `not fused · ${st.vio.state}${st.vio.why ? `: ${st.vio.why}` : ""}`}</span>
      <${Switch} schema=${schema} k="nav.vio" what="VIO odometry" />` : null}
      <span><span class=${`dot ${!loc || loc.state === "na" ? "" : loc.state === "ok" ? "ok" : loc.state === "warn" ? "warn" : "err"}`}></span>Localization</span>
      <span class="dim">${st.localization ? `${st.localization.level}${st.localization.sigma_xy != null ? ` · ±${Math.round(st.localization.sigma_xy * 100)} cm` : ""}` : "no word"}</span><span></span>
    </div></div>`;
}

// -- popovers ------------------------------------------------------------------------------------------------

/** @param {{id: string, st: any, close: () => void}} p */
function Popover({ id, st, close }) {
  return html`<div class="popover" onMouseLeave=${close}>
    <button class="btn small x" onClick=${close} title="Close (Esc)">×</button>
    ${id === "slam" ? html`<${SlamPop} st=${st} />` : id === "limits" ? limitsPop(st) : id === "power" ? powerPop(st) : null}</div>`;
}

/** SLAM: where it runs and how it is doing; "Run on" moves it (Dec 5: the main PC's overrides the robot's, which
 *  takes back over when the PC goes quiet). @param {{st: any}} p */
function SlamPop({ st }) {
  const [busy, setBusy] = useState(false);
  const [msg, setMsg] = useState("");
  const sl = st.slam || {};
  const pcAgent = (st.hosts || []).some((/** @type {any} */ h) => h.role === "pc");
  const arb = sl.arbiter;
  const mapping = sl.mode === "mapping";
  /** @param {string} host @param {boolean} restart */
  const go = async (host, restart = false) => {
    setBusy(true); setMsg("");
    const r = await act("slam_host", { host, restart }, true);
    setMsg(r.message); setBusy(false);
  };
  const [asked, setAsked] = useState(0);        // when "Start on main PC" was clicked (its agent shows within ~10 s)
  const pcWhy = !pcAgent ? "The main PC isn't heard from: start its agent"
    : sl.busy || !sl.mode ? "SLAM is starting" : "";
  const waiting = !pcAgent && asked && Date.now() - asked < 30000;
  return html`<h3>SLAM</h3>
    <p>${sl.mode ? `${sl.mode === "mapping" ? "Making a map" : `Localizing on ${sl.map}`}` : sl.busy ? "Starting" : "Not running"}
      ${sl.host === "pc" && html`<br/><span class="dim">On the main PC; the robot's own runs in standby and takes over when the PC goes quiet (1.5 s)</span>`}</p>
    <div class="row" style="gap: 6px; align-items: center"><span class="k">Run on</span>
      <span class="seg" style="margin: 0">
        <button class=${`btn small${sl.host !== "pc" ? " on" : ""}`} style="flex: none; overflow: visible" disabled=${busy}
          onClick=${() => sl.host === "pc" && go("robot")}>Robot computer</button>
        <button class=${`btn small${sl.host === "pc" ? " on" : ""}`} style="flex: none; overflow: visible"
          disabled=${busy || (sl.host !== "pc" && (!!pcWhy || mapping))} title=${pcWhy || (mapping ? "A map is being made: moving SLAM starts it again" : "Experimental: the main PC's SLAM, the robot's own as the fallback")}
          onClick=${() => sl.host !== "pc" && go("pc")}>Main PC</button></span>
      ${mapping && pcAgent && sl.host !== "pc" && html`<button class="btn small" disabled=${busy} title="Start a new map on the main PC (the map being made is lost)" onClick=${() => go("pc", true)}>New map on the PC</button>`}</div>
    ${pcWhy && sl.host !== "pc" && html`<p class="dim">${pcWhy}</p>`}
    ${!pcAgent && html`<div class="row" style="gap: 8px; align-items: center">
      <a class="btn small" style="flex: none; text-decoration: none" href="omni-pc:start" onClick=${() => setAsked(Date.now())}
        title="Runs ros/tools/pc_agent.cmd on this PC (the browser asks once before opening it)">Start on main PC</a>
      <span class="dim">${waiting ? "starting: the main PC shows here within ~10 s"
        : asked ? "Nothing yet? On the PC, run ros\\tools\\pc_agent.cmd --register once (or pc_agent.cmd itself)"
          : "the browser must run on the main PC"}</span></div>`}
    ${sl.host === "pc" && html`<div class="kv" style="margin-top: 6px">
      <span class="k">PC job</span><span>${sl.pc ? `${sl.pc.state}${sl.pc.up_s != null ? ` · up ${sl.pc.up_s} s` : ""}${sl.pc.detail ? ` · ${sl.pc.detail}` : ""}` : "no word from the PC"}</span>
      <span class="k">in use</span><span class=${arb?.source === "pc" ? "ok" : "warn"}>${!arb ? "the arbiter isn't reporting" : arb.source === "pc" ? "the main PC's" : "the robot's own (fallback)"}</span>
      <span class="k">PC age</span><span class="mono">${arb?.pc_age_s != null ? `${arb.pc_age_s} s` : "—"}</span>
      ${arb?.pc_minus_robot && html`<span class="k">PC − robot</span><span class="mono">${(100 * Math.hypot(arb.pc_minus_robot.dx_m, arb.pc_minus_robot.dy_m)).toFixed(0)} cm · ${arb.pc_minus_robot.dyaw_deg}°</span>`}
      ${arb?.last_switch && html`<span class="k">last switch</span><span>to ${arb.last_switch.to}: ${arb.last_switch.why}</span>`}</div>`}
    ${msg && html`<p class="dim">${msg}</p>`}
    <p><a href="#slam">SLAM page</a></p>
    <${NavHostPop} st=${st} pcAgent=${pcAgent} />`;
}

/** Navigation (Dec 15, Fernando: "Nav2 and a height map run on main PC button, similar to the SLAM one"): where Nav2
 *  and the D435's height map run; the robot takes them back by itself when the PC goes quiet (nav_host.py).
 *  @param {{st: any, pcAgent: boolean}} p */
function NavHostPop({ st, pcAgent }) {
  const [busy, setBusy] = useState(false);
  const [msg, setMsg] = useState("");
  const n = st.navhost || {};
  if (!n.movable) return null;                    // the robot step runs Nav2 itself (the sim): nothing to move
  /** @param {string} host */
  const go = async (host) => {
    setBusy(true); setMsg("");
    const r = await act("nav_host", { host }, true);
    setMsg(r.message); setBusy(false);
  };
  const what = n.depth ? "Nav2 and the height map" : "Nav2";
  const inUse = n.in_use === "pc" ? "the main PC's" : n.in_use === "robot" ? "the robot's" : "none yet (moving or starting)";
  const pcWhy = !pcAgent ? "The main PC isn't heard from: start its agent" : "";
  return html`<h3 style="margin-top: 10px">Navigation</h3>
    <p class="dim">${what}: the robot computer's biggest load (Dec 15: the Pi 72 → 46% busy with them on the PC). The lidar guard and the stop stay on the robot.</p>
    <div class="row" style="gap: 6px; align-items: center"><span class="k">Run on</span>
      <span class="seg" style="margin: 0">
        <button class=${`btn small${n.host !== "pc" ? " on" : ""}`} style="flex: none; overflow: visible" disabled=${busy}
          onClick=${() => n.host === "pc" && go("robot")}>Robot computer</button>
        <button class=${`btn small${n.host === "pc" ? " on" : ""}`} style="flex: none; overflow: visible"
          disabled=${busy || (n.host !== "pc" && !!pcWhy)} title=${pcWhy || `Experimental: ${what} on the main PC (full quality); a navigation task stops while it moves; the robot's own takes back over if the PC goes quiet (18 s)`}
          onClick=${() => n.host !== "pc" && go("pc")}>Main PC</button></span></div>
    <div class="kv" style="margin-top: 6px">
      <span class="k">in use</span><span class=${n.in_use === "none" ? "warn" : n.in_use === n.host ? "ok" : "warn"}>${inUse}</span>
      <span class="k">robot's</span><span>${n.local || "?"}</span>
      ${n.host === "pc" && html`<span class="k">PC job</span><span>${n.pc ? `${n.pc.state}${n.pc.up_s != null ? ` · up ${n.pc.up_s} s` : ""}${n.pc.detail ? ` · ${n.pc.detail}` : ""}` : "no word from the PC"}</span>`}
      ${n.detail && html`<span class="k">last</span><span>${n.detail}</span>`}</div>
    ${msg && html`<p class="dim">${msg}</p>`}`;
}

/** @param {number | null | undefined} x @param {number} [d] */
const fx = (x, d = 1) => (x == null ? "–" : x.toFixed(d));

/** Power in one line for the icon's tooltip. @param {any} st */
function powerTip(st) {
  const p = st.power;
  if (!p) return "Voltages, currents and temperatures: no word from the MCU";
  const t = Math.max(0, ...(p.motor_temp || []));
  const rails = p.rail_12 ? `; 12 V rail ${fx(p.rail_12.v)} V, 19 V rail ${fx(p.rail_19?.v)} V` : "";
  return `Pack ${fx(p.v)} V${p.i_bus != null ? `, ${fx(p.i_bus)} A` : ""}${rails}; motors ${fx(p.motor_a_sum)} A in all` +
    `${(p.motor_temp || []).length ? `, hottest ${t} °C` : ""}. Click: every reading`;
}

/** Voltages, currents and temperatures (Dec 5, Fernando: was "Pack"): the pack, each motor, live. @param {any} st */
function powerPop(st) {
  const p = st.power;
  if (!p) return html`<h3>Power</h3><p class="dim">No word from the MCU.</p>`;
  const hot = (/** @type {number} */ c) => (c >= 70 ? "err" : c >= 55 ? "warn" : "");
  const bat = row(st, "battery");
  // Dec 14 (protocol 13): the INA3221's CH2 (12 V, the arm) and CH3 (19 V, the computer); 0 V = off or not measured
  const rail = (/** @type {any} */ r) =>
    !r ? html`<span class="dim">no word from the MCU</span>`
      : r.v < 0.5 ? html`<span class="dim">off or not measured (${fx(r.v, 2)} V)</span>`
      : `${fx(r.v, 2)} V · ${fx(r.i, 2)} A · ${fx(r.v * r.i, 1)} W`;
  return html`<h3>Power: voltages, currents, temperatures</h3>
    <div class="kv">
      <span class="k">pack</span><span class="mono">${fx(p.v, 2)} V${st.mcu?.battery_pct != null ? html` <span class="dim">(${st.mcu.battery_pct}%)</span>` : ""}</span>
      <span class="k">pack current</span><span class="mono">${p.i_bus != null ? `${fx(p.i_bus, 2)} A · ${fx(p.w, 0)} W` : html`<span class="dim">not measured (the firmware's INA reports 0)</span>`}</span>
      <span class="k">12 V rail (arm)</span><span class="mono">${rail(p.rail_12)}</span>
      <span class="k">19 V rail (computer)</span><span class="mono">${rail(p.rail_19)}</span>
      <span class="k">motors, in all</span><span class="mono">${fx(p.motor_a_sum, 2)} A</span>
    </div>
    <table class="params" style="margin-top: 8px"><thead><tr><td></td><td class="dim">current</td><td class="dim">winding</td><td class="dim">driver</td></tr></thead><tbody>
      ${[0, 1, 2, 3].map((k) => html`<tr><td>Motor ${k + 1}</td>
        <td class="mono">${fx(p.motor_a?.[k], 2)} A</td>
        <td class=${`mono ${hot(p.motor_temp?.[k] ?? 0)}`}>${p.motor_temp?.[k] ?? "–"} °C</td>
        <td class=${`mono ${hot(p.driver_temp?.[k] ?? 0)}`}>${p.driver_temp?.[k] ?? "–"} °C</td></tr>`)}
    </tbody></table>
    ${bat?.detail && html`<p class="dim">${bat.detail}</p>`}
    <p><a href="#health">Health: the last 30 minutes</a> · <a href="#motors">Motors</a></p>`;
}

/** The limit stack mode_manager applies, top to bottom. @param {any} st */
function limitsPop(st) {
  const l = st.limits;
  const sp = st.speed || {};
  if (!l) return html`<h3>Limits</h3><p class="dim">The mode manager isn't reporting its limits (/drive_limits).</p>`;
  const m = l.mode;
  return html`<h3>Limits in force: ${l.speed.toFixed(2)} m/s · ${l.turn_deg}°/s</h3>
    <p class="dim">Every drive (RC, sticks, navigation, the AI) passes these in mode_manager; each can only lower them.
      A driver may always ask for less. The AI asks slow, medium or fast and never gets more than the mode.</p>
    <table class="params"><tbody>
      <tr><td>1 · Firmware</td><td>gentle profile in Slow, full otherwise; traction, watchdogs, e-stop (compiled in)</td></tr>
      <tr><td>2 · Speed mode</td><td><b>${m}</b> (${l.source}): ${sp.caps?.[m] ?? "?"} m/s, ${sp.turns_deg?.[m] ?? "?"}°/s</td></tr>
      <tr><td>3 · Ceiling</td><td>${l.ceiling} m/s for everything for now</td></tr>
      <tr><td>4 · Arm out</td><td>${l.arm_out ? html`<span class="warn">out: capping speed and turn</span>` : "stowed: no cap"}</td></tr>
      <tr><td>5 · SLAM speed</td><td>${!st.loc_speed ? "not running (needs navigation)" : st.loc_speed.on === false ? "off"
        : st.loc_speed.cap == null ? "clear" : html`<span class="warn">${st.loc_speed.cap.toFixed(2)} m/s: ${st.loc_speed.why}</span>`}: self-driving only (navigation, tasks, the AI), never the sticks or the RC</td></tr>
      <tr><td>6 · Lidar guard</td><td>${st.guard ? `${st.guard.status}${st.guard.status !== "clear" && st.guard.limit != null ? ` to ${(+st.guard.limit).toFixed(2)} m/s` : ""}: stops ~10 cm short of what the lidar sees; moving away is never limited` : "no word"}</td></tr>
    </tbody></table>
    <p class="dim">Speed set by: ${by(l.speed_by)} · turn set by: ${by(l.turn_by)} · driving now: ${l.driver || "nobody"}</p>`;
}
