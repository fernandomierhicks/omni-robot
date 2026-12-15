// @ts-check
/* omni console: one page to watch and command the robot, arranged by what the operator wants to do:
     Home   have it do something: what it's doing now and its health, the map and its camera, the modes (driving by
            hand and Call among them; the gamepad also drives from every page), what ran (and each mode's page)
     Map    places, routes, rooms, SLAM, and the tasks that use them (Go To, Patrol, Explore)
     Arm    the fitted payload (Catch on the catch robot)
     Sensors cameras, vision, the lidar, the IMU, the base's samples, each wheel motor (Dec 5: was See, with Test's
            sensors moved in)
     Check  check it works: preflight, bring-up, calibration, the sim's faults (was Test)
     Robot  look inside or tune it (a menu): health, logbook, face, settings, RC, system, version, ROS
   The workspaces are a rail on the left (Dec 5: the map gets the height). The robot lists its features and their workspaces (features.js), and says which can start now and why not (status
   "avail": its caps and its preflight); whatever can't is greyed everywhere with those words. Each page's address is
   its feature id (#goto, #tidy, #manual, ...), the same as before the workspaces, so links and
   ros/tools/console_smoke.py keep working. The status band
   is always at the top. The robot serves this page (omni_console's supervisor, or console_web) and the page talks
   to it through rosbridge (ros.js) and, for starting and stopping its software, to the supervisor (system.js). */
import { html, render, useEffect, useRef, useState } from "../vendor/htm-preact-standalone.mjs";
import { useDriveLoop } from "./drive.js";
import { availability, features, isServer, payloadLabel, visible, WORKSPACES } from "./features.js";
import { PAGE_VERSION, command, connect, useStore } from "./ros.js";
import { Icon } from "./icons.js";
import { StatusBar } from "./statusbar.js";
import { runningStep, startStep, stepArgs } from "./system.js";
import { ArmTab } from "./tabs/arm.js";
import { BaseTab } from "./tabs/base.js";
import { BringupTab } from "./tabs/bringup.js";
import { CalibrateTab } from "./tabs/calibrate.js";
import { CallTab } from "./tabs/call.js";
import { CamerasTab } from "./tabs/cameras.js";
import { CatchTab } from "./tabs/catch.js";
import { ExploreTab } from "./tabs/explore.js";
import { FaceTab } from "./tabs/face.js";
import { FaultsTab } from "./tabs/faults.js";
import { FeatureTab } from "./tabs/feature.js";
import { FollowTab } from "./tabs/follow.js";
import { DanceTab, FetchTab, GoalieTab, MessageTab, TowerTab } from "./tabs/fun.js";
import { GotoTab } from "./tabs/goto.js";
import { HealthTab } from "./tabs/health.js";
import { HomeTab, fmtUp } from "./tabs/home.js";
import { ImuTab } from "./tabs/imu.js";
import { VioTab } from "./tabs/vio.js";
import { LidarTab } from "./tabs/lidar.js";
import { LogbookTab } from "./tabs/logbook.js";
import { ManualTab } from "./tabs/manual.js";
import { MapEditTab } from "./tabs/mapedit.js";
import { MotorsTab } from "./tabs/motors.js";
import { PatrolTab } from "./tabs/patrol.js";
import { PreflightTab } from "./tabs/preflight.js";
import { ProgramTab } from "./tabs/program.js";
import { RcTab } from "./tabs/rc.js";
import { RosTab } from "./tabs/rostab.js";
import { SettingsTab } from "./tabs/settings.js";
import { SlamTab } from "./tabs/slam.js";
import { SystemTab } from "./tabs/system.js";
import { ThrowerTab } from "./tabs/thrower.js";
import { TidyTab } from "./tabs/tidy.js";
import { VersionTab, mismatch } from "./tabs/version.js";
import { ObjectsTab } from "./tabs/objects.js";
import { VisionTab } from "./tabs/vision.js";
import { Banner } from "./ui.js";

/** Each feature's page (feature id -> component). A feature the robot lists without one here: FeatureTab. */
const PAGES = /** @type {Record<string, any>} */ ({
  home: HomeTab,
  tidy: TidyTab,
  fetch: FetchTab,
  tower: TowerTab,
  message: MessageTab,
  dance: DanceTab,
  goalie: GoalieTab,
  follow: FollowTab,
  program: ProgramTab,
  manual: ManualTab,
  call: CallTab,
  goto: GotoTab,
  patrol: PatrolTab,
  explore: ExploreTab,
  slam: SlamTab,
  mapedit: MapEditTab,
  arm: ArmTab,
  catch: CatchTab,
  thrower: ThrowerTab,
  cameras: CamerasTab,
  objects: ObjectsTab,
  vision: VisionTab,
  preflight: PreflightTab,
  bringup: BringupTab,
  calibrate: CalibrateTab,
  base: BaseTab,
  motors: MotorsTab,
  lidar: LidarTab,
  imu: ImuTab,
  vio: VioTab,
  faults: FaultsTab,
  face: FaceTab,
  health: HealthTab,
  logbook: LogbookTab,
  rc: RcTab,
  settings: SettingsTab,
  system: SystemTab,
  version: VersionTab,
  ros: RosTab,
});

/** A page that needs the robot's software, while it doesn't answer: what's going on, and a button to start it (the
 *  step that ran last, else the arm robot's, else "robot", else the first; with the arguments System would use). @param {{feature: any}} p */
function NeedsRobot({ feature }) {
  const s = useStore("supervisor", "conn");
  const [busy, setBusy] = useState(false);
  const sup = s.supervisor;
  const run = runningStep();
  const last = sup?.current;
  const steps = /** @type {any[]} */ (sup?.steps || []);
  const step = steps.find((x) => x.id === last?.step) || steps.find((x) => x.id === "arm")
    || steps.find((x) => x.id === "robot") || steps[0];
  const go = async () => { setBusy(true); await startStep(step.id, stepArgs(step)); setBusy(false); };
  const up = run?.uptime_s || 0;
  let body;
  if (!sup) {
    body = html`<p>This page isn't served by the supervisor, so it can't start the software from here: start it
      from the Launcher (or <span class="mono">omni.sh</span>), or open the robot's own address.</p>`;
  } else if (sup.unreachable) {
    body = html`<p class="err">The robot's page server isn't answering: the robot (or its Wi-Fi) is down.</p>`;
  } else if (run) {
    body = html`<p><b>${run.label}</b> is ${run.state === "stopping" ? "stopping" : "starting"} (up ${fmtUp(up)}). This
      page appears by itself once it answers, usually within half a minute.</p>
      ${up > 90 && run.state === "running" && html`<p class="warn">It has been up ${fmtUp(up)} without answering: its log
        is in <a href="#system">Robot › System</a>.
        <button class="btn small" style="margin-left: 6px" disabled=${busy} onClick=${go}>Restart it</button></p>`}`;
  } else {
    body = html`
      ${last?.state === "exited" && (last.code || last.unexpected) && html`<p class="warn">${last.label} stopped
        (exit ${last.code})${last.gave_up ? " after crashing 4 times in 5 minutes" : ""}: its log is
        in <a href="#system">Robot › System</a>.</p>`}
      <p>The robot's software isn't running.</p>
      <button class="btn go big" disabled=${busy || !step} onClick=${go}>
        ${busy ? "Starting..." : `Start ${step ? step.label : "the robot"}`}</button>`;
  }
  return html`<div class="full"><div class="card" style="max-width: 600px; margin: 24px auto">
    <h2>${feature.label} needs the robot's software</h2>
    ${feature.hint && html`<p class="dim">${feature.hint}</p>`}
    ${body}
    ${sup && html`<p class="dim" style="font-size: 13px; margin-top: 12px">Other steps and their options
      in <a href="#system">Robot › System</a>.</p>`}
  </div></div>`;
}

/** Where the Robot menu opens: fixed to the viewport beside its button (Dec 5: inside the rail, which scrolls, an
 *  absolute menu was clipped and hidden behind the page), growing up from the button's bottom when it sits low.
 *  @param {HTMLElement | null} b */
function menuPlace(b) {
  if (!b) return "";
  const r = b.getBoundingClientRect();
  if (window.innerWidth <= 760) return `position: fixed; top: ${r.bottom}px; right: ${Math.max(4, window.innerWidth - r.right)}px; left: auto`;
  const low = r.top > window.innerHeight / 2;
  return `position: fixed; left: ${r.right + 2}px; right: auto; ${low ? `bottom: ${window.innerHeight - r.bottom}px; top: auto` : `top: ${r.top}px`}; max-height: calc(100vh - 16px); overflow-y: auto`;
}

/* The Launcher opens the page with ?drive=1: once the robot's software answers (it starts in Idle) it goes to Manual,
   so the gamepad drives straight away. Tried every few seconds for two minutes (the step may still be starting). */
const drive = { want: new URLSearchParams(location.search).has("drive"), until: Date.now() + 120000, last: 0 };

/** The page last opened in each workspace (a workspace's button goes back there). */
const lastIn = /** @type {Record<string, string>} */ ((() => {
  try { return JSON.parse(sessionStorage.getItem("console.last") || "{}"); } catch { return {}; }
})());

function App() {
  const s = useStore("status", "conn", "version", "schema");
  const [tab, setTab] = useState(() => location.hash.slice(1) || "home");
  const [menu, setMenu] = useState(false);
  const robotBtn = useRef(/** @type {HTMLButtonElement | null} */ (null));
  const list = features();
  useDriveLoop(s.status?.mission, tab === "manual" || tab === "call" || tab === "motors");   // the gamepad: every tab
  useEffect(() => {
    const st = s.status;
    if (!drive.want || !st || Date.now() - drive.last < 3000) return;
    if (st.mission !== "IDLE" || Date.now() > drive.until) {
      drive.want = false;
      history.replaceState(null, "", location.pathname + location.hash);
      return;
    }
    drive.last = Date.now();
    command("mission", { name: "MANUAL" }).then((r) => { if (r.ok) drive.want = false; });   // else: the next status
  }, [s.status]);
  useEffect(() => {
    const f = () => { setTab(location.hash.slice(1) || "home"); setMenu(false); };
    window.addEventListener("hashchange", f);
    return () => window.removeEventListener("hashchange", f);
  }, []);
  const st = s.status;
  const cur = list.find((x) => x.id === tab);
  const group = cur?.group || (tab === "home" ? "home" : "");
  useEffect(() => {
    if (!group) return;
    lastIn[group] = tab;
    try { sessionStorage.setItem("console.last", JSON.stringify(lastIn)); } catch { /* */ }
  }, [tab, group]);
  const pageMismatch = st && st.version && st.version !== PAGE_VERSION;
  const fw = mismatch(s.version);
  const shown = list.filter((x) => visible(x, st));
  const inGroup = (/** @type {string} */ g) => shown.filter((x) => x.group === g);
  const live = (/** @type {any} */ x) => !!x.mission && st?.mission === x.mission;
  /** @param {string} g */
  const open = (g) => {
    const pages = inGroup(g);
    const back = pages.find((x) => x.id === lastIn[g]);
    const first = back || pages.find((x) => availability(x, st).ok) || pages[0];
    if (first) location.hash = first.id;
  };
  const labels = /** @type {Record<string, string>} */ (Object.fromEntries(WORKSPACES));
  labels.payload = payloadLabel(list, st);
  const bar = WORKSPACES.filter(([g]) => g !== "robot" && inGroup(g).length);
  const robotPages = inGroup("robot");
  const sub = group && group !== "robot" && tab !== "home" ? inGroup(group) : [];   // Home lists its tasks itself
  const Page = PAGES[tab] || (cur ? FeatureTab : HomeTab);
  const needsRobot = !!cur && !st && !isServer(cur);           // its software isn't answering: offer to start it
  const WS_ICON = /** @type {Record<string, string>} */ ({ home: "home", map: "slam", payload: "arm", see: "cam", test: "check", robot: "robot" });
  return html`
    <${StatusBar} />
    <div class="shell">
    <nav class="tabbar rail">
      ${bar.map(([g]) => html`<button key=${g} class=${`tab${group === g ? " sel" : ""}${inGroup(g).some((x) => availability(x, st).ok) ? "" : " off"}`}
        title=${inGroup(g).some((x) => availability(x, st).ok) ? labels[g] : availability(inGroup(g)[0], st).why} onClick=${() => open(g)}>
        <${Icon} name=${WS_ICON[g] || "web"} size=${24} /><span>${labels[g]}</span>${inGroup(g).some(live) && html`<span class="live" title="A task here is running"></span>`}</button>`)}
      <span class="sep"></span>
      <span class="menu-wrap">
        <button ref=${robotBtn} class=${`tab${group === "robot" ? " sel" : ""}`} onClick=${() => setMenu(!menu)} aria-haspopup="true" aria-expanded=${menu}
          title=${group === "robot" && cur ? `Robot: ${cur.label}` : "Robot"}>
          <${Icon} name="robot" size=${24} /><span>Robot ▸</span></button>
        ${menu && html`<div class="menu" style=${menuPlace(robotBtn.current)} onMouseLeave=${() => setMenu(false)}>
          ${robotPages.map((x) => {
            const a = availability(x, st);
            return html`<button class=${`item${tab === x.id ? " sel" : ""}${a.ok ? "" : " off"}`} title=${a.ok ? x.hint : a.why}
              onClick=${() => { location.hash = x.id; }}>${x.label}</button>`;
          })}</div>`}
      </span>
    </nav>
    <div class="col">
    ${sub.length > 1 && html`<nav class="subbar">${sub.map((x) => {
      const a = availability(x, st);
      return html`<button key=${x.id} class=${`sub${tab === x.id ? " sel" : ""}${a.ok ? "" : " off"}`}
        title=${a.ok ? x.hint : a.why} onClick=${() => { location.hash = x.id; }}>
        ${x.label}${live(x) && html`<span class="live"></span>`}</button>`;
    })}</nav>`}
    ${pageMismatch && html`<${Banner} red=${true} title="Version mismatch.">The robot's console is ${st.version}, this page ${PAGE_VERSION}: reload the page (Ctrl+F5).<//>`}
    ${fw && html`<${Banner} red=${true} title="Firmware mismatch.">${fw} (Version tab)<//>`}
    <main class="page" onClick=${() => menu && setMenu(false)}>${needsRobot
      ? html`<${NeedsRobot} feature=${cur} />` : html`<${Page} feature=${cur} />`}</main>
    </div></div>`;
}

render(html`<${App} />`, /** @type {HTMLElement} */ (document.getElementById("app")));
connect();
