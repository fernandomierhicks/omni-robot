// @ts-check
/* Arm (the payload workspace on the arm robot): the SO-101 moved by hand from the computer. omni_arm's arm_node does
   every bit of the moving and refuses what isn't clear (the Logbook and this page say why): a goal as a tool pose
   (point, pitch, roll), joint angles or a named / saved pose is planned clear of the robot, the floor and the arm
   itself (always: there is no switch), shown as a path, then played; nudges move the tool in straight lines; the
   gripper opens to a gap; a pose put there by hand (torque off) can be saved. Nothing here works while the tidy runs:
   it owns the arm. ArmPad is the short version Drive shows beside the base. */
import { html, useEffect, useRef, useState } from "../../vendor/htm-preact-standalone.mjs";
import { ArmView, NUDGE_MAX, samplePath, trailOf } from "../armview.js";
import { useGate } from "../features.js";
import { act, useStore } from "../ros.js";
import { saveStepArgs, startStep, stepArgs } from "../system.js";
import { Banner, Gate, HelpBox } from "../ui.js";
import { ArmCamera, ArmObjects, ArmSelection, selectionAt, useScene } from "./armsee.js";

/** No arm state: say why and offer to start it. On the robot computer the robot step's arm option (hardware.launch.py
 *  arm:=true: the servo bus's driver and arm_node join the step, which restarts); in the sim the arm robot's step. */
function ArmStart() {
  const s = useStore("supervisor");
  const [busy, setBusy] = useState(false);
  const sup = s.supervisor;
  const steps = /** @type {any[]} */ (sup?.steps || []);
  const robot = steps.find((x) => x.id === "robot");
  const withArm = robot?.args?.some((/** @type {any} */ a) => a.key === "arm");
  const simArm = steps.find((x) => x.id === "arm");
  const cur = sup?.current;
  const armOn = cur?.step === "robot" && cur?.state === "running" && String(cur?.args?.arm) === "true";
  const go = async (/** @type {any} */ step, /** @type {Record<string, string>} */ args) => {
    setBusy(true); saveStepArgs(step.id, args); await startStep(step.id, args); setBusy(false);
  };
  if (withArm && armOn) {
    return html`<${Banner} title="The arm is switched on, but it isn't answering yet.">arm_node starts with the robot's
      software and holds the arm where it is once it finds the servo bus. Still nothing after half a minute: the
      SO-101's bus adapter isn't plugged in, its 12 V is off, or there's no arm calibration (the step's log in
      <a href="#system">Robot › System</a> says which).<//>`;
  }
  if (withArm) {
    return html`<div class="gate"><b>The arm is off.</b>
      <div>The robot's software runs without the arm. Switching it on restarts the robot's software with the SO-101's
        driver and arm_node (the base stops for the restart, about half a minute).</div>
      <button class="btn go" style="margin-top: 8px" disabled=${busy || cur?.state === "stopping"}
        onClick=${() => { if (confirm("Restart the robot's software with the arm on? Whatever it's doing stops.")) go(robot, { ...stepArgs(robot), arm: "true" }); }}>
        ${busy ? "Restarting..." : "Switch the arm on"}</button></div>`;
  }
  if (simArm) {
    return html`<div class="gate"><b>No arm in this sim world.</b>
      <div>The arm robot runs in its own step ('${simArm.label}').</div>
      <button class="btn go" style="margin-top: 8px" disabled=${busy}
        onClick=${() => go(simArm, stepArgs(simArm))}>${busy ? "Starting..." : `Start '${simArm.label}'`}</button></div>`;
  }
  return html`<${Banner} title="No arm.">This needs the arm robot's software (omni_arm's arm_node), and this page
    can't start it from here: start it from the Launcher or omni.sh.<//>`;
}

export const WRIST = "/arm_cam/image_raw";
const POSES = [["stow", "Fold (stow)"], ["ready", "Ready"], ["high", "High"], ["look", "Look ahead"], ["drop", "Over the bin"]];
/** The Goto page's named poses: the arm's own and the show poses (omni_arm manual.SHOW_POSES; arm_node offers each
 *  only where it is clear, and says so if one isn't). */
const NAMED = [...POSES, ["look_left", "Look left"], ["look_right", "Look right"], ["look_up", "Look up"],
  ["look_down", "Look down"], ["zero", "Zero pose (calibration)"]];

/** @param {object} args */
const arm = (args) => act("arm", args);

/** The poses and the gripper (greyed while the robot refuses arm moves: arm feature unavailable). Hold is never.
 *  @param {{a: any, busy: boolean}} p */
export function ArmPad({ a, busy }) {
  const g = useGate("arm");
  const off = !a || busy || !g.ok;
  return html`<div class="row" style="flex-wrap: wrap; gap: 6px">
    ${POSES.map(([n, label]) => html`<button class="btn small" disabled=${off} onClick=${() => arm({ do: "pose", name: n })}>${label}</button>`)}
    <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", open: true })}>Open</button>
    <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", gap_mm: 0 })}>Close</button>
    <button class="btn small" disabled=${!a} onClick=${() => arm({ do: "hold" })} title="Hold where it is (torque on)">Hold</button>
  </div>`;
}

/** A value kept in the browser between visits. @template T @param {string} key @param {T} init @returns {[T, (v: T) => void]} */
function useKept(key, init) {
  const [v, setV] = useState(() => {
    try { const s = localStorage.getItem(key); return s === null ? init : JSON.parse(s); } catch { return init; }
  });
  return [v, (/** @type {any} */ x) => { setV(x); try { localStorage.setItem(key, JSON.stringify(x)); } catch { /* */ } }];
}

/** The arm's model for the drawing: asked of the console until it has one. */
function useModel(/** @type {boolean} */ up) {
  const [model, setModel] = useState(/** @type {any} */ (null));
  useEffect(() => {
    if (model || !up) return undefined;
    let stop = false;
    const ask = async () => {
      const r = await act("arm", { do: "model" }, true);
      if (stop) return;
      if (r.ok && r.data) setModel(r.data); else setTimeout(ask, 2000);
    };
    ask();
    return () => { stop = true; };
  }, [model, up]);
  return model;
}

const num = (/** @type {any} */ v) => (v === "" || v === null || v === undefined || Number.isNaN(Number(v)) ? null : Number(v));
const f1 = (/** @type {number | undefined} */ v) => (v === undefined || v === null ? "–" : v.toFixed(1));

/** A small number field. @param {{label: string, value: any, set: (v: string) => void, unit?: string, w?: string}} p */
function Field({ label, value, set, unit = "", w = "5.5em" }) {
  return html`<label class="row" style="gap: 4px; align-items: center">
    <span class="k" style="min-width: 3.2em">${label}</span>
    <input type="number" step="any" style=${`width: ${w}`} value=${value ?? ""}
      onInput=${(/** @type {any} */ e) => set(e.currentTarget.value)} />
    <span class="dim">${unit}</span></label>`;
}

// what the arm says when it won't do a move (arm_node's events: "<what>: refused, <why>", a strain stop)
const REFUSED = /refused|out of reach|outside its range|strained|no clear way|can't/i;

/** The newest refusal among the arm's events since the page opened, shown for 10 s (a click closes it): a move that
 *  doesn't happen says why, wherever it was asked from (the 3D view's arrows, Go, a nudge). @param {any} a */
function useRefusal(a) {
  const seen = useRef(/** @type {number | null} */ (null));
  const timer = useRef(0);
  const [msg, setMsg] = useState("");
  const evs = /** @type {any[]} */ (a?.events || []);
  const top = evs.length ? evs[evs.length - 1].n : 0;
  useEffect(() => {
    if (seen.current === null || top < seen.current) { seen.current = top; return; }   // before (or a restart): not news
    const fresh = evs.filter((e) => e.n > /** @type {number} */ (seen.current) && REFUSED.test(String(e.text)));
    seen.current = top;
    if (!fresh.length) return;
    setMsg(String(fresh[fresh.length - 1].text).replace(/^tidy: /, ""));
    clearTimeout(timer.current);
    timer.current = window.setTimeout(() => setMsg(""), 10000);
  }, [top]);
  useEffect(() => () => clearTimeout(timer.current), []);
  return { msg, dismiss: () => { clearTimeout(timer.current); setMsg(""); } };
}

/** Dec 14: on the robot the arm and its D435 sleep (the Pi's CPU) until woken here; awake, driving waits and Nav2 +
 *  SLAM pause. Never gated by useGate("arm"): it is how the arm becomes available.
 *  @param {{w: any, mission: string | undefined}} p */
function ArmWake({ w, mission }) {
  if (!w?.sleeps) return null;
  const parked = mission === "IDLE" || mission === "MANUAL";
  if (w.woken) {
    return html`<${Banner} title="The arm is awake.">Driving, Nav2 and SLAM are paused until it sleeps.
      <div class="row" style="margin-top: 6px"><button class="btn small" onClick=${() => arm({ do: "sleep" })}>Sleep arm</button></div><//>`;
  }
  return html`<${Banner} title=${w.awake ? "The arm is awake for a task." : "The arm is asleep."}>
    ${w.awake ? "A task or the AI uses it; it sleeps again when done." : "Its servos hold where they are and the D435 is off, to save the robot computer's CPU. Wake it to move it here (driving, Nav2 and SLAM pause meanwhile)."}
    <div class="row" style="margin-top: 6px"><button class="btn small" disabled=${!parked}
      title=${parked ? "" : "Stop the task first"} onClick=${() => arm({ do: "wake" })}>Wake arm</button></div><//>`;
}

export function ArmTab() {
  const s = useStore("status");
  const st = s.status;
  const a = st?.arm;
  const g = useGate("arm");
  const tidy = st?.mission === "TIDY";
  const estop = !!a?.estop;
  const busy = tidy || !g.ok || estop;
  const man = a?.manual || {};
  const here = man.here;
  const pv = man.preview;
  const model = useModel(!!a);
  const v = st?.vision;
  const [live, setLive] = useKept("arm.live", true);              // the depth's points and the objects in the drawing
  const [showFloor, setShowFloor] = useKept("arm.floor", true);
  const [surface, setSurface] = useKept("arm.surface", true);    // the depth as a surface (else points)
  const [showReach, setShowReach] = useKept("arm.reach", true);  // Dec 14: reach x the depth's view (armreach.js)
  const scene = useScene(!!a && live);
  const [sel, setSel] = useState(/** @type {any} */ (null));     // the point selected (3D view, picture or list)
  /** a new selection keeps where it was picked (p0): the marker's handle moves p, the card shows the offset */
  const select = (/** @type {any} */ x) => setSel(x ? { ...x, p0: x.p0 || x.p } : null);
  const refusal = useRefusal(a);

  const [speed, setSpeed] = useKept("arm.speed", 20);              // % of the servos' no-load speed
  const [mode, setMode] = useKept("arm.goal_mode", "pose");        // pose | joints | named
  const [step, setStep] = useKept("arm.jog_step", 5);
  const [nstep, setNstep] = useKept("arm.nudge_mm", 10);
  const [astep, setAstep] = useKept("arm.nudge_deg", 10);
  const [frame, setFrame] = useKept("arm.nudge_frame", "base");
  const [into, setInto] = useKept("arm.into_mm", 0);             // a pose's point this far into the jaw (Dec 8)
  // the selected point's aim (Dec 14): hover mm, pitch, roll, the fingers-down heading (deg), from above
  const [aim0, setAim] = useKept("arm.aim", { hover: 20, pitch: 90, roll: 0, yaw: 90, above: true });
  const aim = { hover: 20, pitch: 90, roll: 0, yaw: 90, above: true, ...aim0 };
  const [pose, setPose] = useState(/** @type {Record<string, any>} */ ({ x: 280, y: 0, z: 120, pitch: 90, roll: 0 }));
  const [joints, setJoints] = useState(/** @type {any[]} */ ([0, 0, 0, 0, 0]));
  const [gap, setGap] = useState(/** @type {any} */ (""));
  const [gripMm, setGripMm] = useState(40);
  const [saveName, setSaveName] = useState("");
  const [play, setPlay] = useState(/** @type {number | null} */ (null));   // the preview's playback start (ms)
  const [, tick] = useState(0);
  const anim = useRef(0);

  const sp = speed / 100;
  const fill = () => {
    if (!here) return;
    setPose({ x: here.x, y: here.y, z: here.z, pitch: here.pitch, roll: here.roll });
    setJoints(here.joints.slice(0, 5));
  };
  /** The goal as the form has it (the console's arm verb: goto / preview). */
  const goal = () => {
    const req = /** @type {Record<string, any>} */ ({ speed: sp });
    if (mode === "pose") {
      req.pose = { x: (num(pose.x) ?? 0) / 1000, y: (num(pose.y) ?? 0) / 1000, z: (num(pose.z) ?? 0) / 1000,
        pitch: num(pose.pitch), roll: num(pose.roll) };
      if ((num(into) ?? 0) > 0) req.pose.into = Number(into) / 1000;
    } else {
      req.joints = joints.map(num);
    }
    if (num(gap) !== null) req.gap_mm = num(gap);
    return req;
  };
  const [lastReq, setLastReq] = useState(/** @type {Record<string, any> | null} */ (null));
  const preview = (/** @type {Record<string, any>} */ req) => { setLastReq(req); arm({ do: "preview", ...req }); };

  // the preview's ghost, played once when a new one arrives (and on Replay)
  const sig = pv?.ok ? `${pv.key}|${pv.duration}|${(pv.waypoints?.[0] || []).join(",")}` : "";
  useEffect(() => { if (sig) setPlay(performance.now()); }, [sig]);
  useEffect(() => {
    if (play === null || !pv?.ok) return undefined;
    const loop = () => {
      tick((n) => n + 1);
      if ((performance.now() - play) / 1000 <= pv.duration + 0.5) anim.current = requestAnimationFrame(loop);
      else setPlay(null);
    };
    anim.current = requestAnimationFrame(loop);
    return () => cancelAnimationFrame(anim.current);
  }, [play, pv?.key, pv?.duration]);
  const ghost = play !== null && pv?.ok ? samplePath(pv, (performance.now() - play) / 1000) : null;
  const target = pv?.target ? pv.target.joints.map((/** @type {number} */ d) => (d * Math.PI) / 180) : null;
  const q = a?.joints ? a.joints.map((/** @type {number} */ d) => (d * Math.PI) / 180) : null;
  // the grippers drawn alone (Dec 14): the pick's grasp while it runs (magenta), and the selected point's fingers-down
  // aim (cyan: the fixed finger `into` short of the point along the heading, the jaw as it is now)
  /** @type {any[]} */
  const hands = [];
  const gpose = a?.tidy?.grasp_pose;
  if (gpose) hands.push({ tool: gpose.tool, o: gpose.o, a: gpose.a, hover: gpose.hover, open: gpose.opening,
    col: "#ff4dff", label: "the pick's grasp" });
  const downAim = !!sel && Number(aim.pitch) === 90;
  if (downAim) {
    const yr = (Number(aim.yaw) * Math.PI) / 180, o = [Math.cos(yr), Math.sin(yr), 0], k = (Number(into) || 0) / 1000;
    const z = sel.p[2] + (Number(aim.hover) || 0) / 1000;
    hands.push({ tool: [sel.p[0] - k * o[0], sel.p[1] - k * o[1], z], o, open: q ? q[5] : 0, col: "#00e6ff",
      label: "fixed finger", dial: true,
      hover: aim.above ? [sel.p[0] - k * o[0], sel.p[1] - k * o[1], z + 0.1] : undefined });
  }
  const trail = model && pv?.ok ? trailOf(model, pv) : null;
  const saved = Object.entries(man.saved || {});
  const nudge = (/** @type {Record<string, number>} */ d) => arm({ do: "nudge", frame, speed: sp, ...d });
  const off = !a || busy;
  /** the 3D view's handle let go: a straight nudge up to NUDGE_MAX, a planned move to the point beyond (the fingers'
   *  pitch and roll kept) */
  const jog = (/** @type {number[]} */ d) => {
    if (Math.hypot(d[0], d[1], d[2]) <= NUDGE_MAX + 1e-9) {
      arm({ do: "nudge", frame: "base", dx: d[0], dy: d[1], dz: d[2], speed: sp });
    } else if (here) {
      arm({ do: "goto", speed: sp, pose: { x: here.x / 1000 + d[0], y: here.y / 1000 + d[1], z: here.z / 1000 + d[2],
        pitch: here.pitch, roll: here.roll } });
    }
  };

  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="arm" defaultOpen=${false}>
        <ol><li>Set the speed low for a first try (20%).</li>
          <li>Give a goal (a tool pose, joint angles or a saved pose), <b>Preview</b> it: the path shows on the drawing.
            <b>Go</b> plays exactly that path.</li>
          <li>Every move is checked against the robot, the floor and the arm itself; one that isn't clear is refused
            and the reason shows here and in the Logbook.</li>
          <li>To teach a pose by hand: hold the arm, <b>Torque off</b>, put it there, <b>Hold</b>, then save it.</li></ol>
      <//>
      ${!a && html`<${ArmStart} />`}
      <${ArmWake} w=${st?.arm_wake} mission=${st?.mission} />
      ${a && !g.ok && !(st?.arm_wake?.sleeps && !st?.arm_wake?.awake) && html`<${Gate} a=${g} />`}
      ${estop && html`<${Banner} red title="The e-stop is pressed.">The arm holds where it is and refuses every move until it's released.<//>`}
      ${tidy && html`<${Banner} title="A pick or the tidy has the arm.">Hold (Torque) stops it and holds the arm where it is.<//>`}

      <h3>Speed</h3>
      <div class="row" style="gap: 8px; align-items: center">
        <input type="range" min="5" max="100" step="5" value=${speed} style="flex: 1"
          onInput=${(/** @type {any} */ e) => setSpeed(Number(e.currentTarget.value))} />
        <span class="mono" style="min-width: 3.5em">${speed}%</span></div>
      <p class="dim" style="margin: 2px 0 0">of the servos' top speed: every move from this page, picks and put-downs too (the Tidy tab's runs at 50%)</p>
      ${st?.speed?.arm != null && html`<p class=${st.speed.arm * 100 < speed ? "warn" : "dim"} style="margin: 2px 0 0"
        title="Each speed mode has an arm speed (Crawl 20%, Slow 50%, Medium 75%, Fast 100%): every arm move, tasks' too, is slowed to it">
        The speed mode (${st.speed.mode}) caps the arm at ${Math.round(st.speed.arm * 100)}%${st.speed.arm * 100 < speed ? `: moves go at ${Math.round(st.speed.arm * 100)}%, not ${speed}%` : ""}.</p>`}

      <h3>Torque</h3>
      <div class="row" style="gap: 6px">
        <button class="btn small" disabled=${!a} onClick=${() => arm({ do: "hold" })} title="Torque on, hold where it is">Hold</button>
        <button class="btn small danger" disabled=${!a || tidy} onClick=${() => {
          if (confirm("Torque off? The arm drops: hold it first (it has no brakes).")) arm({ do: "relax" });
        }}>Torque off</button></div>

      <h3>Gripper</h3>
      <div class="row" style="gap: 6px; align-items: center">
        <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", open: true, speed: sp })}>Open</button>
        <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", gap_mm: 0, speed: sp })}>Close</button>
        <span class="dim">now ${f1(here?.gap_mm)} mm</span></div>
      <div class="row" style="gap: 8px; align-items: center; margin-top: 4px">
        <input type="range" min="0" max="100" step="1" value=${gripMm} style="flex: 1"
          onInput=${(/** @type {any} */ e) => setGripMm(Number(e.currentTarget.value))} />
        <span class="mono" style="min-width: 3.5em">${gripMm} mm</span>
        <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", gap_mm: gripMm, speed: sp })}>Set</button></div>

      <h3>Dance</h3>
      <div class="row" style="gap: 6px; align-items: center">
        <button class="btn small go" disabled=${off} title="To its start pose at the speed set, then a 10 s routine: sway, reach up and snap, bow, twirl (all checked first)"
          onClick=${() => arm({ do: "dance", speed: sp })}>Dance</button>
        <span class="dim">sway, snap, bow, twirl: ~10 s</span></div>

      <h3>Go to</h3>
      <div class="seg">
        ${[["pose", "Tool pose"], ["joints", "Joints"], ["named", "Poses"]].map(([k, l]) => html`
          <button class=${`btn ${mode === k ? "on" : ""}`} onClick=${() => setMode(k)}>${l}</button>`)}
      </div>
      ${mode === "pose" && html`<div style="display: flex; flex-direction: column; gap: 4px">
        <${Field} label="x" unit="mm forward" value=${pose.x} set=${(v) => setPose({ ...pose, x: v })} />
        <${Field} label="y" unit="mm left" value=${pose.y} set=${(v) => setPose({ ...pose, y: v })} />
        <${Field} label="z" unit="mm up" value=${pose.z} set=${(v) => setPose({ ...pose, z: v })} />
        <${Field} label="pitch" unit="° (90 fingers down, 0 level)" value=${pose.pitch} set=${(v) => setPose({ ...pose, pitch: v })} />
        <${Field} label="roll" unit="° (the wrist roll's)" value=${pose.roll} set=${(v) => setPose({ ...pose, roll: v })} />
        <${Field} label="into" unit="mm into the jaw (0: the tool point itself)" value=${into} set=${(v) => setInto(num(v) ?? 0)} />
        <p class="dim" style="margin: 2px 0">The tool point is the fixed finger's inner face, 6 mm above its tip; x, y,
          z from the floor under the robot's centre. <b>into</b> puts the point that far inside the jaw instead (from
          the fixed finger toward the moving one), so the fingers come down either side of it: half the object's width
          and a little. A 5-joint arm: the heading follows from the point.</p></div>`}
      ${mode === "joints" && html`<div style="display: flex; flex-direction: column; gap: 4px">
        ${(model?.joints || ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]).slice(0, 5).map(
          (/** @type {string} */ n, /** @type {number} */ k) => html`<${Field} label=${n.replace("_", " ")} w="5em"
            unit=${model ? `° (${model.lo[k].toFixed(0)}..${model.hi[k].toFixed(0)})` : "°"} value=${joints[k]}
            set=${(v) => { const j = joints.slice(); j[k] = v; setJoints(j); }} />`)}</div>`}
      ${mode !== "named" && html`<div style="display: flex; flex-direction: column; gap: 6px; margin-top: 6px">
        <${Field} label="gripper" unit="mm (empty: as it is)" value=${gap} set=${setGap} />
        <div class="row" style="gap: 6px; flex-wrap: wrap">
          <button class="btn small" disabled=${!here} onClick=${fill} title="Fill the form from where the arm is">Use current</button>
          <button class="btn small" disabled=${off} onClick=${() => preview(goal())}>Preview</button>
          <button class="btn small go" disabled=${off} onClick=${() => arm({ do: "goto", ...goal() })}>Go</button>
        </div></div>`}
      ${mode === "named" && html`<div style="display: flex; flex-direction: column; gap: 6px">
        ${[...NAMED.map(([n, l]) => [n, l, false]), ...saved.map(([n]) => [n, n, true])].map(([n, l, mine]) => html`
          <div class="row" style="gap: 6px; align-items: center">
            <span style="flex: 1">${l}${mine ? "" : html` <span class="dim">(the arm's)</span>`}</span>
            <button class="btn small" disabled=${off} onClick=${() => preview({ name: n, speed: sp })}>Preview</button>
            <button class="btn small go" disabled=${off} onClick=${() => arm({ do: "goto", name: n, speed: sp })}>Go</button>
            ${mine && html`<button class="btn small danger" onClick=${() => { if (confirm(`Forget the pose '${n}'?`)) arm({ do: "delete_pose", name: n }); }}>✕</button>`}
            ${!mine && ["stow", "high", "predrop", "drop"].includes(n) && html`<button class="btn small" disabled=${!a}
              title=${`Make where the arm is now the arm's ${l} (this robot's, over the CAD's)`}
              onClick=${() => { if (confirm(`Teach ${l}: where the arm is now?`)) arm({ do: "teach_pose", name: n }); }}>Teach</button>`}
          </div>`)}
        <div class="row" style="gap: 6px; margin-top: 4px">
          <input type="text" placeholder="name" style="flex: 1" value=${saveName} maxlength="40"
            onInput=${(/** @type {any} */ e) => setSaveName(e.currentTarget.value)} />
          <button class="btn small" disabled=${!a || !saveName.trim()} title="Save where the arm is now"
            onClick=${() => { arm({ do: "save_pose", name: saveName.trim() }); setSaveName(""); }}>Save current</button>
        </div></div>`}

      <h3>Nudge the tool</h3>
      <div class="seg">
        <button class=${`btn ${frame === "base" ? "on" : ""}`} onClick=${() => setFrame("base")} title="x forward, y left, z up">Robot axes</button>
        <button class=${`btn ${frame === "tool" ? "on" : ""}`} onClick=${() => setFrame("tool")} title="x along the fingers, z across the opening">Tool axes</button>
      </div>
      <div style="display: grid; grid-template-columns: 4em 1fr 1fr; gap: 4px; align-items: center">
        ${[["x", "dx"], ["y", "dy"], ["z", "dz"]].map(([l, k]) => html`<span class="k">${l}</span>
          <button class="btn small" disabled=${off} onClick=${() => nudge({ [k]: -nstep / 1000 })}>− ${nstep}</button>
          <button class="btn small" disabled=${off} onClick=${() => nudge({ [k]: nstep / 1000 })}>+ ${nstep}</button>`)}
        ${[["pitch", "dpitch"], ["roll", "droll"]].map(([l, k]) => html`<span class="k">${l}</span>
          <button class="btn small" disabled=${off} onClick=${() => nudge({ [k]: -astep })}>− ${astep}°</button>
          <button class="btn small" disabled=${off} onClick=${() => nudge({ [k]: astep })}>+ ${astep}°</button>`)}
        <span class="k">step</span>
        <select value=${nstep} onChange=${(/** @type {any} */ e) => setNstep(Number(e.currentTarget.value))}>
          ${[1, 5, 10, 20, 50].map((x) => html`<option value=${x}>${x} mm</option>`)}</select>
        <select value=${astep} onChange=${(/** @type {any} */ e) => setAstep(Number(e.currentTarget.value))}>
          ${[2, 5, 10, 20, 45].map((x) => html`<option value=${x}>${x}°</option>`)}</select>
      </div>


      <h3>One joint at a time</h3>
      ${a?.names && a?.joints ? html`<div class="kv">
        ${a.names.map((/** @type {string} */ n, /** @type {number} */ k) => html`<span class="k">${n.replace("_", " ")}</span>
          <span class="row" style="gap: 4px">
            <button class="btn small" disabled=${busy} onClick=${() => arm({ do: "jog", joint: n, deg: -step, speed: sp })}>−</button>
            <span class="mono" style="min-width: 4.5em; text-align: center">${a.joints[k].toFixed(1)}°</span>
            <button class="btn small" disabled=${busy} onClick=${() => arm({ do: "jog", joint: n, deg: step, speed: sp })}>+</button>
          </span>`)}
        <span class="k">step</span>
        <select value=${step} onChange=${(/** @type {any} */ e) => setStep(Number(e.currentTarget.value))}>
          ${[1, 5, 15].map((x) => html`<option value=${x}>${x}°</option>`)}</select>
      </div>` : html`<p class="dim">No arm state.</p>`}

    </div>

    <div class="main armmain">
        <div class="card armview">
          <h2 style="display: flex; gap: 6px; align-items: center; flex-wrap: wrap">Arm
            ${a && html`<span class=${a.torque ? "badge green" : "badge"}>${a.torque ? "torque on" : "limp"}</span>`}
            ${a?.out && html`<span class="badge orange" title="The base is capped at 1 m/s">out</span>`}
            ${a && a.ok === false && html`<span class="badge red">servo fault</span>`}
            ${estop && html`<span class="badge red">e-stop</span>`}
            ${pv && html`<span class=${pv.ok ? "badge green" : "badge red"} style="margin-left: 8px">${pv.ok ? "clear path" : "refused"}</span>
              <span style="font-size: 13px; font-weight: normal">${pv.label}${pv.ok ? ` · ${pv.duration} s` : `: ${pv.why}`}</span>
              ${pv.ok && html`<button class="btn small" onClick=${() => setPlay(performance.now())}>Replay</button>`}
              ${pv.ok && lastReq && html`<button class="btn small go" disabled=${off} title="Play the path shown"
                onClick=${() => arm({ do: "goto", ...lastReq, speed: sp })}>Go</button>`}`}
            <span class="row" style="gap: 12px; align-items: center; margin-left: auto; font-size: 13px; font-weight: normal">
              <label class="row" style="gap: 4px"><input type="checkbox" checked=${live}
                onChange=${(/** @type {any} */ e) => setLive(e.currentTarget.checked)} />What the depth camera sees</label>
              <label class="row" style="gap: 4px"><input type="checkbox" checked=${showFloor} disabled=${!live}
                onChange=${(/** @type {any} */ e) => setShowFloor(e.currentTarget.checked)} />the floor</label>
              <label class="row" style="gap: 4px"><input type="checkbox" checked=${surface} disabled=${!live}
                onChange=${(/** @type {any} */ e) => setSurface(e.currentTarget.checked)} />as a surface</label>
              <label class="row" style="gap: 4px" title=${model?.reach
                ? "Blue: a small thing on the floor here can be picked without driving AND the depth camera sees it. Dashed: the arm reaches but the camera doesn't see (omni_arm reach_map.py, a 3 cm cube from the stowed arm)"
                : "No reach map for this arm's config (run omni_arm reach_map.py after the config changes)"}>
                <input type="checkbox" checked=${showReach} disabled=${!model?.reach}
                onChange=${(/** @type {any} */ e) => setShowReach(e.currentTarget.checked)} />reach</label>
              ${live && html`<span class="dim">${scene ? `${scene.n_valid} points` : "waiting for the scene..."}</span>`}
              ${sel && html`<button class="btn small" onClick=${() => select(null)}>Clear the point</button>`}
            </span></h2>
          ${model ? html`<div class="stage"><div style="position: absolute; inset: 0"><${ArmView} model=${model} q=${q} ghost=${ghost} target=${target}
              bad=${pv && !pv.ok} trail=${trail}
              height="100%" scene=${live ? scene : null} floor=${showFloor} surface=${surface}
              marker=${sel ? sel.p : null} onJog=${off || !a?.torque ? null : jog}
              onMarker=${sel ? (/** @type {number[]} */ p) => setSel({ ...sel, p }) : null}
              onPick=${(/** @type {number[]} */ p, /** @type {number} */ i) => select(selectionAt(scene, p, i, "3d"))}
              hands=${hands} yaw=${downAim ? Number(aim.yaw) : null} reach=${showReach && !!model?.reach}
              onYaw=${downAim ? (/** @type {number} */ d) => setAim({ ...aim, yaw: d }) : null} /></div>
              ${refusal.msg && html`<div role="alert" onClick=${refusal.dismiss} title="Click to close"
                style="position: absolute; top: 10px; left: 50%; transform: translateX(-50%); max-width: 80%;
                  background: var(--red, #e5484d); color: #fff; padding: 8px 14px; border-radius: 6px; cursor: pointer;
                  box-shadow: 0 2px 10px rgba(0,0,0,.4); font-size: 14px; z-index: 5">
                <b>The arm didn't move.</b> ${refusal.msg}</div>`}</div>`
            : html`<p class="dim">${a ? "Waiting for the arm's model..." : "No arm."}</p>`}
        </div>
        <div class="armside">
          <div class="card">
            <h2>Camera</h2>
            <${ArmCamera} v=${v} scene=${scene} sel=${sel} select=${select} />
          </div>
          <div class="card">
            <h2>The point</h2>
            <${ArmSelection} a=${a} scene=${scene} sel=${sel} off=${off} preview=${preview} speed=${sp}
              into=${into} setInto=${setInto} setSel=${setSel} aim=${aim} setAim=${setAim} />
          </div>
          <div class="card">
            <${ArmObjects} a=${a} scene=${scene} off=${off} select=${select} sel=${sel} speed=${sp} />
          </div>
        </div>
    </div>
  </div>`;
}
