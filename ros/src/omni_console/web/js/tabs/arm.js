// @ts-check
/* Arm (the payload workspace on the arm robot): the SO-101 moved by hand from the computer. omni_arm's arm_node does
   every bit of the moving and refuses what isn't clear (the Logbook and this page say why): a goal as a tool pose
   (point, pitch, roll), joint angles or a named / saved pose is planned clear of the robot, the floor and the arm
   itself (always: there is no switch), shown as a path, then played; nudges move the tool in straight lines; the
   gripper opens to a gap; a pose put there by hand (torque off) can be saved. Nothing here works while the tidy runs:
   it owns the arm. ArmPad is the short version Drive shows beside the base. */
import { html, useEffect, useRef, useState } from "../../vendor/htm-preact-standalone.mjs";
import { ArmView, samplePath, trailOf } from "../armview.js";
import { useGate } from "../features.js";
import { act, useStore } from "../ros.js";
import { saveStepArgs, startStep, stepArgs } from "../system.js";
import { Banner, Gate, HelpBox } from "../ui.js";
import { streamUrl } from "./vision.js";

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

/** @param {object} args */
const arm = (args) => act("arm", args);

/** The poses and the gripper (greyed while the robot refuses arm moves: arm feature unavailable). Hold is never.
 *  @param {{a: any, busy: boolean}} p */
export function ArmPad({ a, busy }) {
  const g = useGate("arm");
  const off = !a || busy || !g.ok;
  return html`<div class="row" style="flex-wrap: wrap; gap: 6px">
    ${POSES.map(([n, label]) => html`<button class="btn small" disabled=${off} onClick=${() => arm({ do: "pose", name: n })}>${label}</button>`)}
    <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", gap_mm: 70 })}>Open</button>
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
  const host = location.hostname || "localhost";
  const wrist = v?.video_port && (v?.images || []).includes(WRIST);

  const [speed, setSpeed] = useKept("arm.speed", 20);              // % of the servos' no-load speed
  const [mode, setMode] = useKept("arm.goal_mode", "pose");        // pose | joints | named
  const [step, setStep] = useKept("arm.jog_step", 5);
  const [nstep, setNstep] = useKept("arm.nudge_mm", 10);
  const [astep, setAstep] = useKept("arm.nudge_deg", 10);
  const [frame, setFrame] = useKept("arm.nudge_frame", "base");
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
  const trail = model && pv?.ok ? trailOf(model, pv) : null;
  const saved = Object.entries(man.saved || {});
  const nudge = (/** @type {Record<string, number>} */ d) => arm({ do: "nudge", frame, speed: sp, ...d });
  const off = !a || busy;

  return html`<div class="cols">
    <div class="side">
      <${HelpBox} tab="arm">
        <ol><li>Set the speed low for a first try (20%).</li>
          <li>Give a goal (a tool pose, joint angles or a saved pose), <b>Preview</b> it: the path shows on the drawing.
            <b>Go</b> plays exactly that path.</li>
          <li>Every move is checked against the robot, the floor and the arm itself; one that isn't clear is refused
            and the reason shows here and in the Logbook.</li>
          <li>To teach a pose by hand: hold the arm, <b>Torque off</b>, put it there, <b>Hold</b>, then save it.</li></ol>
      <//>
      ${!a && html`<${ArmStart} />`}
      ${a && !g.ok && html`<${Gate} a=${g} />`}
      ${estop && html`<${Banner} red title="The e-stop is pressed.">The arm holds where it is and refuses every move until it's released.<//>`}
      ${tidy && html`<${Banner} title="The tidy has the arm.">Stop the tidy (Home › Tidy) to move it by hand.<//>`}

      <h3>Speed</h3>
      <div class="row" style="gap: 8px; align-items: center">
        <input type="range" min="5" max="100" step="5" value=${speed} style="flex: 1"
          onInput=${(/** @type {any} */ e) => setSpeed(Number(e.currentTarget.value))} />
        <span class="mono" style="min-width: 3.5em">${speed}%</span></div>
      <p class="dim" style="margin: 2px 0 0">of the servos' top speed; the tidy uses 50%</p>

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
        <p class="dim" style="margin: 2px 0">The tool point is the fixed finger's inner face, 6 mm above its tip; x, y,
          z from the floor under the robot's centre. A 5-joint arm: the heading follows from the point.</p></div>`}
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
        ${[...POSES.map(([n, l]) => [n, l, false]), ...saved.map(([n]) => [n, n, true])].map(([n, l, mine]) => html`
          <div class="row" style="gap: 6px; align-items: center">
            <span style="flex: 1">${l}${mine ? "" : html` <span class="dim">(the arm's)</span>`}</span>
            <button class="btn small" disabled=${off} onClick=${() => preview({ name: n, speed: sp })}>Preview</button>
            <button class="btn small go" disabled=${off} onClick=${() => arm({ do: "goto", name: n, speed: sp })}>Go</button>
            ${mine && html`<button class="btn small danger" onClick=${() => { if (confirm(`Forget the pose '${n}'?`)) arm({ do: "delete_pose", name: n }); }}>✕</button>`}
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

      <h3>Gripper</h3>
      <div class="row" style="gap: 8px; align-items: center">
        <input type="range" min="0" max="85" step="1" value=${gripMm} style="flex: 1"
          onInput=${(/** @type {any} */ e) => setGripMm(Number(e.currentTarget.value))} />
        <span class="mono" style="min-width: 3.5em">${gripMm} mm</span>
        <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", gap_mm: gripMm, speed: sp })}>Set</button></div>
      <div class="row" style="gap: 6px; margin-top: 4px">
        <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", gap_mm: 70, speed: sp })}>Open</button>
        <button class="btn small" disabled=${off} onClick=${() => arm({ do: "gripper", gap_mm: 0, speed: sp })}>Close</button>
        <span class="dim">now ${f1(here?.gap_mm)} mm</span></div>

      <h3>One joint at a time</h3>
      ${a?.names && a?.joints ? html`<div class="kv">
        ${a.names.map((/** @type {string} */ n, /** @type {number} */ k) => html`<span class="k">${n.replace("_", " ")}</span>
          <span class="row" style="gap: 4px">
            <button class="btn small" disabled=${busy} onClick=${() => arm({ do: "jog", joint: n, deg: -step })}>−</button>
            <span class="mono" style="min-width: 4.5em; text-align: center">${a.joints[k].toFixed(1)}°</span>
            <button class="btn small" disabled=${busy} onClick=${() => arm({ do: "jog", joint: n, deg: step })}>+</button>
          </span>`)}
        <span class="k">step</span>
        <select value=${step} onChange=${(/** @type {any} */ e) => setStep(Number(e.currentTarget.value))}>
          ${[1, 5, 15].map((x) => html`<option value=${x}>${x}°</option>`)}</select>
      </div>` : html`<p class="dim">No arm state.</p>`}

      <h3>Torque</h3>
      <div class="row" style="gap: 6px">
        <button class="btn small" disabled=${!a} onClick=${() => arm({ do: "hold" })} title="Torque on, hold where it is">Hold</button>
        <button class="btn small danger" disabled=${!a || tidy} onClick=${() => {
          if (confirm("Torque off? The arm drops: hold it first (it has no brakes).")) arm({ do: "relax" });
        }}>Torque off</button></div>
    </div>

    <div class="main full">
      <div class="card">
        <h2>Arm ${a && html`<span class=${a.torque ? "badge green" : "badge"} style="margin-left: 6px">${a.torque ? "torque on" : "limp"}</span>`}
          ${a?.out && html`<span class="badge orange" style="margin-left: 4px" title="The base is capped at 1 m/s">out</span>`}
          ${a && a.ok === false && html`<span class="badge red" style="margin-left: 4px">servo fault</span>`}
          ${estop && html`<span class="badge red" style="margin-left: 4px">e-stop</span>`}</h2>
        ${model ? html`<${ArmView} model=${model} q=${q} ghost=${ghost} target=${target} bad=${pv && !pv.ok} trail=${trail} />`
          : html`<p class="dim">${a ? "Waiting for the arm's model..." : "No arm."}</p>`}
        ${pv && html`<div class="row" style="gap: 8px; margin-top: 6px; align-items: center; flex-wrap: wrap">
          <span class=${pv.ok ? "badge green" : "badge red"}>${pv.ok ? "clear path" : "refused"}</span>
          <span>${pv.label}${pv.ok ? ` · ${pv.how} · ${pv.duration} s at the speed asked` : `: ${pv.why}`}</span>
          ${pv.ok && pv.why && html`<span class="dim">${pv.why}</span>`}
          ${pv.ok && html`<button class="btn small" onClick=${() => setPlay(performance.now())}>Replay</button>`}
          ${pv.ok && lastReq && html`<button class="btn small go" disabled=${off} title="Play the path shown"
            onClick=${() => arm({ do: "goto", ...lastReq, speed: sp })}>Go</button>`}
        </div>`}
        ${here && html`<div class="kv" style="margin-top: 8px">
          <span class="k">tool</span><span class="mono">x ${f1(here.x)}  y ${f1(here.y)}  z ${f1(here.z)} mm   pitch ${f1(here.pitch)}°  roll ${f1(here.roll)}°</span>
          <span class="k">gripper</span><span class="mono">${f1(here.gap_mm)} mm</span>
          <span class="k" title="The closest two of the arm's own links come (capsules, which are fatter than the links; down to -8 mm is allowed)">self clearance</span>
          <span class="mono">${f1(here.self_mm)} mm (${here.self_pair})${here.clear ? "" : `  touching the ${here.hits}`}</span>
        </div>`}
      </div>
      <div class="card">
        <h2>Servos</h2>
        ${a?.joints ? html`<div class="kv">
          ${a.names.map((/** @type {string} */ n, /** @type {number} */ k) => html`<span class="k">${n.replace("_", " ")}</span>
            <span class="mono">${a.joints[k].toFixed(1)}°  load ${Math.round(a.loads[k] * 100)}%  ${a.temps[k]} °C${
              a.external && k < 5 ? `  push ${a.external[k] >= 0 ? "+" : ""}${a.external[k].toFixed(2)} N m` : ""}${
              a.strained?.[k] ? "  STRAINED" : ""}</span>`)}
          <span class="k">supply</span><span class="mono">${a.volts} V</span>
          ${a.force && html`<span class="k" title="The outside torques as one force at the fingertip (design.md 4.5)">outside force</span>
            <span class="mono">${Math.hypot(...a.force).toFixed(1)} N (${a.force.map((/** @type {number} */ f) => f.toFixed(1)).join(", ")})</span>`}
          ${a.load_model && html`<span class="k">load model</span><span>${a.load_model}${a.reflexes ? `, ${a.reflexes} reflexes${a.reflex ? ` (last: ${a.reflex})` : ""}` : ""}</span>`}
          <span class="k">moved by</span><span>${a.source}</span>
        </div>` : html`<p class="dim">No arm state.</p>`}
      </div>
      <div class="card" style="max-width: 680px">
        <h2>Wrist camera</h2>
        ${wrist ? html`<img style="width: 100%; border-radius: 6px; background: var(--map-bg)" alt="wrist camera"
            src=${streamUrl(host, v.video_port, WRIST)} />`
          : html`<p class="dim">No wrist camera picture (${v?.video_port ? "no /arm_cam/image_raw" : "web_video_server isn't running"}).</p>`}
      </div>
    </div>
  </div>`;
}
