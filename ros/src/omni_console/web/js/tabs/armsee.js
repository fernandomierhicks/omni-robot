// @ts-check
/* The Arm page's eyes (Dec 7): what the arm sees and what it does with it.
   - The scene (omni_arm arm_view.py, asked once a second while Live is on): the depth camera's points in the 3D view,
     the last find's objects as boxes. A click on a point (in the 3D view or the camera picture) selects it.
   - The camera picture: arm_node's annotated view (the floor it found tinted green, the objects boxed with their ids,
     the task's target in magenta, the tool point and a line to the target), the depth coloured by height, the D435's
     plain colour, or the wrist camera's. A click on it selects the point under it (or the object whose box it is in).
   - The objects: find, then for one object Pick and hold (grasp, lift, hold it there) or Pick into the bin; holding,
     Into the bin or Put it down (ahead, or at the selected point).
   - The selected point: the gripper over it (a hover height, previewed on the drawing first), pick the object it is on,
     put what the arm holds down there.
   Every move is still arm_node's to plan and refuse; this page only says what to do. */
import { html, useEffect, useState } from "../../vendor/htm-preact-standalone.mjs";
import { decodeScene, objectAt, pointAtPixel } from "../armview.js";
import { act, command } from "../ros.js";
import { streamUrl } from "./vision.js";

/** @param {object} args */
const arm = (args) => act("arm", args);
const COLORS = ["", "red", "orange", "yellow", "green", "blue", "purple", "pink", "white", "grey", "black"];
const SHAPES = ["any", "round", "square", "long"];
const mm = (/** @type {number} */ v) => (1000 * v).toFixed(0);
const smm = (/** @type {number} */ v) => `${v >= 0 ? "+" : ""}${(1000 * v).toFixed(0)}`;

/** The scene, asked of the arm once a second while on (the console keeps the last for 2 s). @param {boolean} on */
export function useScene(on) {
  const [scene, setScene] = useState(/** @type {any} */ (null));
  useEffect(() => {
    if (!on) return undefined;
    let stop = false, timer = 0, last = -1;
    const ask = async () => {
      const r = await command("arm", { do: "scene" });
      if (stop) return;
      if (r.ok && r.data && r.data.t !== last) {
        last = r.data.t;
        try { setScene(decodeScene(r.data)); } catch (e) { console.warn("scene", e); }
      }
      timer = window.setTimeout(ask, r.ok ? 1000 : 500);
    };
    ask();
    return () => { stop = true; clearTimeout(timer); };
  }, [on]);
  return scene;
}

/** A selection from a scene point: where, on which object, floor or not.
 *  @param {any} sc @param {number[]} p @param {number} i @param {string} src */
export function selectionAt(sc, p, i, src) {
  const o = objectAt(sc, p);
  return { p, obj: o ? o.id : null, floor: i >= 0 && (sc.flags[i] & 2) > 0, src };
}

/** The objects of the last find and what the arm holds; every move at the page's speed (a fraction of the servos'
 *  no-load speed), and what the arm says it is doing as it goes. @param {{a: any, scene: any, off: boolean,
 *  select: (s: any) => void, sel: any, speed: number}} p */
export function ArmObjects({ a, scene, off, select, sel, speed }) {
  const [color, setColor] = useState("");
  const [shape, setShape] = useState("any");
  const f = a?.found;
  const task = a?.tidy;
  const held = task?.held && !a?.tidy_on ? task.held : null;
  const cands = (f?.candidates || []).filter((/** @type {any} */ c) => c.status !== "picked" && c.status !== "gone");
  const inScene = (/** @type {number} */ id) => (scene?.objects || []).find((/** @type {any} */ o) => o.id === id);
  const pick = (/** @type {number} */ id, /** @type {string} */ then) => arm({ do: "pick", id, then, speed });
  const said = (a?.events || []).slice(-7);
  return html`
    <h3>Objects</h3>
    <div class="row" style="gap: 6px; flex-wrap: wrap; align-items: center">
      <select value=${color} onChange=${(/** @type {any} */ e) => setColor(e.currentTarget.value)} title="colour">
        ${COLORS.map((c) => html`<option value=${c}>${c || "any colour"}</option>`)}</select>
      <select value=${shape} onChange=${(/** @type {any} */ e) => setShape(e.currentTarget.value)} title="shape">
        ${SHAPES.map((s) => html`<option value=${s}>${s === "any" ? "any shape" : s}</option>`)}</select>
      <button class="btn small go" disabled=${!a} title="The depth camera looks for things on the floor in reach"
        onClick=${() => arm({ do: "find", color: color || null, shape })}>Find</button>
    </div>
    ${f?.error && html`<p class="dim" style="margin: 4px 0">${f.error}</p>`}
    ${f && !f.error && !cands.length && html`<p class="dim" style="margin: 4px 0">Nothing found${f.hint ? `: ${f.hint}` : ""}.</p>`}
    ${f?.hint && cands.length ? html`<p class="dim" style="margin: 4px 0">${f.hint}</p>` : ""}
    <div style="display: flex; flex-direction: column; gap: 4px; margin-top: 4px">
      ${cands.map((/** @type {any} */ c) => {
        const o = inScene(c.id);
        const on = sel && sel.obj === c.id;
        return html`<div class="row" style=${`gap: 6px; align-items: center; padding: 2px 4px; border-radius: 4px;
            ${on ? "background: var(--map-bg)" : ""}`}>
          <a href="#" style="flex: 1" title="Select it"
            onClick=${(/** @type {any} */ e) => { e.preventDefault(); if (o) select({ p: [o.x, o.y, o.size_mm[2] / 1000], obj: c.id, floor: false, src: "list" }); }}>
            <b>${c.id}</b> ${c.color || ""} ${c.shape || ""} <span class="dim">${c.size_mm?.join(" × ")} mm${
              o ? ` · ${mm(o.x)}, ${smm(o.y)}` : ""}</span></a>
          <button class="btn small go" disabled=${off || !!task?.held} title="Grasp it, lift it, hold it there"
            onClick=${() => pick(c.id, "hold")}>Pick + hold</button>
          <button class="btn small" disabled=${off || !!task?.held} title="Grasp it, lift it, into the bin (behind the arm)"
            onClick=${() => { if (confirm(`Pick object ${c.id} and drop it in the bin (the arm swings behind)?`)) pick(c.id, "bin"); }}>Pick + bin</button>
        </div>`;
      })}
    </div>
    ${task && (a?.tidy_on || task.state !== "DONE") ? html`<p style="margin: 6px 0 2px"><span class="badge orange">${
        (task.mode || "task")} ${String(task.state || "").toLowerCase().replace("_", " ")}</span>${
        task.target ? ` object ${task.target.id}` : ""}
        ${a?.tidy_on && html` <button class="btn small danger" title="Stop the task and hold the arm where it is (it keeps what it holds)"
          onClick=${() => arm({ do: "hold" })}>Hold here</button>`}</p>` : ""}
    ${held && html`<div style="margin-top: 6px">
      <p style="margin: 2px 0"><span class="badge green">holding object ${held.id}</span></p>
      <div class="row" style="gap: 6px; flex-wrap: wrap">
        <button class="btn small" title="Put it down at the arm's sweet spot ahead" onClick=${() => arm({ do: "put_down", speed })}>Put down ahead</button>
        <button class="btn small" disabled=${!sel} title="Put it down at the point selected (3D view or picture)"
          onClick=${() => arm({ do: "put_down", x: sel.p[0], y: sel.p[1], speed })}>Put down at the point</button>
        <button class="btn small danger" title="Into the bin: the arm swings behind it"
          onClick=${() => { if (confirm("Into the bin? The arm swings behind itself: is it clear there?")) arm({ do: "bin", speed }); }}>Into the bin</button>
      </div></div>`}
    ${said.length ? html`<h3 style="margin-top: 8px">What the arm is doing <span class="dim">(${Math.round(100 * speed)}% speed)</span></h3>
      <ol class="mono" style="margin: 2px 0; padding-left: 1.4em; font-size: 12px; line-height: 1.45">
        ${said.map((/** @type {any} */ e, /** @type {number} */ k) => html`<li value=${e.n} style=${k === said.length - 1 ? "" : "opacity: 0.6"}>${
          String(e.text).replace(/^tidy: /, "")}</li>`)}</ol>` : ""}`;
}

/** The selected point and what to do with it. @param {{a: any, scene: any, sel: any, off: boolean,
 *  preview: (req: any) => void, speed: number}} p */
export function ArmSelection({ a, scene, sel, off, preview, speed }) {
  const [hover, setHover] = useState(20);
  const [pitch, setPitch] = useState(90);
  if (!sel) {
    return html`<p class="dim" style="margin: 4px 0">Click a point in the 3D view or the camera picture to select it.</p>`;
  }
  const o = sel.obj !== null ? (scene?.objects || []).find((/** @type {any} */ x) => x.id === sel.obj) : null;
  const held = a?.tidy?.held && !a?.tidy_on;
  const [x, y, z] = sel.p;
  const req = () => ({ pose: { x, y, z: z + hover / 1000, pitch, roll: 0 }, speed });
  return html`<div style="display: flex; flex-direction: column; gap: 6px">
    <div><b>${o ? `Object ${o.id}` : sel.floor ? "The floor" : "A point"}</b>
      <span class="mono"> x ${mm(x)} · y ${smm(y)} · z ${mm(z)} mm</span>
      ${o && html`<span class="dim"> · ${o.color || ""} ${o.shape || ""} ${o.size_mm.join(" × ")} mm</span>`}</div>
    ${o && html`<div class="row" style="gap: 6px">
      <button class="btn small go" disabled=${off || !!a?.tidy?.held} onClick=${() => arm({ do: "pick", id: o.id, then: "hold" })}>Pick + hold</button>
      <button class="btn small" disabled=${off || !!a?.tidy?.held}
        onClick=${() => { if (confirm(`Pick object ${o.id} into the bin (the arm swings behind)?`)) arm({ do: "pick", id: o.id, then: "bin" }); }}>Pick + bin</button></div>`}
    <div class="row" style="gap: 6px; align-items: center; flex-wrap: wrap">
      <span>Gripper to it,</span>
      <input type="number" style="width: 4.5em" value=${hover} step="5"
        onInput=${(/** @type {any} */ e) => setHover(Number(e.currentTarget.value) || 0)} />
      <span class="dim">mm over it, pitch</span>
      <input type="number" style="width: 4em" value=${pitch} step="15"
        onInput=${(/** @type {any} */ e) => setPitch(Number(e.currentTarget.value) || 0)} />
      <span class="dim">°</span>
      <button class="btn small" disabled=${off} title="Plan it and show the path on the drawing" onClick=${() => preview(req())}>Preview</button>
      <button class="btn small go" disabled=${off} onClick=${() => arm({ do: "goto", ...req() })}>Go</button>
    </div>
    <p class="dim" style="margin: 0">The tool point (the fixed finger's inner face, 6 mm above its tip) goes over the
      point; pitch 90 is fingers down. The planner keeps the arm off the floor and the robot, not off the objects:
      leave a hover.</p>
    ${held && html`<div><button class="btn small" disabled=${off && !held}
      onClick=${() => arm({ do: "put_down", x, y })}>Put what it holds down here</button></div>`}
  </div>`;
}

const SOURCES = [["view", "Vision"], ["depth", "Depth"], ["rgb", "Colour"], ["wrist", "Wrist"]];
const RGB = "/d435/color/image_raw", VIEW = "/arm/view_image", WRIST = "/arm_cam/image_raw";

/** The camera picture: annotated or plain; a click selects the point under it.
 *  @param {{v: any, scene: any, sel: any, select: (s: any) => void}} p */
export function ArmCamera({ v, scene, sel, select }) {
  const [src, setSrc] = useState(() => localStorage.getItem("arm.cam") || "view");
  const host = location.hostname || "localhost";
  const images = /** @type {string[]} */ (v?.images || []);
  useEffect(() => {                                       // the annotated view: a keep-alive while it is shown
    if (src !== "view" && src !== "depth") return undefined;
    const ask = () => command("arm", { do: "view", mode: src === "depth" ? "depth" : "color", ttl: 10 });
    ask();
    const t = window.setInterval(ask, 5000);
    return () => clearInterval(t);
  }, [src]);
  const topic = src === "rgb" ? RGB : src === "wrist" ? WRIST : VIEW;
  const choose = (/** @type {string} */ k) => { setSrc(k); try { localStorage.setItem("arm.cam", k); } catch { /* */ } };
  const click = (/** @type {any} */ e) => {
    if (!scene || src === "wrist") return;
    const r = e.currentTarget.getBoundingClientRect();
    const u = ((e.clientX - r.left) / r.width) * scene.w, vv = ((e.clientY - r.top) / r.height) * scene.h;
    const box = (scene.objects || []).find((/** @type {any} */ o) => o.px && u >= o.px[0] - 3 && u <= o.px[2] + 3
      && vv >= o.px[1] - 3 && vv <= o.px[3] + 3);
    const i = pointAtPixel(scene, u, vv);
    if (i >= 0) {
      const p = [scene.pts[3 * i], scene.pts[3 * i + 1], scene.pts[3 * i + 2]];
      const s = selectionAt(scene, p, i, "image");
      select(box && s.obj === null ? { ...s, obj: box.id } : s);
    } else if (box) {
      select({ p: [box.x, box.y, box.size_mm[2] / 1000], obj: box.id, floor: false, src: "image" });
    }
  };
  // where the selected point is in this picture (the scene's camera; the plain colour is registered to it)
  let mark = null;
  if (sel && scene?.T_base_cam && src !== "wrist") {
    const T = scene.T_base_cam, d = [sel.p[0] - T[0][3], sel.p[1] - T[1][3], sel.p[2] - T[2][3]];
    const pc = [0, 1, 2].map((k) => T[0][k] * d[0] + T[1][k] * d[1] + T[2][k] * d[2]);
    if (pc[2] > 0.02) {
      const [fx, fy, cx, cy] = scene.K;
      mark = [(fx * pc[0] / pc[2] + cx) / scene.w, (fy * pc[1] / pc[2] + cy) / scene.h];
    }
  }
  const have = src === "wrist" ? images.includes(WRIST) : src === "rgb" ? images.includes(RGB) : true;
  return html`<div>
    <div class="seg" style="margin-bottom: 6px">
      ${SOURCES.map(([k, l]) => html`<button class=${`btn ${src === k ? "on" : ""}`} onClick=${() => choose(k)}>${l}</button>`)}
    </div>
    ${!v?.video_port ? html`<p class="dim">No camera pictures: web_video_server isn't running.</p>`
      : !have ? html`<p class="dim">No ${src === "wrist" ? "wrist camera (" + WRIST + ")" : RGB} on this robot.</p>`
      : html`<div style="position: relative; line-height: 0">
          <img style="width: 100%; border-radius: 6px; background: var(--map-bg); cursor: crosshair" alt="camera"
            src=${streamUrl(host, v.video_port, topic, "")} onClick=${click} />
          ${mark && html`<div style=${`position: absolute; left: ${100 * mark[0]}%; top: ${100 * mark[1]}%;
              width: 16px; height: 16px; margin: -8px 0 0 -8px; border: 2px solid #00e6ff; border-radius: 50%;
              pointer-events: none`}></div>`}</div>`}
    <p class="dim" style="margin: 4px 0 0">${src === "view" ? "Green: the floor found; yellow boxes: the objects found (ids); magenta: the task's target; cyan: the tool point."
      : src === "depth" ? "The depth coloured by height over the floor (floor grey-blue, up to 15 cm blue to red; black: no depth)."
      : src === "rgb" ? "The D435's colour, registered to its depth." : "The wrist camera."}
      ${src !== "wrist" ? " Click to select a point." : ""}</p>
  </div>`;
}
