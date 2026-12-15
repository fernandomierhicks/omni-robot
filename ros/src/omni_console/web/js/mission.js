// @ts-check
/* The mission panel (Dec 14, Fernando: "some sort of progress bar or verbose notice of what the robot is doing now, and
   what it will do in the future ... more verbose or easier to follow than the console logs"; the mockup's Main
   artboard, https://claude.ai/artifact/247An4DW8uScdLydPSyrSf). The band's mission strip, large, at the top of a
   mission's page: its steps with what each found, the loop back, the current step's own steps (the arm's states), Now
   and Up next in words, and what happened (the robot's feed, newest first). Everything comes from the status's
   `strip` (omni_console/progress.py) and the arm's tidy status; the page only arranges it.
   The colours are the strip's: green done, blue now, orange a retry, red failed, grey still to come. */
import { html, useState } from "../vendor/htm-preact-standalone.mjs";
import { act, useStore } from "./ros.js";

/** The feed rides on the status only when it changes (and once a second): the last one sent, kept here. */
let kept = { v: -1, feed: /** @type {any[]} */ ([]) };

/** Each step's icon (24 px viewBox, stroked). */
const ICON = /** @type {Record<string, string>} */ ({
  search: "M10 4a6 6 0 1 0 0 12a6 6 0 1 0 0-12zM15 15l5 5", find: "M10 4a6 6 0 1 0 0 12a6 6 0 1 0 0-12zM15 15l5 5",
  drive: "M4 12h14M13 6l6 6-6 6", go: "M4 12h14M13 6l6 6-6 6", approach: "M4 12h14M13 6l6 6-6 6",
  look: "M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12zM12 9a3 3 0 1 0 0 6a3 3 0 1 0 0-6z",
  pick: "M8 3v7l-3 5M16 3v7l3 5M8 10h8", bin: "M4 8h16l-2 12H6L4 8zM9 8V5h6v3",
  place: "M12 3v10M8 9l4 4 4-4M6 17h12v4H6z", carry: "M4 9h16v11H4zM9 9V5h6v4",
  say: "M4 5h16v11H9l-5 4z", wait: "M8 5l11 7-11 7z", explore: "M12 3l3 7 7 2-7 2-3 7-3-7-7-2 7-2z",
  home: "M3 11l9-7 9 7M6 9v11h12V9",
});

/** What a step will do, for Up next (a mission's own words first). */
const NEXT = /** @type {Record<string, Record<string, string>>} */ ({
  "": {
    search: "Look round for things on the floor", drive: "Drive up to it", look: "Hover over it for a close look",
    pick: "Reach down, close the gripper, lift", bin: "Drop it in the bin and fold the arm", place: "Put it down",
    find: "Find it", carry: "Bring it to a person", say: "Hand it over", go: "Go to the next room",
    approach: "Go over to them", wait: "Get ready", explore: "Explore what isn't mapped yet",
    home: "Drive back to where it started",
  },
  TOWER: { search: "Look for the next block", place: "Put it on the tower", pick: "Hover, reach down, grip, lift" },
  MESSAGE: { look: "Look for someone in the room", say: "Say the message" },
  OBJECT: { drive: "Drive to the object", bin: "Drop it in the bin" },
});

/** The arm's states inside a step, in order (pick.py): the current step's own steps. */
const SUB = /** @type {Record<string, [string, string][]>} */ ({
  drive: [["APPROACH", "Drive up"], ["CREEP", "Edge in"]],
  look: [["HOVER", "Over it"], ["REFINE", "Close look"]],
  pick: [["DESCEND", "Reach down"], ["CLOSE", "Close the gripper"], ["HELD_LOOK", "Check the grip"], ["LIFT", "Lift"]],
  bin: [["TO_BIN", "Swing to the bin"], ["RELEASE", "Let go"], ["STOW", "Fold the arm"]],
  carry: [["CARRY", "Carry it"]],
  place: [["P_CHECK", "Check the spot"], ["P_APPROACH", "Drive up"], ["P_CREEP", "Edge in"], ["P_HOVER", "Over the spot"],
    ["P_DESCEND", "Lower it"], ["P_OPEN", "Let go"], ["P_RISE", "Rise clear"]],
});
const ARM_MISSIONS = ["TIDY", "TOWER", "FETCH", "OBJECT"];

/** @param {string} mission @param {string} id */
function subs(mission, id) {
  if (id === "pick" && !["TIDY"].includes(mission)) return SUB.look.concat(SUB.pick);  // no Look step: it's the pick's
  return SUB[id] || [];
}

/** @param {number | null | undefined} s */
function mmss(s) {
  if (s == null) return "";
  const t = Math.max(0, Math.round(s));
  const h = Math.floor(t / 3600), m = Math.floor(t / 60) % 60, x = t % 60;
  return `${h ? `${h}:${String(m).padStart(2, "0")}` : m}:${String(x).padStart(2, "0")}`;
}

/** @param {any} o */
function size(o) {
  return o?.size ? `${Math.round(o.size[0] * 1000)} × ${Math.round(o.size[1] * 1000)} mm` : "";
}

/** Under each step: what it found or holds. @param {string} mission @param {any} step @param {any} t */
function caption(mission, step, t) {
  if (!t || !ARM_MISSIONS.includes(mission)) return "";
  const share = t.coverage?.share;
  switch (step.id) {
    case "search":
      return [t.known ? `${t.known} still seen` : "", share != null ? `${Math.round(share * 100)}% looked at` : ""]
        .filter(Boolean).join(", ");
    case "drive": case "look":
      return step.state === "next" || !t.target ? "" : `#${t.target.id}, ${size(t.target)}`;
    case "pick":
      return step.state === "next" ? "" : t.tries ? `try ${t.tries + 1}` : t.target ? `#${t.target.id}` : "";
    case "bin":
      return `${t.picked || 0} in the bin`;
    case "place":
      return t.tower ? `${t.tower.n} high` : "";
    default:
      return "";
  }
}

/** @param {{d: string, st: string}} p */
function Icon({ d, st }) {
  const c = st === "next" ? "var(--dim)" : "var(--bg)";
  return html`<svg aria-hidden="true" width="22" height="22" viewBox="0 0 24 24" fill="none" stroke=${c} stroke-width="2.3"
    stroke-linecap="round" stroke-linejoin="round"><path d=${d} /></svg>`;
}

/**
 * The mission's panel on its page, while it runs and while its ending shows; null otherwise (the page shows its own
 * idle card then).
 * @param {{missions: string[], compact?: boolean}} p
 */
export function MissionPanel({ missions, compact = false }) {
  const s = useStore("status");
  const st = s.status;
  const sp = st?.strip;
  const [all, setAll] = useState(false);
  if (sp?.feed && sp.feed_v !== kept.v) kept = { v: sp.feed_v, feed: sp.feed };
  if (!sp || !missions.includes(sp.mission)) return null;
  const t = ARM_MISSIONS.includes(sp.mission) ? st?.arm?.tidy : null;
  const end = sp.ended;
  const steps = /** @type {any[]} */ (sp.steps || []);
  const k = steps.findIndex((x) => ["now", "retry", "fail"].includes(x.state));
  const cur = k >= 0 ? steps[k] : null;
  const sub = cur && t ? subs(sp.mission, cur.id) : [];
  const j = sub.findIndex(([state]) => state === t?.state);
  const words = NEXT[sp.mission] || {};
  const next = /** @type {string[]} */ ([]);
  if (!end) {
    if (j >= 0) next.push(...sub.slice(j + 1).map(([, l]) => l));
    next.push(...steps.slice(k + 1).map((x) => words[x.id] || NEXT[""][x.id] || x.label));
    if (sp.loop && steps.length) {
      const more = t && sp.mission === "TIDY" ? [t.known ? `${t.known} still seen` : "",
        t.coverage?.share != null ? `${Math.round((1 - t.coverage.share) * 100)}% of the floor not looked at yet` : ""]
        .filter(Boolean).join(", ") : "";
      next.push(`Then back to ${steps[0].label} for the next one${more ? ` (${more})` : ""}`);
    }
  }
  const feed = kept.feed.slice().reverse();
  const shown = all ? feed : feed.slice(0, 12);
  const endCls = end ? ` end-${end.state}` : "";
  const loopText = sp.loop && steps.length
    ? `after each ${sp.mission === "TIDY" ? "thing" : sp.mission === "TOWER" ? "block" : sp.mission === "MESSAGE" ? "room" : "lap"}: back to ${steps[0].label}${sp.loop.n ? ` (×${sp.loop.n} so far)` : ""}`
    : "";
  return html`<div class=${`card mpanel${endCls}`}>
    <div class="mhead">
      <span class="mname">${sp.name}</span>
      ${end ? html`<span class=${`badge ${end.state === "done" ? "green" : end.state === "failed" ? "red" : ""}`}>${end.state}</span>`
        : html`<span class="badge green">running</span>`}
      ${sp.loop?.n ? html`<span class="chip">loop ${sp.loop.n + 1}</span>` : null}
      <span class="grow"></span>
      ${t && sp.mission === "TIDY" ? html`
        <span><b class="g">${t.picked || 0}</b> <span class="dim">in the bin</span></span>
        <span><b>${t.known || 0}</b> <span class="dim">still seen</span></span>
        ${t.failed ? html`<span><b class="o">${t.failed}</b> <span class="dim">not picked</span></span>` : null}
        ${t.skipped ? html`<span><b class="o">${t.skipped}</b> <span class="dim">too big</span></span>` : null}
        ${t.coverage?.share != null ? html`<span><b>${Math.round(t.coverage.share * 100)}%</b> <span class="dim">looked at</span></span>` : null}`
        : sp.count ? html`<span><b>${sp.count}</b></span>` : null}
      ${sp.elapsed_s != null && html`<span class="mono dim" title="How long it has run">${mmss(sp.elapsed_s)}</span>`}
      ${!end && html`<button class="btn danger" onClick=${() => act("stop")}>Stop</button>`}
    </div>
    ${steps.length ? html`<div class="mbig">
      <div class="mrow">${steps.map((x, i) => html`
        ${i > 0 && html`<div class=${`mlink ${steps[i - 1].state === "done" ? "done" : ""}`}></div>`}
        <div class=${`mnode ${x.state}`}>
          <div class="mpip">${ICON[x.id] ? html`<${Icon} d=${ICON[x.id]} st=${x.state} />` : html`<b>${x.label}</b>`}</div>
          <span class="ml">${x.label}</span><span class="mc">${caption(sp.mission, x, t)}</span>
        </div>`)}</div>
      ${loopText && html`<div class=${`mback ${sp.loop.lit ? "lit" : ""}`}>
        <svg aria-hidden="true" width="100%" height="26" viewBox="0 0 1000 26" preserveAspectRatio="none">
          <path d="M960 2 C960 18, 950 22, 920 22 L80 22 C50 22, 40 18, 40 6" fill="none" stroke="currentColor" stroke-width="2" stroke-dasharray="6 5" vector-effect="non-scaling-stroke" />
        </svg><span>${loopText}</span></div>`}
    </div>` : sp.frac != null ? html`<div class="bar big"><div style=${`width: ${Math.round(sp.frac * 100)}%`}></div></div>` : null}
    ${sub.length > 1 && !end && html`<div class="msub">
      <span class="dim mt">${cur.label}, step by step</span>
      ${sub.map(([state, label], i) => html`${i > 0 && html`<span class="sep">›</span>`}<span class=${
        j < 0 ? "" : i < j ? "done" : i === j ? (cur.state === "retry" ? "retry" : "now") : ""}>${
        j >= 0 && i < j ? "✓" : i === j ? "●" : "○"} ${label}</span>`)}
    </div>`}
    ${compact ? html`<p class=${`mnowline${endCls}`}>${sp.now}</p>` : html`<div class="mcols">
      <div>
        <h3>${end ? "How it ended" : "Now"}</h3>
        <p class="mbigtext">${sp.now || "–"}</p>
        ${cur?.state === "retry" && t && html`<p class="o">Try ${t.tries + 1}: the last try didn't work, so it took a fresh look first.</p>`}
        ${end && html`<p class="dim">${end.state === "failed" ? "The step that failed is red above."
          : end.state === "done" ? "Every step done." : "It stopped at the first grey step after the green ones."}</p>`}
        ${next.length > 0 && html`<h3>Up next</h3><ol class="mnext">${next.slice(0, 6).map((n) =>
          html`<li class=${n.startsWith("Then back") ? "dim" : ""}>${n}</li>`)}</ol>`}
      </div>
      <div>
        <h3>What happened <span class="dim" style="text-transform: none; letter-spacing: 0">(newest first)</span></h3>
        ${shown.length ? html`<div class="mfeed">${shown.map((f) => html`
          <span class="mono dim">${mmss(f[0])}</span><span class=${`dot ${f[1]}`}>●</span><span>${f[2]}</span>`)}</div>`
          : html`<p class="dim">Nothing yet.</p>`}
        ${feed.length > 12 && html`<a href="#" onClick=${(/** @type {Event} */ e) => { e.preventDefault(); setAll(!all); }}>${
          all ? "Show the latest only" : `Show all ${feed.length}`}</a>`}
      </div>
    </div>`}
  </div>`;
}

/** True while the panel has something to show for these missions (the page hides its idle card then). @param {any} st @param {string[]} missions */
export function missionShown(st, missions) {
  return !!st?.strip && missions.includes(st.strip.mission);
}
