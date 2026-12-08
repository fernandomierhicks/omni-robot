// @ts-check
// Face: what the robot's screen shows and its voice says (omni_face), the Say box, its tricks, how often it does its
// antics, and the voice commands (what it heard, a typed test).
import { html, useEffect, useRef, useState } from "../../vendor/htm-preact-standalone.mjs";
import { act, useStore, useTopic } from "../ros.js";
import { SayBox } from "../say.js";
import { useGate } from "../features.js";
import { Banner, HelpBox, SettingsForm, clock } from "../ui.js";

const TRICKS = [["sing", "Sing"], ["hum", "Hum"], ["whistle", "Whistle"], ["dance", "Dance"], ["giggle", "Giggle"],
  ["smile", "Smile"], ["wink", "Wink"], ["love", "Love"], ["yawn", "Yawn"], ["nap", "Nap"], ["sneeze", "Sneeze"],
  ["hiccup", "Hiccup"], ["babble", "Beep-boop"], ["look", "Look around"], ["dizzy", "Dizzy"], ["sigh", "Sigh"],
  ["quip", "Say something"]];
const EXAMPLES = ["omni follow me", "omni stop", "hey omni tell me a joke", "omni sing a song",
  "omni what's your battery", "omni go to the kitchen", "omni let's play catch", "omni be quiet",
  "omni humor sixty percent"];

const MIRROR_PORT = 9885;                      // omni_face display.py's Mirror (HTTP; CORS open)
const MIRROR_KEYS = ["face.gfx", "face.snd", "face.mirror_gfx", "face.mirror_snd"];

/** The robot's screen and speaker, here: the face's picture while "Mirror" is on (the robot draws a small JPEG only
 *  while this asks), and the robot's sounds and lines played in this browser while "Hear" is on.
 *  @param {{mirrorGfx: boolean, mirrorSnd: boolean}} p */
function Mirror({ mirrorGfx, mirrorSnd }) {
  const base = `http://${location.hostname}:${MIRROR_PORT}`;
  const [n, setN] = useState(0);
  const [err, setErr] = useState("");
  const [log, setLog] = useState(/** @type {string[]} */ ([]));
  const [blocked, setBlocked] = useState(false);
  const img = useRef(/** @type {HTMLImageElement | null} */ (null));
  const busy = useRef(false);
  // the picture: ask for the next one when the last has arrived (about 6 a second at most)
  useEffect(() => {
    if (!mirrorGfx) return undefined;
    const id = setInterval(() => {
      if (busy.current) return;
      busy.current = true;
      const im = new Image();
      im.onload = () => { if (img.current) img.current.src = im.src; setErr(""); busy.current = false; setN((v) => v + 1); };
      im.onerror = () => { setErr(`The robot's display doesn't answer at ${base} (the omni-face-audio service on the Pi, or its face window). It makes the picture only while this page asks; the first one takes a second.`); busy.current = false; };
      im.src = `${base}/frame.jpg?t=${Date.now()}`;
    }, 160);
    return () => clearInterval(id);
  }, [mirrorGfx, base]);
  // the sound: clips since the last poll, played here (the first poll only learns where the robot's count is)
  useEffect(() => {
    if (!mirrorSnd) return undefined;
    // one request at a time (a slow robot's answers overlapped and each clip played two or three times, Dec 2), each
    // clip id played once, and the first answer only says where the robot's count is (old clips aren't replayed)
    let last = -1, alive = true, inflight = false;
    const played = new Set();
    /** @type {HTMLAudioElement[]} */
    const speech = [];
    let speaking = false;
    const next = () => {
      const a = speech.shift();
      if (!a) { speaking = false; return; }
      speaking = true;
      a.onended = next;
      a.play().catch(() => { setBlocked(true); speaking = false; });
    };
    const tick = async () => {
      if (inflight) return;
      inflight = true;
      try {
        const r = await fetch(`${base}/audio?after=${Math.max(last, 0)}`, { cache: "no-store" });
        const j = await r.json();
        if (!alive) return;
        setErr("");
        if (last >= 0) {
          for (const c of j.clips) {
            if (c.id <= last || played.has(c.id)) continue;
            played.add(c.id);
            const a = new Audio(`data:audio/wav;base64,${c.wav}`);
            setLog((l) => [`${c.kind === "speech" ? "says" : "sound"}: ${c.label}`, ...l].slice(0, 8));
            if (c.kind === "speech") { speech.push(a); if (!speaking) next(); }
            else a.play().catch(() => setBlocked(true));
          }
        }
        last = Math.max(last, j.last);
      } catch (e) {
        if (alive) setErr(`The robot's display doesn't answer at ${base}`);
      }
      inflight = false;
    };
    const id = setInterval(tick, 500);
    tick();
    return () => { alive = false; clearInterval(id); };
  }, [mirrorSnd, base]);
  if (!mirrorGfx && !mirrorSnd) {
    return html`<div class="card"><h2>The robot's screen and speaker</h2>
      <p class="dim">Switch on <b>Mirror the face to this page</b> to see what the robot's face shows, and <b>Hear the robot on this page</b> to listen to what it says, when it is far away.</p></div>`;
  }
  return html`<div class="card"><h2>The robot's screen and speaker</h2>
    ${location.protocol === "https:" && html`<p class="warn">This page is https: the browser won't load the robot's picture and sound over http. Open the console at http://${location.hostname}:8080.</p>`}
    ${err && html`<p class="warn">${err}</p>`}
    ${mirrorGfx && html`<img ref=${img} alt="the robot's face" style="width: 400px; max-width: 100%; border-radius: 8px; background: #000; display: block" />`}
    ${mirrorSnd && html`<div style="margin-top: 8px">
      ${blocked && html`<button class="btn" onClick=${() => { setBlocked(false); new Audio().play().catch(() => {}); }}>Click to allow sound in this browser</button>`}
      <div class="dim" style="font-size: 12px">Listening to the robot. ${log.length ? "Last:" : "Nothing played yet."}</div>
      ${log.map((l) => html`<div class="mono" style="font-size: 12px">${l}</div>`)}</div>`}
  </div>`;
}

/** Which voice the robot speaks new lines in: the PC's voice service (the picked voice) when its display reaches it,
 *  else espeak (the fixed lines stay in the picked voice from its saved copies). The service starts from the PC's
 *  Launcher (Face > Voice server for the robot): a page served by the robot can't start programs on the PC. */
function VoiceStatus() {
  const base = `http://${location.hostname}:${MIRROR_PORT}`;
  const [st, setSt] = useState(/** @type {any} */ (null));
  const [err, setErr] = useState(false);
  useEffect(() => {
    let alive = true;
    const get = () => fetch(`${base}/status`, { cache: "no-store" }).then((r) => r.json())
      .then((j) => { if (alive) { setSt(j); setErr(false); } }).catch(() => { if (alive) setErr(true); });
    get();
    const id = setInterval(get, 5000);
    return () => { alive = false; clearInterval(id); };
  }, [base]);
  const up = st?.voice_server;
  return html`<div class="card">
    <div class="kv">
      <span class="k">PC voice</span>
      <span class=${err || !st ? "dim" : up ? "ok" : "warn"}>${err ? "the robot's display doesn't answer" : !st ? "…"
        : up ? `connected (${st.voice_url}${st.voice_source === "found" ? ", found by its LAN beacon" : ""}): new lines in the picked voice (${st.preset})`
        : `not reachable: new lines in ${st.voice || "the robot's own voice"}; the ~175 fixed lines stay in the picked voice. It keeps trying every 3 s.`}</span>
      ${st && !up && html`<span class="k">tried</span><span class="dim mono" style="font-size: 12px">${st.voice_error || st.voice_url || "–"}</span>
        <span class="k">PC beacon</span><span class="dim" style="font-size: 12px">${st.voice_beacon ? `heard: ${st.voice_beacon}` : st.voice_beacon === null ? "not heard (the server isn't running on the LAN, or the network drops broadcasts)" : "– (an older display)"}</span>`}
    </div>
    <div class="hint dim" style="font-size: 12px; margin-top: 4px">Start the PC voice server from the <b>Launcher</b> on the PC (Launcher.cmd): More › Face and voice › <b>Voice server for the robot</b>; its window line says when the robot connects. The robot finds it by itself (no address to set). Leave the PC on while the robot talks; this page can't start it.</div>
  </div>`;
}

export function FaceTab() {
  const s = useStore("events");
  const [face, setFace] = useState(/** @type {any} */ (null));
  const [hear, setHear] = useState("");
  useTopic("/face/state", setFace);
  const sch = useStore("schema");
  const val = (/** @type {string} */ k) => !!(sch.schema?.settings || []).find((/** @type {any} */ x) => x.key === k)?.value;
  const heard = s.events.filter((/** @type {any} */ e) => e.source === "voice").slice(-12).reverse();
  /** @param {string} t */
  const test = (t) => { if (t.trim()) act("hear", { text: t.trim() }, true); };
  const gate = useGate("face");                 // face_node down: nothing on this page reaches the robot
  return html`<div class="cols">
    <div class="side">
      ${!gate.ok && html`<${Banner} title="Face off." red=${true}>${gate.why}
        <button class="btn small" style="margin-left: 8px" onClick=${() => act("set", { key: "face.on", value: true })}>Turn the face on</button><//>`}
      <${HelpBox} tab="face">
        <ul><li><b>Say</b>: type a line, pick a face, press Say.</li><li><b>Tricks</b>: play an antic now.</li><li><b>Voice</b>: "Omni, …" then the command.</li><li>Settings: humor, voice, emotion levels 0–10.</li></ul>
      <//>
      <${SettingsForm} tab="face" title="The robot's screen and speaker" only=${MIRROR_KEYS} />
      <${VoiceStatus} />
      <h3>Say</h3>
      <${SayBox} />
      <h3>Tricks</h3>
      <div class="row" style="gap: 4px">
        ${TRICKS.map(([v, l]) => html`<button class="btn small" onClick=${() => act("say", { act: v }, true)}>${l}</button>`)}
      </div>
      <${SettingsForm} tab="face" title="Face and voice" />
      <h3>Test a voice command</h3>
      <div class="card">
        <div class="row">
          <input type="text" class="grow" placeholder="omni follow me" value=${hear}
            onInput=${(/** @type {any} */ e) => setHear(e.currentTarget.value)}
            onKeyDown=${(/** @type {any} */ e) => { if (e.key === "Enter") { test(hear); setHear(""); } }} />
          <button class="btn" onClick=${() => { test(hear); setHear(""); }}>Hear</button>
        </div>
        <div class="row" style="margin-top: 6px; gap: 4px">
          ${EXAMPLES.map((x) => html`<button class="btn small" onClick=${() => test(x)}>${x}</button>`)}
        </div>
        <div class="hint dim" style="font-size: 12px; margin-top: 4px">Taken as if the microphones heard it: it
          moves the robot like the spoken command would.</div>
      </div>
    </div>
    <div class="main full">
      <${Mirror} mirrorGfx=${val("face.mirror_gfx")} mirrorSnd=${val("face.mirror_snd")} />
      <div class="card">
        <h2>On the screen now</h2>
        ${face ? html`<div class="kv">
          <span class="k">mood</span><span>${face.mood}${face.act ? html` · <b>${face.act}</b>` : ""}</span>
          <span class="k">top line</span><span>${face.label || "—"}${face.score ? `, ${face.score.player} ${face.score.caught}/${face.score.throws}` : ""}</span>
          <span class="k">prompt</span><span>${face.prompt || face.sub || "—"}</span>
          <span class="k">heard</span><span>${face.heard ? `“${face.heard}”` : face.listening ? "listening..." : "—"}</span>
          <span class="k">card</span><span class=${face.card ? (face.card.level === "error" ? "err" : "warn") : "dim"}>${face.card ? face.card.title : "none"}</span>
        </div>` : html`<p class="dim">The face node isn't running (it runs with the console's nodes in every step).</p>`}
      </div>
      <div class="card">
        <h2>What it heard</h2>
        ${heard.length ? html`<ul class="list">${heard.map((/** @type {any} */ e) => html`<li>
          <span class="dim mono">${clock(e.t)}</span><span class=${e.level === "warn" ? "warn" : ""}>${e.text}</span></li>`)}</ul>`
          : html`<p class="dim">Nothing yet. Say "Omni, hello", or test a command on the left.</p>`}
      </div>
    </div>
  </div>`;
}
