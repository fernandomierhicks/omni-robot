// @ts-check
/* The console's icons (Dec 5 overhaul): one 24 x 24 line drawing per device, module and task, drawn in currentColor so
   a state colours them. The status band's racks and Home's task list use them; the shapes are the proposal's
   (https://claude.ai/artifact/SfaHorgGpoLU9Ahyu11uWp). */
import { html } from "../vendor/htm-preact-standalone.mjs";

const S = { fill: "none", stroke: "currentColor", "stroke-width": 2 };

/** @type {Record<string, any>} */
const PATHS = {
  mcu: html`<rect x="6" y="6" width="12" height="12" rx="1.5" ...${S}/><path d="M9 2v4M15 2v4M9 18v4M15 18v4M2 9h4M2 15h4M18 9h4M18 15h4" ...${S}/>`,
  motor: html`<circle cx="12" cy="12" r="8" ...${S}/><circle cx="12" cy="12" r="2.5" fill="currentColor"/><path d="M12 4v4M12 16v4M4 12h4M16 12h4" ...${S}/>`,
  imu: html`<path d="M12 3l8 4.5v9L12 21l-8-4.5v-9z M12 12l8-4.5M12 12v9M12 12L4 7.5" ...${S} stroke-width="1.8" stroke-linejoin="round"/>`,
  rc: html`<rect x="4" y="10" width="16" height="10" rx="2" ...${S}/><path d="M8 10V3M8 15h.01M16 15h.01" ...${S} stroke-width="2.4" stroke-linecap="round"/>`,
  estop: html`<path d="M8 3h8l5 5v8l-5 5H8l-5-5V8z" ...${S}/><path d="M8 12h8" ...${S} stroke-width="2.4"/>`,
  batt: html`<rect x="3" y="7" width="16" height="10" rx="2" ...${S}/><rect x="5" y="9" width="9" height="6" fill="currentColor"/><path d="M21 10v4" ...${S}/>`,
  lidar: html`<circle cx="12" cy="12" r="3" fill="currentColor"/><circle cx="12" cy="12" r="8" ...${S} stroke-dasharray="4 3"/>`,
  cam: html`<rect x="2" y="8" width="20" height="9" rx="2" ...${S}/><circle cx="7.5" cy="12.5" r="2" fill="currentColor"/><circle cx="16.5" cy="12.5" r="2" fill="currentColor"/>`,
  objects: html`<path d="M3 8V4h4M17 4h4v4M21 16v4h-4M7 20H3v-4" ...${S}/><rect x="8" y="8" width="8" height="8" rx="1" ...${S} stroke-dasharray="2.5 2"/>`,
  vio: html`<circle cx="7" cy="8" r="2.6" ...${S}/><circle cx="17" cy="8" r="2.6" ...${S}/><path d="M4 20c3-5 7-6 10-5s4-1 6-3" ...${S} stroke-dasharray="3 2"/>`,
  slam: html`<path d="M3 6l6-2 6 2 6-2v14l-6 2-6-2-6 2z M9 4v14M15 6v14" ...${S} stroke-width="1.8" stroke-linejoin="round"/>`,
  loc: html`<path d="M12 21s-6-6-6-11a6 6 0 0112 0c0 5-6 11-6 11z" ...${S}/><circle cx="12" cy="10" r="2.2" fill="currentColor"/>`,
  nav: html`<path d="M4 20c4-10 10-4 16-16" ...${S} stroke-dasharray="3 2.5"/><path d="M14 4h6v6" ...${S}/>`,
  height: html`<path d="M2 19h20M5 19v-5h4v5M13 19V9h4v10" ...${S}/>`,
  arm: html`<path d="M5 20h8M9 20l-2-7 7-6 4 3M18 10l2 3M18 10l3-1" ...${S} stroke-linecap="round" stroke-linejoin="round"/><circle cx="7" cy="13" r="1.6" fill="currentColor"/><circle cx="14" cy="7" r="1.6" fill="currentColor"/>`,
  web: html`<rect x="3" y="4" width="18" height="13" rx="1.5" ...${S}/><path d="M8 21h8M12 17v4" ...${S}/>`,
  ai: html`<path d="M12 3l2 6 6 2-6 2-2 6-2-6-6-2 6-2z" fill="currentColor"/>`,
  voice: html`<path d="M4 10v4M8 7v10M12 4v16M16 7v10M20 10v4" ...${S} stroke-width="2.2" stroke-linecap="round"/>`,
  face: html`<rect x="3" y="4" width="18" height="16" rx="4" ...${S}/><circle cx="9" cy="11" r="1.6" fill="currentColor"/><circle cx="15" cy="11" r="1.6" fill="currentColor"/><path d="M9 15.5q3 2 6 0" ...${S} stroke-width="1.8"/>`,
  gauge: html`<path d="M4 17a8 8 0 1116 0" ...${S}/><path d="M12 17l4-6" ...${S} stroke-linecap="round"/><circle cx="12" cy="17" r="1.6" fill="currentColor"/>`,
  wifi: html`<path d="M3 9a13 13 0 0118 0M6 12.5a8.5 8.5 0 0112 0M9 16a4 4 0 016 0" ...${S} stroke-linecap="round"/><circle cx="12" cy="19" r="1.4" fill="currentColor"/>`,
  shield: html`<path d="M12 3l7 3v5c0 5-3 8-7 10-4-2-7-5-7-10V6z" ...${S} stroke-linejoin="round"/>`,
  drive: html`<circle cx="12" cy="12" r="9" ...${S}/><circle cx="12" cy="12" r="3" fill="currentColor"/><path d="M12 3v4M12 17v4M3 12h4M17 12h4" ...${S} stroke-width="1.5"/>`,
  goto: html`<path d="M5 21V4M5 4h11l-2 4 2 4H5" ...${S} stroke-linejoin="round"/>`,
  follow: html`<circle cx="16" cy="6" r="2.5" fill="currentColor"/><path d="M16 9v6l-2 5M16 13l3 3" ...${S}/><circle cx="6" cy="17" r="3" ...${S}/><path d="M9 15l3-2" ...${S} stroke-width="1.6" stroke-dasharray="2 2"/>`,
  patrol: html`<path d="M5 12a7 7 0 0112-5M19 12a7 7 0 01-12 5" ...${S}/><path d="M17 3v4h-4M7 21v-4h4" ...${S}/>`,
  explore: html`<circle cx="12" cy="12" r="9" ...${S}/><path d="M15.5 8.5l-2 5-5 2 2-5z" fill="currentColor"/>`,
  message: html`<path d="M4 5h16v11H9l-5 4z" ...${S} stroke-linejoin="round"/>`,
  fetch: html`<circle cx="8" cy="15" r="4" ...${S}/><path d="M12 15h8M16 11l4 4-4 4" ...${S}/>`,
  tower: html`<rect x="8" y="15" width="8" height="5" ...${S}/><rect x="8" y="9.5" width="8" height="5" ...${S}/><rect x="8" y="4" width="8" height="5" ...${S}/>`,
  tidy: html`<path d="M5 10h14l-1.5 10h-11z" ...${S} stroke-linejoin="round"/><circle cx="9" cy="6" r="2" fill="currentColor"/><rect x="13" y="3" width="4" height="4" fill="currentColor"/>`,
  dance: html`<path d="M9 18V6l10-2v12" ...${S}/><circle cx="7" cy="18" r="2.5" fill="currentColor"/><circle cx="17" cy="16" r="2.5" fill="currentColor"/>`,
  goalie: html`<path d="M3 19V6h18v13" ...${S}/><path d="M3 10h18M3 14h18M9 6v13M15 6v13" stroke="currentColor" stroke-width="1" opacity=".6"/><circle cx="12" cy="18" r="2.5" fill="currentColor"/>`,
  program: html`<path d="M8 7l-5 5 5 5M16 7l5 5-5 5" ...${S}/>`,
  call: html`<rect x="3" y="6" width="13" height="12" rx="2" ...${S}/><path d="M16 10l5-3v10l-5-3z" fill="currentColor"/>`,
  home: html`<path d="M3 11l9-7 9 7M5 9.5V20h5v-6h4v6h5V9.5" ...${S} stroke-linejoin="round"/>`,
  check: html`<rect x="4" y="3" width="16" height="18" rx="2" ...${S}/><path d="M8 12l3 3 5-6" ...${S} stroke-linecap="round" stroke-linejoin="round"/>`,
  robot: html`<rect x="5" y="8" width="14" height="11" rx="3" ...${S}/><path d="M12 8V4M9.5 13h.01M14.5 13h.01" ...${S} stroke-width="2.4" stroke-linecap="round"/>`,
  manual: null,
};
PATHS.manual = PATHS.drive;
PATHS.catch = PATHS.goalie;
PATHS.thrower = PATHS.goalie;

/** An icon by name (a blank square for an unknown one). @param {{name: string, size?: number}} p */
export function Icon({ name, size = 22 }) {
  return html`<svg class="icon" viewBox="0 0 24 24" width=${size} height=${size} aria-hidden="true">${PATHS[name] || ""}</svg>`;
}

export const hasIcon = (/** @type {string} */ name) => !!PATHS[name];
