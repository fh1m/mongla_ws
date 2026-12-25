// What every Batighor panel shares; panels.py puts this above each one.
//
// The look is not here: it is theme/batighor.css, which serve.py links into
// the app page, so a panel only names classes (`mb`, `section`, `row`, `kv`,
// `danger`...). This file holds the few helpers the panels used to copy.

const NAME_KEY = "arati.batighor.operator";   // one operator name per browser

function el(tag, attrs, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (k.startsWith("on") && typeof v === "function") e.addEventListener(k.slice(2), v);
    else if (k === "class") e.className = v;
    else e.setAttribute(k, v);
  }
  for (const k of kids) if (k !== null && k !== undefined && k !== false) e.append(k);
  return e;
}

function readName() {
  try { return localStorage.getItem(NAME_KEY) || ""; } catch { return ""; }
}
function keepName(n) {
  try { localStorage.setItem(NAME_KEY, n); } catch { /* a private window */ }
}

// A missing number is "--", never 0 (CLAUDE.md: absence renders `--`).
const fin = (x) => typeof x === "number" && Number.isFinite(x);
const num = (x, d, unit) => (fin(x) ? x.toFixed(d) + (unit || "") : "--");

// The look: Kutum's page links theme/batighor.css; any other page (the
// desktop app) gets the same sheet once, from THEME_CSS.
function theme() {
  if (!THEME_CSS || document.querySelector('link[href$="batighor.css"], style[data-mb]')) return;
  const s = document.createElement("style");
  s.dataset.mb = "theme";
  s.textContent = THEME_CSS;
  document.head.append(s);
  // The desktop app draws minimize, maximize and close over the app bar
  // (Electron's window controls overlay), out of the page's reach, and keeps
  // them in a window the compositor made full screen. A page in full screen
  // hides them, and the app grants that only on a press, a key's or a
  // pointer's: the launcher sends each window it places one key (F13), and
  // otherwise the first touch does it. The overlay is the desktop app's
  // alone, so a browser tab never does this. Esc leaves it.
  const wco = typeof navigator !== "undefined" && navigator.windowControlsOverlay;
  if (wco && wco.visible) {
    const full = () => {
      if (!document.fullscreenElement && wco.visible) {
        document.documentElement.requestFullscreen().catch(() => { /* refused: the controls stay */ });
      }
    };
    document.addEventListener("pointerdown", full, { capture: true });
    document.addEventListener("keydown", full, { capture: true });
  }
}

// Service calls for the page, lent by whichever Batighor panel is mounted.
// Lichtblick refuses a call from a panel that has unmounted, so a job that
// must outlive one panel (the operator's heartbeat) borrows another's. The Status
// strip sits above the tabs in every view, so one is always there. The set
// is on globalThis because each extension is its own module.
const CALLERS = (globalThis.aratiCallers = globalThis.aratiCallers || new Set());
async function callAny(service, req) {
  for (const c of [...CALLERS]) {
    try {
      return await c(service, req);
    } catch (err) {
      if (!/unmounted/.test(String(err && err.message))) throw err;
      CALLERS.delete(c);
    }
  }
  throw new Error("no mounted panel can call services");
}

// The panel's root, themed. `kind` adds a layout class.
function mount(context, kind) {
  theme();
  if (typeof context.callService === "function") CALLERS.add((s, r) => context.callService(s, r));
  const box = el("div", { class: kind ? `mb ${kind}` : "mb" });
  context.panelElement.append(box);
  return box;
}

// A titled card; returns its body. `aside` sits right of the title.
function card(parent, title, aside, cls) {
  const right = el("span");
  if (aside) right.append(aside);
  const body = el("section", cls ? { class: cls } : {}, el("h3", {}, el("span", {}, title), right));
  parent.append(body);
  body.aside = right;
  return body;
}
