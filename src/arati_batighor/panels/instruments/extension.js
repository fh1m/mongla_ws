// The instruments: Arati's own gauges, one Lichtblick panel each, from one table.
//
// Plain DOM and SVG, no build; panels.py puts CAMERAS and panels/common.js
// above this file, and theme/batighor.css gives the look. Each instrument
// names only the topics it draws. None is an image. Most are small, but the
// vision lock is a detection array sent once per frame, so every message is
// folded into state as it arrives. Drawing is capped: at most ten times a
// second, and only when something changed, plus once a second so an age keeps
// counting. Opening one costs the vehicle almost nothing.
//
// To add an instrument: one entry in INSTRUMENTS (its topics, how to fold a
// message into its state, how to draw it), and `instrument('<Name>')` in
// arati_batighor/views.py where it belongs. Nothing else changes.

const RUNGS = ["detection", "held", "follow", "anchor", "lost"];
const RUNG_COLOUR = { detection: "var(--mb-red)", held: "var(--mb-amber)", follow: "var(--mb-glass)", anchor: "var(--mb-violet)", lost: "var(--mb-ink-3)" };
const LEVEL = ["ok", "warn", "err", "stale"];
// What each level is called on screen: STALE in /diagnostics means the
// manager could not tell, which an operator reads as "unknown".
const LEVEL_WORD = { ok: "ok", warn: "warn", err: "fail", stale: "unknown" };
const REDRAW_MS = 100;
const MISSION_ALIVE_S = 1.5;  // the runner beats at 2 Hz; silent this long is no mission (operate.MISSION_ALIVE_S)
const TRACK_S = 120;
// The manager grades /diagnostics once a second (node_setup.py), every row
// each time: a row not repeated for this long is unknown, not its last word.
const HEALTH_STALE_S = 3;
// Anything published faster than once a second is stale after this.
const FRESH_S = 2;          // the navigation plan view keeps two minutes of track
const SVG = "http://www.w3.org/2000/svg";

const lockTopic = (c) => `/arati/vision/${c}/lock`;
const hudTopic = (c) => `/arati/vision/${c}/hud`;
const seeingTopic = (c) => `/arati/vision/${c}/seeing`;
const modelTopic = (c) => `/arati/vision/${c}/vision_info`;
// What the running model can emit and what the mission filters for, both
// latched by the detector (detector_publish.py, detector_node.py).
const classesTopic = (c) => `/arati/vision/${c}/model_classes`;
const filterTopic = (c) => `/arati/vision/${c}/classes_filter`;
const names = (s) => String(s == null ? "" : s).split(",").map((x) => x.trim()).filter(Boolean);

// A filter naming a class the model never emits is a mission steering on
// nothing: the detector logs it and reports an empty frame, every frame
// (CLAUDE.md, the models are development harnesses). Pure; exported.
function classesOf(emits, filter) {
  if (emits == null) return null;
  const e = names(emits), f = names(filter);
  return { emits: e, filter: f, missing: f.filter((x) => !e.includes(x)) };
}
const STAGES_TOPIC = "/arati/batighor/stages";     // overlay.py, once a second
const ageS = (t) => (t ? (Date.now() - t) / 1000 : Infinity);
// When the message being folded arrived. A fold stamps what it keeps with
// this, never with the clock, so a message replayed to a panel that mounted
// late keeps its own age (see LAST in makePanel).
let HEARD = 0;
const heard = () => HEARD || Date.now();
// The bridge's own time for the message being folded (Lichtblick's
// receiveTime: when Kutum's bridge took it), or null.
let SENT = null;
const sent = () => SENT;

function svg(tag, attrs, ...kids) {
  const e = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs || {})) e.setAttribute(k, v);
  for (const k of kids) if (k) e.append(k);
  return e;
}

// Exported for the test: which rung a lock message says holds the target.
function rungOf(lock) {
  const d = lock && lock.detections && lock.detections[0];
  if (!d) return { rung: "lost", id: "", authority: null };
  const r = d.results && d.results[0];
  const hyp = r && (r.hypothesis || r);
  return { rung: hyp ? String(hyp.class_id) : "lost", id: d.id || "", authority: hyp ? hyp.score : null };
}

// -- small drawings ------------------------------------------------------

// A compass: north up, the heading as a needle; "--" when there is none.
function compass(deg) {
  const ok = fin(deg);
  const a = ok ? (deg * Math.PI) / 180 : 0;
  const x = 40 + 30 * Math.sin(a), y = 40 - 30 * Math.cos(a);
  const ticks = [0, 90, 180, 270].map((t) => {
    const r = (t * Math.PI) / 180;
    return svg("line", { x1: 40 + 34 * Math.sin(r), y1: 40 - 34 * Math.cos(r), x2: 40 + 38 * Math.sin(r), y2: 40 - 38 * Math.cos(r), stroke: "var(--mb-ink-3)" });
  });
  return svg("svg", { viewBox: "0 0 80 80", class: "dial" },
    svg("circle", { cx: 40, cy: 40, r: 38, fill: "var(--mb-sunk)", stroke: "var(--mb-rule-lit)" }),
    ...ticks,
    svg("text", { x: 40, y: 14, "text-anchor": "middle", "font-size": 8, fill: "var(--mb-ink-3)" }, "N"),
    ok && svg("line", { x1: 40, y1: 40, x2: x, y2: y, stroke: "var(--mb-red)", "stroke-width": 2.5, "stroke-linecap": "round" }),
    svg("circle", { cx: 40, cy: 40, r: 2.5, fill: "var(--mb-ink-2)" }));
}

// A vertical depth gauge from the surface to `floorM`, the vehicle as a tick.
function depthGauge(depthBelow, floorM) {
  const ok = fin(depthBelow);
  const f = Math.max(floorM, ok ? depthBelow : 0, 0.5);
  const y = ok ? 6 + (68 * Math.max(0, depthBelow)) / f : null;
  return svg("svg", { viewBox: "0 0 26 80", class: "gauge" },
    svg("rect", { x: 9, y: 6, width: 8, height: 68, rx: 2, fill: "var(--mb-sunk)", stroke: "var(--mb-rule-lit)" }),
    svg("line", { x1: 4, y1: 6, x2: 22, y2: 6, stroke: "var(--mb-sea)" }),
    ok && svg("rect", { x: 9, y: 6, width: 8, height: y - 6, fill: "var(--mb-sea)", opacity: 0.35 }),
    ok && svg("line", { x1: 4, y1: y, x2: 22, y2: y, stroke: "var(--mb-red)", "stroke-width": 2 }));
}

// A bar from the middle: -1..1, the demand's own range.
function centreBar(v) {
  const ok = fin(v);
  const w = ok ? Math.min(1, Math.abs(v)) * 50 : 0;
  return el("div", { class: "bar centre", style: "position:relative" },
    el("b", { style: `position:absolute;${v < 0 ? "right" : "left"}:50%;width:${w}%;${ok ? "" : "display:none"}` }),
    el("i", { style: "position:absolute;left:50%;top:0;bottom:0;width:1px;background:var(--mb-ink-3)" }));
}

// The plan view: the filter's track, north up, metres, the vehicle last.
function planView(track, fixes) {
  const W = 220, H = 150, pad = 10;
  const pts = track.filter((p) => fin(p.x) && fin(p.y));
  if (!pts.length) return el("div", { class: "note" }, "no track yet");
  // NED: x north (up), y east (right).
  let n0 = Infinity, n1 = -Infinity, e0 = Infinity, e1 = -Infinity;
  for (const p of [...pts, ...fixes]) { n0 = Math.min(n0, p.x); n1 = Math.max(n1, p.x); e0 = Math.min(e0, p.y); e1 = Math.max(e1, p.y); }
  const span = Math.max(n1 - n0, e1 - e0, 1);
  const s = Math.min(W - 2 * pad, H - 2 * pad) / span;
  const cx = (e0 + e1) / 2, cn = (n0 + n1) / 2;
  const X = (p) => W / 2 + (p.y - cx) * s, Y = (p) => H / 2 - (p.x - cn) * s;
  const last = pts[pts.length - 1];
  const grid = [];
  const step = span > 20 ? 5 : span > 5 ? 1 : 0.5;
  for (let g = Math.ceil(e0 / step) * step; g <= e1; g += step) grid.push(svg("line", { x1: X({ y: g, x: 0 }), y1: 0, x2: X({ y: g, x: 0 }), y2: H, stroke: "var(--mb-rule)" }));
  for (let g = Math.ceil(n0 / step) * step; g <= n1; g += step) grid.push(svg("line", { x1: 0, y1: Y({ x: g, y: 0 }), x2: W, y2: Y({ x: g, y: 0 }), stroke: "var(--mb-rule)" }));
  return svg("svg", { viewBox: `0 0 ${W} ${H}`, width: "100%", style: "flex:none;min-height:120px;max-height:260px;background:var(--mb-sunk);border:1px solid var(--mb-rule);border-radius:3px" },
    ...grid,
    svg("polyline", { points: pts.map((p) => `${X(p).toFixed(1)},${Y(p).toFixed(1)}`).join(" "), fill: "none", stroke: "var(--mb-sea)", "stroke-width": 1.5 }),
    ...fixes.map((f) => svg("circle", { cx: X(f), cy: Y(f), r: 3, fill: "none", stroke: "var(--mb-amber)" })),
    svg("circle", { cx: X(last), cy: Y(last), r: 4, fill: "var(--mb-red)" }),
    svg("text", { x: W - 4, y: H - 4, "text-anchor": "end", "font-size": 8, fill: "var(--mb-ink-3)" }, `grid ${step} m`));
}

// Where the filter's odometry puts Arati in the pool frame, before any anchor,
// if it started at `start` facing bearing 0: the course origin is the centre of
// the starting zone and +x points at the gate (courses/*.yaml `frame:`). An
// assumption the map draws as one, hollow and amber, never as a measurement.
// Exported for the test.
function placeByStart(p, start) {
  if (!start || !fin(p.x) || !fin(p.y)) return null;
  const c = Math.cos(-start.yaw), s = Math.sin(-start.yaw);
  const dx = p.x - start.x, dy = p.y - start.y;
  return { x: c * dx - s * dy, y: s * dx + c * dy, yaw: fin(p.yaw) ? p.yaw - start.yaw : null };
}

// The pool map: the course file's pool frame, north (bearing 0, +x) up and
// +y right, in metres. A prop is drawn where the file puts it and as what the
// file claims: solid when measured, dashed amber when a rulebook nominal; a
// prop with no position is listed by the caller, never placed. Arati is
// always on it: solid red once the filter is anchored in the pool, hollow
// amber where its start says it is before that (`pose.placed`).
// `pose`: {x, y, yaw (rad), sigma, placed}; `track`, `fixes`: pool-frame points
// ({x, y}, a fix with {fx, fy} also: where the filter was when it took it).
// `opts.vel`: [{vx, vy, ink}] pool-frame m/s, drawn as two-second arrows.
// Exported for the test.
// A label's dark halo, so a wall, a grid line or another mark crossing it
// does not cut the words.
const HALO = (u) => ({ stroke: "var(--mb-d0)", "stroke-width": 2.5 * u, "paint-order": "stroke", "stroke-linejoin": "round" });

function poolMap(course, pose, track, fixes, target, opts) {
  const C = course || {}, P = C.pool || {}, O = opts || {};
  const props = C.props || [];
  // The rulebook's zones (course.py): where a prop may be, never steered by.
  const zones = (C.zones || []).filter((z) => (z.points || []).length === 2);
  const here = pose && fin(pose.x) && fin(pose.y) ? pose : null;
  const pts = [...(P.outline || []).map(([x, y]) => ({ x, y })), ...(P.floor || []).map(([x, y]) => ({ x, y })),
    ...zones.flatMap((z) => z.points.map(([x, y]) => ({ x, y }))),
    ...props.map((p) => ({ x: p.x_m, y: p.y_m })), ...(here ? track : []), ...(here ? fixes : []),
    ...(here ? [here] : []), ...(target ? [target] : [])].filter((p) => fin(p.x) && fin(p.y));
  if (!pts.length) return null;
  // While somebody edits the map it stands still under the finger (`opts.view`): its frame is not fitted again.
  if (O.view) pts.splice(0, pts.length, { x: O.view.n0, y: O.view.e0 }, { x: O.view.n1, y: O.view.e1 });
  let n0 = Infinity, n1 = -Infinity, e0 = Infinity, e1 = -Infinity;
  for (const p of pts) { n0 = Math.min(n0, p.x); n1 = Math.max(n1, p.x); e0 = Math.min(e0, p.y); e1 = Math.max(e1, p.y); }
  const span = Math.max(n1 - n0, e1 - e0, 4);
  const pad = O.view ? 0 : span * 0.08;
  const cn = (n0 + n1) / 2, ce = (e0 + e1) / 2;
  // `opts.px`, the drawing's size on screen: the map takes the panel's shape
  // (a square pool drawing in a wide panel left two thirds of it black) and
  // `u` is one screen pixel, so a name is 12 px at any panel size; at half
  // height the names were 7 px (Kutum, 2026-11-23). Without it, a square
  // drawn as if 300 px wide.
  const px = O.px && O.px.w > 0 && O.px.h > 0 ? O.px : null;
  // Each axis by its own extent: the longer side used for both left the
  // 50 x 25 m olympic pool a third of a wide panel (2026-11-24).
  const sE = Math.max(e1 - e0, 4) + 2 * pad, sN = Math.max(n1 - n0, 4) + 2 * pad;
  const m = px ? Math.max(sE / px.w, sN / px.h) : (span + 2 * pad) / 300;
  const hw = px ? (m * px.w) / 2 : span / 2 + pad, hh = px ? (m * px.h) / 2 : span / 2 + pad;
  n0 = cn - hh; n1 = cn + hh; e0 = ce - hw; e1 = ce + hw;
  const W = e1 - e0;
  // SVG in metres: east right, north up (the y axis flipped by drawing at -x).
  const X = (p) => p.y, Y = (p) => -p.x;
  const u = m;                            // one screen pixel, in metres
  // The grid's step from what is drawn, not the panel: a wide panel drew
  // 5 m squares on a 9 m pool (2026-11-23).
  const drawn = span + 2 * pad;
  const step = drawn > 40 ? 5 : drawn > 12 ? 2 : drawn > 5 ? 1 : 0.5;
  const kids = [];
  for (let g = Math.ceil(e0 / step) * step; g <= e1; g += step) kids.push(svg("line", { x1: g, y1: -n1, x2: g, y2: -n0, stroke: "var(--mb-rule)", "stroke-width": u }));
  for (let g = Math.ceil(n0 / step) * step; g <= n1; g += step) kids.push(svg("line", { x1: e0, y1: -g, x2: e1, y2: -g, stroke: "var(--mb-rule)", "stroke-width": u }));
  // Zones under everything else, dashed amber and labelled small: an area
  // as its box, a line as itself; "(figure)" when only the rulebook's
  // not-to-scale figure places it.
  for (const z of zones) {
    const [[a0, b0], [a1, b1]] = z.points;
    const dash = `${4 * u},${3 * u}`, ink = "var(--mb-amber)";
    kids.push(z.kind === "line"
      ? svg("line", { x1: b0, y1: -a0, x2: b1, y2: -a1, stroke: ink, "stroke-width": 1.5 * u, "stroke-dasharray": dash, opacity: 0.8 })
      : svg("rect", { x: Math.min(b0, b1), y: -Math.max(a0, a1), width: Math.abs(b1 - b0), height: Math.abs(a1 - a0),
        fill: "rgba(248,135,1,0.05)", stroke: ink, "stroke-width": u, "stroke-dasharray": dash, opacity: 0.8 }));
    // Named inside its north-west corner, and only where the box holds the
    // name (about 6 px a character at 10 px): centred, the olympic pool's
    // eight names piled into one blur on a small map (2026-11-24).
    const words = z.name.replace(/_/g, " ") + (z.source === "rulebook" ? "" : " (figure)");
    const room = z.kind === "line" ? Infinity : Math.abs(b1 - b0);
    if (words.length * 6 * u <= room && (z.kind === "line" || Math.abs(a1 - a0) >= 14 * u)) {
      kids.push(svg("text", { x: Math.min(b0, b1) + 3 * u, y: -Math.max(a0, a1) + 11 * u, "font-size": 10 * u, fill: ink,
        opacity: 0.85, ...HALO(u) }, svg("title", {}, z.note || ""), words));
    }
  }
  if ((P.outline || []).length >= 3) {
    kids.push(svg("polygon", { points: P.outline.map(([x, y]) => `${y},${-x}`).join(" "), fill: "rgba(90,141,255,0.06)", stroke: "var(--mb-sea)", "stroke-width": 1.5 * u }));
  }
  for (const [x, y, d] of P.floor || []) {
    kids.push(svg("circle", { cx: y, cy: -x, r: 2 * u, fill: "var(--mb-teal)" }));
    // Left of the dot: prop names are written to the right of theirs, and a
    // sounding beside a prop read as one label (bench course, 2026-11-21).
    kids.push(svg("text", { x: y - 5 * u, y: -x + 4 * u, "font-size": 11 * u, fill: "var(--mb-teal)", "text-anchor": "end", ...HALO(u) }, `${num(d, 2)} m`));
  }
  const text = (x, y, s, fill, anchor) => svg("text", { x, y, "font-size": 12 * u, fill, "text-anchor": anchor || "start", ...HALO(u) }, s);
  for (const p of props) {
    const ink = p.measured ? "var(--mb-ink)" : "var(--mb-amber)";
    const dash = p.measured ? "" : `${3 * u},${2 * u}`;
    const b = fin(p.bearing_deg) ? (p.bearing_deg * Math.PI) / 180 : null;
    if (b !== null && fin(p.width_m)) {
      // A gate: its posts across the direction its face points.
      const h = p.width_m / 2, ax = -Math.sin(b), ay = Math.cos(b);
      kids.push(svg("line", { x1: p.y_m - ay * h, y1: -(p.x_m - ax * h), x2: p.y_m + ay * h, y2: -(p.x_m + ax * h), stroke: ink, "stroke-width": 3 * u, "stroke-dasharray": dash, "stroke-linecap": "round" }));
    } else {
      kids.push(svg("circle", { cx: p.y_m, cy: -p.x_m, r: 4 * u, fill: "none", stroke: ink, "stroke-width": 1.5 * u, "stroke-dasharray": dash }));
    }
    if (b !== null) {
      const L = 14 * u;
      kids.push(svg("line", { x1: p.y_m, y1: -p.x_m, x2: p.y_m + L * Math.sin(b), y2: -(p.x_m + L * Math.cos(b)), stroke: ink, "stroke-width": u }));
    }
    kids.push(text(p.y_m + 6 * u, -p.x_m - 6 * u, p.measured ? p.name : `${p.name} (nominal)`, ink));
  }
  // What the cameras found, where the vehicle has it: filled, with how unsure it is. The course's own prop stays beside it.
  for (const t of O.seen || []) {
    if (!fin(t.x) || !fin(t.y)) continue;
    const ink = /red/.test(t.name) ? "#ff5a4a" : /yellow/.test(t.name) ? "#ffd23f" : /blue/.test(t.name) ? "#5a8dff" : /orange/.test(t.name) ? "#ff8a1f" : "var(--mb-teal)";
    kids.push(svg("circle", { cx: t.y, cy: -t.x, r: Math.max(fin(t.sd) ? t.sd : 0, 5 * u), fill: ink, opacity: 0.25 }));
    kids.push(svg("circle", { cx: t.y, cy: -t.x, r: 3.5 * u, fill: ink }, svg("title", {}, `${t.name}: seen in ${t.hits} pictures, +/- ${num(t.sd, 1)} m${t.mark ? `, ${t.mark}` : ""}`)));
    if (!props.some((p) => (p.name === t.name || p.class === t.name) && Math.hypot(p.x_m - t.x, p.y_m - t.y) < 60 * u)) kids.push(text(t.y + 7 * u, -t.x + 12 * u, t.name, ink));
  }
  // The way somebody drew, from the start: each leg with its metres, so it can be read off as a mission.
  const way = (O.way || C.path || []).filter(([x, y]) => fin(x) && fin(y));
  // Every kept way, faint, with its name where it ends; the one in hand is on top.
  for (const [name, w] of Object.entries(C.ways || {})) {
    if (w.length < 2 || JSON.stringify(w) === JSON.stringify(way)) continue;
    kids.push(svg("polyline", { points: swumCurve(w).map(([x, y]) => `${y},${-x}`).join(" "), fill: "none", stroke: "var(--mb-teal)", "stroke-width": 1.5 * u, opacity: 0.4 }));
    const [x, y] = w[w.length - 1];
    kids.push(text(y + 6 * u, -x, name, "var(--mb-teal)"));
  }
  if (way.length > 1) {
    kids.push(svg("polyline", { points: swumCurve(way).map(([x, y]) => `${y},${-x}`).join(" "), fill: "none", stroke: "var(--mb-teal)", "stroke-width": 3 * u, "stroke-linejoin": "round", "stroke-linecap": "round", opacity: 0.9 }));
    way.forEach(([x, y], i) => {
      kids.push(svg("circle", { cx: y, cy: -x, r: (i ? 3 : 5) * u, fill: "var(--mb-teal)" }));
      if (!i) return;
      const [a, b] = way[i - 1], far = Math.hypot(x - a, y - b);
      if (far > 40 * u) kids.push(text((y + b) / 2 + 5 * u, -(x + a) / 2, `${num(far, 1)} m`, "var(--mb-teal)"));
    });
  }
  if (here) {
    const ink = here.placed ? "var(--mb-amber)" : "var(--mb-red)";
    const tr = track.filter((p) => fin(p.x) && fin(p.y));
    if (tr.length > 1) kids.push(svg("polyline", { points: tr.map((p) => `${X(p)},${Y(p)}`).join(" "), fill: "none", stroke: here.placed ? "var(--mb-amber)" : "var(--mb-sea)", "stroke-width": 1.5 * u, "stroke-dasharray": here.placed ? `${3 * u},${2 * u}` : "" }));
    for (const f of fixes) {
      // A fix and, on the localization map, the correction it asked for:
      // from where the filter was to where the prop put it.
      if (O.rays && fin(f.fx) && fin(f.fy)) kids.push(svg("line", { x1: f.fy, y1: -f.fx, x2: f.y, y2: -f.x, stroke: "var(--mb-amber)", "stroke-width": u }));
      kids.push(svg("circle", { cx: f.y, cy: -f.x, r: 3 * u, fill: "none", stroke: "var(--mb-amber)", "stroke-width": u }));
    }
    if (fin(here.sigma) && here.sigma > 0) kids.push(svg("circle", { cx: here.y, cy: -here.x, r: here.sigma, fill: here.placed ? "none" : "rgba(255,42,20,0.08)", stroke: ink, "stroke-width": u, "stroke-dasharray": `${2 * u},${2 * u}` }));
    for (const v of O.vel || []) {
      if (!fin(v.vx) || !fin(v.vy)) continue;
      kids.push(svg("line", { x1: here.y, y1: -here.x, x2: here.y + 2 * v.vy, y2: -(here.x + 2 * v.vx), stroke: v.ink, "stroke-width": 1.5 * u, "stroke-linecap": "round" }));
      kids.push(svg("circle", { cx: here.y + 2 * v.vy, cy: -(here.x + 2 * v.vx), r: 1.5 * u, fill: v.ink }));
    }
    const headed = fin(here.yaw);
    const yaw = headed ? here.yaw : 0;
    const hull = [[10, 0], [-6, 5], [-3, 0], [-6, -5]].map(([f, r]) => {
      const n = here.x + u * (f * Math.cos(yaw) - r * Math.sin(yaw)), e = here.y + u * (f * Math.sin(yaw) + r * Math.cos(yaw));
      return `${e},${-n}`;
    });
    // No heading, no hull: a hull at 0 would point north, against "heading --".
    if (!headed) kids.push(svg("circle", { cx: here.y, cy: -here.x, r: 3 * u, fill: here.placed ? "none" : "var(--mb-red)", stroke: here.placed ? "var(--mb-amber)" : "var(--mb-d0)", "stroke-width": u }));
    else kids.push(svg("polygon", here.placed
      ? { points: hull.join(" "), fill: "none", stroke: "var(--mb-amber)", "stroke-width": 1.5 * u }
      : { points: hull.join(" "), fill: "var(--mb-red)", stroke: "var(--mb-d0)", "stroke-width": u }));
    if (here.placed) kids.push(text(here.y + 8 * u, -here.x + 12 * u, "by its start", "var(--mb-amber)"));
    if (target) kids.push(svg("line", { x1: here.y, y1: -here.x, x2: target.y, y2: -target.x, stroke: "var(--mb-red)", "stroke-width": u, "stroke-dasharray": `${4 * u},${3 * u}` }));
  }
  if (target) {
    // Drawn only for a tolerance that was given: a made-up radius reads as the arrival circle.
    const toleranced = fin(target.tol) && target.tol > 0;
    const r = toleranced ? target.tol : 0;
    if (toleranced) {
      kids.push(svg("circle", { cx: target.y, cy: -target.x, r, fill: "none", stroke: "var(--mb-red)", "stroke-width": 1.5 * u }));
      kids.push(svg("line", { x1: target.y - r, y1: -target.x, x2: target.y + r, y2: -target.x, stroke: "var(--mb-red)", "stroke-width": u }));
      kids.push(svg("line", { x1: target.y, y1: -target.x - r, x2: target.y, y2: -target.x + r, stroke: "var(--mb-red)", "stroke-width": u }));
    }
    kids.push(text(target.y + r + 3 * u, -target.x, "go_to", "var(--mb-red)"));
  }
  // The scale and north, where an operator looks for them.
  kids.push(svg("line", { x1: e1 - pad / 2 - step, y1: -n0 - pad / 3, x2: e1 - pad / 2, y2: -n0 - pad / 3, stroke: "var(--mb-ink-2)", "stroke-width": 2 * u }));
  kids.push(text(e1 - pad / 2, -n0 - pad / 3 - 4 * u, `${step} m`, "var(--mb-ink-2)", "end"));
  kids.push(text(e0 + pad / 2, -n1 + pad / 2 + 4 * u, "N  bearing 0", "var(--mb-ink-3)"));
  return svg("svg", { viewBox: `${e0} ${-n1} ${W} ${n1 - n0}`, preserveAspectRatio: "xMidYMid meet", class: "map" }, ...kids);
}

// The Map instruments' shared state: the course, the filter, where Arati
// started (for drawing it before the anchor), its track and its fixes.
const MAP_TOPICS = ["/arati/around", "/arati/batighor/course", "/arati/localization/state", "/arati/localization/fix", "/arati/doing"];
const rad = (d) => (fin(d) ? (d * Math.PI) / 180 : null);

const FLOW_CAL = "/arati/vision/downward/flow_calibration";
function foldMap(s, topic, m) {
  s.track = s.track || []; s.fixes = s.fixes || [];
  if (topic === "/arati/batighor/course") { try { s.course = JSON.parse(m.data); } catch { /* keep */ } }
  else if (topic === "/arati/around") { try { s.around = JSON.parse(m.data); s.aroundAt = heard(); } catch { /* keep */ } }
  // The flow's scale, whole: 'calibrated' or 'uncalibrated: <why>'. The flow
  // view's state panel clips it after a few words.
  else if (topic === FLOW_CAL) s.flowCal = m.data;
  else if (topic === "/arati/localization/state") {
    // A frame change (the anchor, or a filter restart) starts the track and
    // the start again: a track across it would join two frames.
    if (!s.loc || s.loc.frame !== m.frame) {
      s.track = []; s.fixes = [];
      s.start = m.frame === "pool" ? null : { x: 0, y: 0, yaw: rad(m.yaw_deg) || 0, by: "the filter's origin, heading when first seen" };
    }
    s.loc = m; s.lAt = heard();
    const p = mapPose(s);
    if (p) {
      const last = s.track[s.track.length - 1];
      if (!last || Math.hypot(last.x - p.x, last.y - p.y) > 0.02) s.track.push({ x: p.x, y: p.y, ox: m.x_m, oy: m.y_m, t: s.lAt });
      while (s.track.length && s.lAt - s.track[0].t > 10 * TRACK_S * 1000) s.track.shift();
    }
  } else if (topic === "/arati/localization/fix") {
    const p = m.point;
    if (p) {
      const was = mapPose(s);
      s.fixes.push({ x: p.x, y: p.y, fx: was ? was.x : NaN, fy: was ? was.y : NaN, t: heard() });
      if (s.fixes.length > 40) s.fixes.shift();
    }
  } else if (topic === "/arati/odom") { s.odom = m; s.odomAt = heard(); }
  // Flow publishes only an interval it accepted: a refused run is silence.
  else if (topic === "/arati/vision/downward/velocity") { s.flow = m; s.flowAt = heard(); }
  else { try { s.doing = JSON.parse(m.data); } catch { /* keep */ } }
}

// The run as the vehicle itself has it (/arati/around): the way it swam and what its cameras found, on the path's axes, turned into the
// pool by how the vehicle says the pool lies on them. Right for a page opened in the middle of a run, and there with no localization
// at all. Exported for the test.
function runInPool(a) {
  if (!a || !Array.isArray(a.pool) || !Array.isArray(a.here)) return null;
  const n = rad(a.pool[0]), c = Math.cos(n), k = Math.sin(n);
  const at = (x, y) => ({ x: c * (x - a.pool[1]) + k * (y - a.pool[2]), y: c * (y - a.pool[2]) - k * (x - a.pool[1]) });
  return {
    here: { ...at(a.here[0], a.here[1]), yaw: fin(a.here[2]) ? rad(a.here[2] - a.pool[0]) : null },
    track: (a.track || []).map(([x, y]) => at(x, y)),
    seen: (a.things || []).filter((t) => t.sure).map((t) => ({ ...at(t.x_m, t.y_m), name: t.name, sd: t.sd_m, hits: t.hits, mark: t.mark })),
  };
}

// Arati in the pool frame: the filter's, once anchored; else placed by its start.
function mapPose(s) {
  const loc = s.loc;
  if (!loc || !fin(loc.x_m) || !fin(loc.y_m)) return null;
  if (loc.anchored && loc.frame === "pool") return { x: loc.x_m, y: loc.y_m, yaw: rad(loc.yaw_deg), sigma: loc.sigma_xy_m, placed: false };
  const p = placeByStart({ x: loc.x_m, y: loc.y_m, yaw: rad(loc.yaw_deg) }, s.start);
  return p && { ...p, sigma: loc.sigma_xy_m, placed: true };
}

// A finger's line as the few points that say the same: none of those left out is further than `off` metres from it.
// Exported for the test.
function fewPoints(line, off) {
  if (line.length < 3) return line;
  const [a, b] = [line[0], line[line.length - 1]], L = Math.hypot(b[0] - a[0], b[1] - a[1]);
  let worst = 0, at = 0;
  for (let i = 1; i < line.length - 1; i++) {
    const [x, y] = line[i];
    const d = L > 1e-6 ? Math.abs((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) / L : Math.hypot(x - a[0], y - a[1]);
    if (d > worst) { worst = d; at = i; }
  }
  if (worst <= off) return [a, b];
  return [...fewPoints(line.slice(0, at + 1), off).slice(0, -1), ...fewPoints(line.slice(at), off)];
}

// The curve the board swims through the points: centripetal Catmull-Rom, as firmware control/path_leg.h and arati_control/line.py
// have it. Exported for the test.
function swumCurve(way, step = 12) {
  if (way.length < 2) return way;
  const mirror = (a, b) => [2 * a[0] - b[0], 2 * a[1] - b[1]], n = way.length;
  const p = [mirror(way[0], way[1]), ...way, mirror(way[n - 1], way[n - 2])], out = [];
  for (let i = 0; i + 3 < p.length; i++) {
    const q = p.slice(i, i + 4), t = [0];
    for (let k = 0; k < 3; k++) t.push(t[k] + Math.max(Math.sqrt(Math.hypot(q[k + 1][0] - q[k][0], q[k + 1][1] - q[k][1])), 1e-3));
    for (let k = 0; k < step; k++) {
      const u = t[1] + ((t[2] - t[1]) * k) / step;
      const mix = (a, b, l, r) => { const w = (u - t[l]) / (t[r] - t[l]); return [(1 - w) * a[0] + w * b[0], (1 - w) * a[1] + w * b[1]]; };
      const ab = mix(q[0], q[1], 0, 1), bc = mix(q[1], q[2], 1, 2), cd = mix(q[2], q[3], 2, 3);
      out.push(mix(mix(ab, bc, 0, 2), mix(bc, cd, 1, 3), 1, 2));
    }
  }
  return [...out, way[n - 1]];
}

const lineLength = (way) => { const c = swumCurve(way); return c.slice(1).reduce((sum, q, i) => sum + Math.hypot(q[0] - c[i][0], q[1] - c[i][1]), 0); };

// Which prop a finger means: the nearest one within `reach` metres. Exported for the test.
function propAt(course, at, reach) {
  let best = null, near = reach;
  for (const p of (course && course.props) || []) {
    const d = Math.hypot(p.x_m - at[0], p.y_m - at[1]);
    if (d < near) { near = d; best = p.name; }
  }
  return best;
}

// The course as it is being changed: what a finger holds is drawn where the finger is.
function beingEdited(s) {
  const c = s.course, hold = s.hold;
  if (!c || !hold) return c;
  const known = [...(c.props || []), ...(c.unplaced || [])].find((p) => p.name === hold.name) || { name: hold.name };
  return { ...c, unplaced: (c.unplaced || []).filter((p) => p.name !== hold.name),
    props: [...(c.props || []).filter((p) => p.name !== hold.name), { ...known, measured: false, x_m: hold.at[0], y_m: hold.at[1] }] };
}

// Moving props and drawing the way, with a finger, a pen or a mouse. The buttons are built once; the map under them is drawn
// again many times a second, so the pointer is listened to on the box around it.
const REACH_PX = 34, OFF_LINE_M = 0.12;
function mapTools(s, redraw) {
  s.mode = "";
  const say = el("span", { class: "note" }, "");
  const send = async (cmd, fields, op = "map") => {
    const who = readName();
    if (!who) { say.textContent = "type your name first (Keys, or the Control Center)"; return false; }
    try {
      const res = await callAny("/arati/batighor/operate", { who, op, cmd, fields_json: JSON.stringify(fields), mission: "", confirms: [] });
      say.textContent = res.message;
      return res.ok;
    } catch (e) { say.textContent = `not done: ${e.message || e}`; return false; }
  };
  const buttons = [["props", "Move props", "drag a prop to where it stands"], ["way", "Draw the way", "draw from the start with one stroke"]]
    .map(([mode, words, hint]) => el("button", { class: "tool", onclick: () => {
      s.mode = s.mode === mode ? "" : mode; s.view = null; s.pick = null;
      say.textContent = s.mode ? hint : "";
      buttons.forEach((b, i) => b.classList.toggle("on", s.mode === ["props", "way"][i]));
      redraw();
    } }, words));
  const clear = el("button", { class: "tool", onclick: () => send("path", { points: [] }) }, "Clear the way");
  // A way gets a name, and is swum from here: the same `follow` a mission calls. It moves the hull, so it is asked twice.
  const named = el("input", { class: "wayname", placeholder: "name", maxlength: 24, "aria-label": "name of the way" });
  const which = () => named.value.trim().toLowerCase();
  const keep = el("button", { class: "tool", onclick: () => {
    const way = (s.course && s.course.path) || [];
    if (!which()) say.textContent = "write a name beside this button first";
    else if (way.length < 2) say.textContent = "draw a way first";
    else send("path", { points: way, name: which() });
  } }, "Keep it as");
  let sure = 0;
  const swim = el("button", { class: "tool", onclick: () => {
    const way = which() || "drawn";
    if (Date.now() - sure > 4000) { sure = Date.now(); say.textContent = `press again to swim '${way}' now`; return; }
    sure = 0;
    send("follow", { way }, "command");
  } }, "Swim it");
  s.send = send;
  s.say = (words) => { say.textContent = words; };
  return el("div", { class: "row maptools" }, ...buttons, clear, keep, named, swim, say);
}

function mapPointer(s, box, redraw) {
  const spot = (ev) => {
    const map = box.querySelector("svg.map"), M = map && map.getScreenCTM();
    if (!M) return null;
    const p = new DOMPoint(ev.clientX, ev.clientY).matrixTransform(M.inverse());
    return { at: [-p.y, p.x], m: 1 / M.a };             // north, east; metres to a screen pixel
  };
  const stillView = () => {
    const v = box.querySelector("svg.map").viewBox.baseVal;
    s.view = { e0: v.x, e1: v.x + v.width, n0: -(v.y + v.height), n1: -v.y };
  };
  box.addEventListener("pointerdown", (ev) => {
    if (!s.mode || !ev.target.closest || !ev.target.closest("svg.map")) return;
    const p = spot(ev);
    if (!p) return;
    const name = s.mode === "props" ? s.pick || propAt(s.course, p.at, REACH_PX * p.m) : null;
    if (s.mode === "props" && !name) return;
    ev.preventDefault();
    stillView();
    box.setPointerCapture(ev.pointerId);
    if (name) s.hold = { name, at: p.at }; else s.stroke = [[0, 0], p.at];
    s.finger = ev.pointerId;
    redraw();
  });
  box.addEventListener("pointermove", (ev) => {
    if (s.finger !== ev.pointerId) return;
    const p = spot(ev);
    if (!p) return;
    if (s.hold) s.hold.at = p.at;
    else if (s.stroke) { const last = s.stroke[s.stroke.length - 1]; if (Math.hypot(p.at[0] - last[0], p.at[1] - last[1]) > 3 * p.m) s.stroke.push(p.at); }
    redraw();
  });
  const end = async (ev, keep) => {
    if (s.finger !== ev.pointerId) return;
    s.finger = null;
    const { hold, stroke } = s;
    if (keep && hold) { s.pick = null; await s.send("place", { prop: hold.name, x: +hold.at[0].toFixed(2), y: +hold.at[1].toFixed(2) }); }
    else if (keep && stroke) await s.send("path", { points: fewPoints(stroke, OFF_LINE_M).map((q) => q.map((v) => +v.toFixed(2))) });
    // Until the course comes back changed, a second at most, the finger's own picture stays.
    setTimeout(() => { if (s.hold === hold) s.hold = null; if (s.stroke === stroke) s.stroke = null; s.view = null; redraw(); }, keep ? 1500 : 0);
  };
  box.addEventListener("pointerup", (ev) => end(ev, true));
  box.addEventListener("pointercancel", (ev) => end(ev, false));
  // A prop with no place yet: tap its name, then the map.
  box.addEventListener("click", (ev) => {
    const chip = ev.target.closest && ev.target.closest("[data-prop]");
    if (!chip) return;
    s.pick = s.pick === chip.dataset.prop ? null : chip.dataset.prop;
    if (s.say) s.say(s.pick ? `touch the map where ${s.pick} stands` : "");
    redraw();
  });
}

function drawMap(s, forLocalization) {
  const c = beingEdited(s), loc = s.loc;
  if (!c) return [el("div", { class: "note" }, "waiting for /arati/batighor/course (latched; it comes a few seconds after connecting). Still empty: is Batighor's course node running (batighor:=true)?")];
  const now = s.doing && s.doing.now;
  const f = now && now.verb === "go_to" ? now.fields || {} : null;
  const target = f && fin(f.x_m) && fin(f.y_m) ? { x: f.x_m, y: f.y_m, tol: f.tolerance_m } : null;
  const pose = mapPose(s);
  // The filter's last word stays drawn, said to be old: never "anchored" from silence.
  const silent = loc && ageS(s.lAt) > FRESH_S;
  const anchored = pose && !pose.placed && !silent;
  const run = !forLocalization && ageS(s.aroundAt) <= FRESH_S ? runInPool(s.around) : null;
  const out = [el("div", { class: "row" },
    el("b", {}, c.course || "no course"), el("span", { class: "note" }, c.from === "mission" ? "from the mission" : "from the deck"),
    run ? el("span", { class: "live" }, `as the vehicle has it: ${run.seen.length} seen`)
      : !loc ? el("span", { class: "stale" }, "no localization")
      : silent ? el("span", { class: "stale" }, `localization silent ${num(ageS(s.lAt), 0)} s: last position drawn`)
      : anchored ? el("span", { class: "live" }, "anchored in the pool")
        : el("span", { class: "warn" }, `not anchored: drawn by its start (${s.start ? s.start.by : "--"})`))];
  if (c.error) { out.push(el("div", { class: "err" }, c.error)); return out; }
  const vel = [];
  if (forLocalization && pose && fin(pose.yaw)) {
    // Body-frame velocities (FRD), turned into the pool by the drawn heading.
    const turn = (vx, vy) => ({ vx: Math.cos(pose.yaw) * vx - Math.sin(pose.yaw) * vy, vy: Math.sin(pose.yaw) * vx + Math.cos(pose.yaw) * vy });
    const ot = ageS(s.odomAt) <= 1 && s.odom && s.odom.twist && s.odom.twist.twist && s.odom.twist.twist.linear;
    if (ot) vel.push({ ...turn(ot.x, ot.y), ink: "var(--mb-sea)" });
    const ft = ageS(s.flowAt) <= 1 && s.flow && s.flow.twist && s.flow.twist.twist && s.flow.twist.twist.linear;
    if (ft) vel.push({ ...turn(ft.x, ft.y), ink: "var(--mb-teal)" });
  }
  const map = poolMap(c, run ? { ...run.here, sigma: null, placed: false } : pose, run ? run.track : s.track || [], run ? [] : s.fixes || [], target,
    { rays: forLocalization, vel, px: s.mapPx, view: s.view, way: s.stroke && fewPoints(s.stroke, OFF_LINE_M), seen: run ? run.seen : [] });
  if (map && s.mode) map.classList.add("edit");
  if (s.mode === "props" && (c.unplaced || []).length) {
    out.push(el("div", { class: "row" }, el("span", { class: "note" }, "no place yet:"),
      ...c.unplaced.map((p) => el("button", { class: s.pick === p.name ? "tool on" : "tool", "data-prop": p.name }, p.name.replace(/_/g, " ")))));
  }
  out.push(map || el("div", { class: "note" }, "nothing placed yet: survey the pool (course_survey --corner, --prop, --floor)"));
  const un = c.unplaced || [];
  const at = run ? { ...run.here } : pose;
  const where = at ? `${num(at.x, 2)}, ${num(at.y, 2)} m  heading ${num(fin(at.yaw) ? (((at.yaw * 180) / Math.PI) + 360) % 360 : NaN, 0)} deg` : "--";
  const lastFix = (s.fixes || []).at(-1);
  const rows = [
    ["position", run || anchored ? where : pose ? `${where} (${silent ? "old" : "by its start"})` : "--", run || anchored ? "live" : "warn"],
    ["filter frame", loc ? `${loc.frame || "--"}  ${num(loc.x_m, 2)}, ${num(loc.y_m, 2)} m` : "--"],
    ["sigma", loc ? `${num(loc.sigma_xy_m, 2)} m  yaw ${num(loc.sigma_yaw_deg, 1)} deg` : "--"],
    ["usable", !loc || silent ? "--" : loc.usable ? "yes" : `no: ${loc.reason || "--"}`, loc && !silent && loc.usable ? "live" : "warn"],
    ["aiding", loc ? loc.aiding || "--" : "--"],
    ["going to", target ? `${num(target.x, 2)}, ${num(target.y, 2)} m within ${num(target.tol, 2, " m")}` : "--", target ? "live" : ""],
  ];
  if (forLocalization) {
    rows.push(["flow scale", s.flowCal || "--", s.flowCal === "calibrated" ? "live" : s.flowCal ? "warn" : ""],
      ["arrows", "2 s ahead: filter (sea), flow (teal); none while its source is silent", ageS(s.flowAt) > 1 ? "warn" : ""],
      ["last fix", lastFix ? `moved the estimate ${num(Math.hypot(lastFix.x - lastFix.fx, lastFix.y - lastFix.fy), 2, " m")}, ${num(ageS(lastFix.t), 0)} s ago` : "none yet"],
      ["motion", loc ? loc.motion || "--" : "--"],
      ["input ages", loc ? `imu ${num(loc.imu_age_s, 2)}  depth ${num(loc.depth_age_s, 2)}  flow ${num(loc.flow_age_s, 2)} s` : "--"]);
  } else {
    rows.push(["placed", `${(c.props || []).length} props, ${(c.props || []).filter((p) => !p.measured).length} of them nominal`],
      ["the way", (c.path || []).length > 1 ? `arati.follow('drawn')  ${num(lineLength(c.path), 1)} m, ${c.path.length - 1} points` : "none drawn"],
      ["kept", Object.entries(c.ways || {}).map(([n, w]) => `${n} ${num(lineLength(w), 1)} m`).join(", ") || "none"],
      ["unplaced", un.length ? un.map((p) => p.name).join(", ") : "none", un.length ? "warn" : ""],
      ["pool", `depth ${num(c.pool && c.pool.depth_m, 2, " m")}  tile ${num(c.pool && c.pool.tile_m, 3, " m")}  floor stop ${num(c.pool && c.pool.shield_max_depth_m, 2, " m")}`],
      // A blank venue holds every mission back (flow has no floor): say how to fill it.
      ...(c.pool && c.pool.depth_m == null && !(c.pool.floor || []).length
        ? [["blank venue", "no floor, so flow refuses every interval: at the pool, `ros2 run arati_localization course_survey`", "warn"]] : []),
      ["file", c.source || "--"]);
  }
  out.push(kv(...rows));
  return out;
}

// Built once above the redrawn part, so a click is never lost to a redraw:
// the operator says "Arati is at the start now, facing the gate".
function startControl(s, done) {
  const b = el("button", {
    title: "Arati sits in the starting zone, facing bearing 0 (the gate): draw it from here until it anchors",
    onclick: () => {
      const loc = s.loc;
      if (!loc || !fin(loc.x_m)) return;
      s.start = { x: loc.x_m, y: loc.y_m, yaw: rad(loc.yaw_deg) || 0, by: `set by the operator ${new Date().toLocaleTimeString()}` };
      s.track = [];
      done();
    },
  }, "At the start now");
  return el("div", { class: "row" }, b, el("span", { class: "note" }, "before the anchor, Arati is drawn from where it started"));
}

// Seconds as "1:05", the way a run clock reads.
const clock = (s) => (fin(s) ? `${s < 0 ? "-" : ""}${Math.floor(Math.abs(s) / 60)}:${String(Math.floor(Math.abs(s) % 60)).padStart(2, "0")}` : "--");
const STATE_CLASS = { running: "live", done: "ok", refused: "warn", canceled: "warn", failed: "err", abandoned: "warn" };
const fieldsText = (f) => Object.entries(f || {}).map(([k, v]) => `${k}=${v === null ? "--" : typeof v === "number" ? +v.toFixed(3) : v}`).join("  ");

// The mission's lines, numbered, the running one marked and scrolled to once
// each time it moves. Pure but for that one scroll; exported for the test.
function missionText(s) {
  if (!s.src) return [el("div", { class: "note" }, "no /arati/mission/source: the runner publishes the mission's text when one starts")];
  const live = ageS(s.aliveAt) < MISSION_ALIVE_S && s.missionName === s.src.name;
  const at = s.at && s.at.line;
  const file = String(s.src.file || "").split("/").pop();
  const head = el("div", { class: "row pin" }, el("b", { class: live ? "live" : "" }, s.src.name),
    el("span", { class: "note" }, `${file}${live ? "" : ", ended"}`),
    at ? el("span", { class: live ? "live" : "" }, `line ${at} sent ${s.at.cmd}, ${num(ageS(s.at.t), 0)} s ago`)
      : el("span", { class: "note" }, "no verb sent yet"));
  let mark = null;
  const rows = s.lines.map((tx, i) => {
    const n = i + 1;
    const r = el("div", { class: `ln${n === at ? " now" : ""}${n === s.src.first_line ? " entry" : ""}` },
      el("span", { class: "no" }, String(n)), el("span", { class: "tx" }, tx || " "));
    if (n === at) mark = r;
    return r;
  });
  const key = at ? `${at}@${s.at.t}` : `entry@${s.src.first_line}`;
  if (s.scrolled !== key && typeof requestAnimationFrame === "function") {
    s.scrolled = key;
    const target = mark || rows[Math.max(0, (s.src.first_line || 1) - 1)];
    requestAnimationFrame(() => target && target.scrollIntoView && target.scrollIntoView({ block: "center" }));
  }
  return [head, el("div", { class: "code" }, ...rows)];
}

function kv(...pairs) {
  return el("div", { class: "kv" }, ...pairs.flatMap(([k, v, cls]) => [el("span", {}, k), el("span", cls ? { class: cls } : {}, v)]));
}

// `filter` keeps the rows naming it; a leading "!" keeps every other row.
function healthRows(rows, filter) {
  const not = filter.startsWith("!"), key = not ? filter.slice(1) : filter;
  const shown = rows.filter((r) => !key || r.name.includes(key) !== not)
    .sort((a, b) => (b.level - a.level) || a.name.localeCompare(b.name));
  return shown.length
    // The level in words in its own column: colour alone left the six
    // unknown rows looking exactly like the good ones (2026-11-23).
    ? el("div", { class: "health" }, ...shown.flatMap((r) => {
      const lvl = LEVEL[Math.min(r.level, 3)] || "stale";
      return [
        el("i", { class: `lvl ${lvl}` }, LEVEL_WORD[lvl]),
        el("span", { class: "name" }, r.name.replace(/^arati: /, "")),
        el("span", { class: r.level ? lvl : "", title: r.message }, r.message)];
    }))
    : el("div", { class: "note" }, "no /diagnostics rows yet: the manager grades health once it runs");
}

// The rows as of `now`. A dead manager's last green stayed green: a row not
// repeated for HEALTH_STALE_S reads unknown, with its age and its last word.
// Exported for the test.
function healthNow(s, now) {
  return (s.health || []).map((r) => {
    const age = (now - (r.at || 0)) / 1000;
    return age > HEALTH_STALE_S ? { ...r, level: 3, message: `silent ${num(age, 0)} s (last: ${r.message})` } : r;
  });
}
// The manager is heard while any of its rows is fresh: what a latched
// record of its own (/arati/doing) is current by.
const managerHeard = (s, now) => (s.health || []).some((r) => (now - (r.at || 0)) / 1000 <= HEALTH_STALE_S);

function foldDiagnostics(s, m) {
  s.health = s.health || [];
  for (const st of m.status || []) {
    const i = s.health.findIndex((h) => h.name === st.name);
    const parsed = Number(st.level);
    // A level that does not parse is unknown (3), not dropped from the count.
    const row = { name: st.name, level: typeof st.level === "number" ? st.level : Number.isFinite(parsed) ? parsed : 3, message: st.message, at: heard() };
    if (i < 0) s.health.push(row); else s.health[i] = row;
  }
}

// The Vehicle card's content, centred in its panel by `.vehicle`. Under the
// state, the board lines an operator checks before arming, graded by the
// manager (/diagnostics): absent means not graded yet, never fine.
// A named board channel, or null when absent or older than 2 s (the Link panel's rule).
function hullNamed(link, name) {
  const n = ((link && link.named) || []).find((x) => x.name === name);
  return n && n.age_s <= 2 && Number.isFinite(n.value) ? n.value : null;
}
const HULL_TREND_S = 600;
// Ten minutes of HULL_DKPA as a line, zero marked; a flat line is a sealed hull.
function hullTrend(pts) {
  if (pts.length < 2) return el("div", { class: "note" }, "trend: waiting for readings");
  const t0 = pts[0][0], t1 = pts[pts.length - 1][0], vs = pts.map((p) => p[1]);
  const span = Math.max(0.5, ...vs.map(Math.abs));
  const W = 300, H = 54, x = (t) => (W * (t - t0)) / Math.max(1, t1 - t0), y = (d) => H / 2 - (H / 2 - 3) * (d / span);
  const ns = "http://www.w3.org/2000/svg", svg = document.createElementNS(ns, "svg");
  svg.setAttribute("viewBox", `0 0 ${W} ${H}`); svg.setAttribute("style", "width:100%;height:54px;display:block");
  const line = (d, stroke, dash) => { const p = document.createElementNS(ns, "path"); p.setAttribute("d", d); p.setAttribute("fill", "none");
    p.setAttribute("stroke", stroke); p.setAttribute("stroke-width", "1.5"); if (dash) p.setAttribute("stroke-dasharray", dash); svg.appendChild(p); };
  line(`M0 ${y(0)} H${W}`, "var(--mb-rule-lit)", "3 3");
  line(pts.map((p, i) => `${i ? "L" : "M"}${x(p[0]).toFixed(1)} ${y(p[1]).toFixed(1)}`).join(" "), "var(--mb-teal)");
  // Sealed air gains about 0.3 kPa per degree C near 101 kPa (p/T at 300 K),
  // so warming electronics or cooling in the pool move this line with no
  // leak: HULL_C, the same BME280's air temperature, sits in the rows below
  // (srot_power_subsystem #4, srot-control-board #213).
  return el("div", {}, svg, el("div", { class: "note" }, `change since sealed, last ${num((t1 - t0) / 60000, 1)} min, scale ±${num(span, 2)} kPa`),
    el("div", { class: "note" }, "heat moves it too: about 0.3 kPa per \u00b0C of the air inside. Re-zero after sealing; a leak is a slope the air temperature does not explain"));
}
const BOARD_LINES = [["link", "board_link"], ["leak", "leak"], ["kill line", "thruster_power"],
  ["barometer", "barometer"], ["heading ref", "heading_ref"], ["safety latch", "safety_latch"]];

function vehicleBody(s, v, h, below) {
  // The manager names each row "arati: <line>".
  const rows = healthNow(s, Date.now());
  const graded = (key) => rows.find((r) => r.name === key || r.name.endsWith(`: ${key}`));
  const board = BOARD_LINES.map(([label, key]) => {
    const r = graded(key);
    if (!r) return [label, "--", "stale", "not graded yet"];
    const lvl = LEVEL[Math.min(r.level, 3)];
    // A good line says "ok"; only a line with something to say spends the room.
    // One word a line, the manager's sentence on hover (Health has it whole).
    const word = LEVEL_WORD[lvl];
    return [label, word, lvl === "ok" ? "good" : lvl, r.message];
  });
  return [
    el("div", { class: "row" },
      ageS(s.at) > FRESH_S
        ? el("span", { class: "warn" }, `${v.armed ? "ARMED" : "disarmed"}, ${num(ageS(s.at), 0)} s old`)
        : el("span", { class: v.armed ? "armed" : "ok" }, v.armed ? "ARMED" : "disarmed"),
      el("span", {}, v.mode || "--"),
      h.mission && el("span", { class: "live" }, `mission ${h.mission}`)),
    el("div", { class: "row gauges" },
      compass(v.yaw_deg), depthGauge(below, 3),
      el("div", { class: "readouts" },
        el("span", { class: "big" }, num(below, 2), el("span", { class: "unit" }, "m deep")),
        el("span", { class: "big" }, num(v.yaw_deg, 0), el("span", { class: "unit" }, "deg")),
        el("span", { class: "big" }, num(v.battery_voltage, 1), el("span", { class: "unit" }, "V")))),
    kv(ageS(s.aliveAt) < MISSION_ALIVE_S ? ["mission", `running ${s.missionName || ""}`, "live"] : ["mission", "none"],
      ["here", (h.here || []).join(", ") || "nobody"], ["state age", `${num(ageS(s.at), 1)} s`, ageS(s.at) > 2 ? "warn" : ""],
      // Silence is "no order", never a default (node_vision._publish_flare_order).
      ["flare order", s.flare ? (s.flare.colours || []).join("-") : "none latched", s.flare ? "live" : ""]),
    el("div", { class: "rule" }, "board"),
    // One cell per line, label and word together: cells wrap whole, so a
    // narrow card shows fewer per row and never cuts a word.
    el("div", { class: "board" }, ...board.map(([k, val, cls, full]) =>
      el("span", { class: "cell", title: full }, el("span", {}, k), el("b", { class: cls || "" }, val)))),
  ];
}

// How late this screen is: arrival here minus the time Kutum's bridge took the
// vehicle state (Lichtblick's receiveTime; the state's header stamp only when
// there is none). The header is the board's capture time, which is data age,
// not this screen's; on 2026-11-23 the strip read a steady 0.56 s from it
// while a raw socket in the same page read 17 ms. foxglove_bridge
// sends a client its messages in arrival order; when the pictures outrun the
// link, every message waits behind them, each still arriving, each seconds
// old, so a gap between arrivals cannot see it (2026-11-23). Arrival minus
// stamp is that wait plus the two clocks' offset; the least of it over the
// last minute is the offset plus the link's own latency, so the difference
// is the queue. A lag that lasts longer than the window becomes the new
// floor and reads 0: a minute is longer than any queue the bridge holds.
// So an offset that moves by more than the window is a clock step, not a
// queue: Kutum's clock corrected mid-session, a bag looping, or the bridge
// switched onto a bag's clock. That starts the window again. Without it a
// replay read 16687.7 s of lag on 2026-12-16 and cut every screen's
// video to a quarter for the minute it took the step to age out.
// Exported for the test.
const LAG_WINDOW_MS = 60000;
function noteLag(s, at, stamp) {
  if (!stamp || !fin(stamp.sec)) return;
  const off = at - (stamp.sec * 1000 + (stamp.nanosec ?? stamp.nsec ?? 0) / 1e6);
  if (!fin(off)) return;
  let w = (s.lagWin = (s.lagWin || []).filter(([t]) => at - t <= LAG_WINDOW_MS));
  if (w.length && w.some(([, o]) => Math.abs(off - o) > LAG_WINDOW_MS)) w = s.lagWin = [];
  w.push([at, off]);
  let least = Infinity;
  for (const [, o] of w) least = Math.min(least, o);
  s.lag = (off - least) / 1000;
}

// When a screen reports its lag to Kutum: every 2 s, and not in its first
// 15 s, while a page that has just loaded lags as every panel mounts; one new
// screen must not cut every screen's video for the half minute it takes to
// climb back. Exported for the test.
const REPORT_MS = 2000, WARM_MS = 15000;
// This page's own short id, so the crew's log and every strip can say which
// screen cut the shared video; the operator closes that one.
const SCREEN = Math.floor(Math.random() * 0x10000).toString(16).padStart(4, "0");
// The shared video's scale, and which screen cut it: "this screen" when it
// was this one, so the operator knows which to close.
function videoWords(scale, by, me = SCREEN) {
  if (!fin(scale)) return "video --";
  if (scale >= 1 || !by) return `video x${scale}`;
  return `video x${scale} set by ${by === me ? "this screen" : `screen ${by}`}`;
}

function shouldReport(s, now) {
  // A lag frozen at the state's last arrival is not this screen's lag now.
  if (!fin(s.lag) || !(now - (s.vAt || 0) <= FRESH_S * 1000)) return false;
  if (!fin(s.mountAt)) s.mountAt = now;
  if (now - s.mountAt < WARM_MS || now - (s.lagSent || -Infinity) < REPORT_MS) return false;
  s.lagSent = now;
  return true;
}

// A link's quality as four bars, from the number that says it: three
// thresholds, at or under the first is four bars, over the last is one; no
// number is no bars, never four. Lag in seconds (the strip's warn at 0.5 and
// error at 2 are the second and third edges); the board's drops in percent
// (warn over 1). Exported for the test.
const LAG_BARS = [0.15, 0.5, 2], DROP_BARS = [0.1, 0.5, 1];
function signalBars(x, edges) {
  if (!fin(x)) return 0;
  return 4 - edges.filter((e) => x > e).length;
}

// One status cell: its name, its value, and, for a link, the bars.
function statusCell([k, val, lvl, bars]) {
  const meter = bars === undefined ? null
    : el("i", { class: `sig s${bars}`, title: `${bars} of 4` }, el("span"), el("span"), el("span"), el("span"));
  return el("div", { class: `cell ${lvl}` }, el("small", {}, k), el("b", {}, meter, val));
}

// The strip's fold, and what every strip does each draw besides its cells:
// mark the console's tabs, and report this screen's lag to Kutum, which
// sets the viewers' video for the slowest screen (link.py). Whichever strip
// a console carries (Status, or Watch on the pilot console) does both: a
// console with neither had no tab marks and never reported its lag.
function statusFold(s, topic, m) {
  if (topic === "/arati/state") { s.v = m; s.vAt = heard(); noteLag(s, heard(), sent() || (m.header && m.header.stamp)); }
  else if (topic === "/arati/batighor/operate_state") { try { const h = JSON.parse(m.data); s.video = h.video; s.videoBy = h.video_by || ""; } catch { /* keep */ } }
  else if (topic === "/arati/mission_alive") { s.missionName = m.data; s.aliveAt = heard(); }
  else if (topic === "/arati/mission/task") { try { s.task = JSON.parse(m.data); } catch { /* keep */ } }
  else if (topic === "/arati/doing") { try { s.doing = JSON.parse(m.data); } catch { /* keep */ } }
  else if (topic === "/diagnostics") foldDiagnostics(s, m);
  else if (topic === "/arati/localization/state") { s.loc = m; s.locAt = heard(); }
  else if (topic === "/arati/board_link") { s.link = m; s.linkAt = heard(); }
  else {
    const c = CAMERAS.find((x) => topic === lockTopic(x));
    if (c) { s.locks = s.locks || {}; s.locks[c] = { m, at: heard() }; }
  }
}

function statusDuties(s, tabs) {
  if (typeof callAny === "function" && shouldReport(s, Date.now())) {
    callAny("/arati/batighor/operate", { who: "", op: "link", cmd: "", mission: "", confirms: [],
      fields_json: JSON.stringify({ lag_s: Math.round(s.lag * 1000) / 1000, screen: SCREEN }) }).catch(() => { /* nobody listens */ });
  }
  if (typeof document !== "undefined" && document.querySelectorAll) {
    for (const tab of document.querySelectorAll('[data-testid="toolbar-tab"]')) {
      const lvl = tabs[tab.getAttribute("title")] || "";
      if (tab.dataset.mb !== lvl) tab.dataset.mb = lvl;
    }
  }
}

const STATUS_TOPICS = ["/arati/state", "/arati/mission_alive", "/arati/mission/task", "/arati/doing", "/diagnostics",
  "/arati/localization/state", "/arati/board_link", "/arati/batighor/operate_state"];
// What the pilot console's strip keeps: the rest is on Vitals, below.
const WATCH_CELLS = ["mission", "verb", "lock", "link", "to kutum"];

// A camera's caption, from the overlay's `<camera>/hud` (overlay.caption):
// what the strip under the picture says. Pure: exported for the test. The
// rate's last half minute is kept for the sparkline; a caption older than
// CAPTION_STALE_S is the overlay gone quiet, said, never the last word kept
// as if current.
const CAPTION_STALE_S = 3, RATE_KEEP_S = 30;
const CAPTION_WORDS = {
  running: "detecting", paused: "paused", silent: "silent", none: "no detector", unread: "silent",
};
function captionOf(s, cam, now) {
  const c = s.caps && s.caps[cam];
  if (!c) return { cam, state: "unheard", word: "no overlay", level: "stale", rates: [] };
  const ageS = (now - c.at) / 1000;
  const rates = (c.rates || []).filter(([t]) => now - t <= RATE_KEEP_S * 1000);
  if (ageS > CAPTION_STALE_S) {
    return { cam, state: "stale", word: `overlay silent ${num(ageS, 0)} s`, level: "stale", model: c.m.model, rates };
  }
  const m = c.m;
  const level = m.alarm ? "err" : m.state === "paused" ? "warn" : "ok";
  const why = m.state === "paused" ? `${num(m.silent_s, 0)} s, runs when a mission asks`
    : m.state === "running" ? "" : m.state === "none" ? "nothing publishes its detections"
      : `${num(m.silent_s, 0)} s, NOT paused`;
  return { cam, state: m.state, word: CAPTION_WORDS[m.state] || m.state, level, why, model: m.model || "",
    size: m.size ? `${m.size[0]}x${m.size[1]}` : "--", rate: m.rate_hz, late: m.late_ms, rates };
}

function foldCaption(s, m, cam, at) {
  let c;
  try { c = JSON.parse(m.data); } catch { return; }
  s.caps = s.caps || {};
  const was = s.caps[cam] || { rates: [] };
  const rates = was.rates.filter(([t]) => at - t <= RATE_KEEP_S * 1000);
  if (fin(c.rate_hz)) rates.push([at, c.rate_hz]);
  else if (c.state !== "running") rates.push([at, 0]);
  s.caps[cam] = { m: c, at, rates };
}

// The rate's last half minute as a line, on its own peak; nothing heard,
// nothing drawn.
function rateSpark(rates, now) {
  if (rates.length < 2) return null;
  const peak = Math.max(1, ...rates.map(([, r]) => r));
  const pts = rates.map(([t, r]) => `${num(100 - (now - t) / (RATE_KEEP_S * 10), 1)},${num(18 - 16 * r / peak, 1)}`);
  const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
  svg.setAttribute("viewBox", "0 0 100 20");
  svg.setAttribute("preserveAspectRatio", "none");
  svg.setAttribute("class", "spark");
  const line = document.createElementNS("http://www.w3.org/2000/svg", "polyline");
  line.setAttribute("points", pts.join(" "));
  svg.append(line);
  return svg;
}

function captionStrip(g, now) {
  const chip = (k, v) => el("span", { class: "chip" }, el("small", {}, k), el("b", {}, v));
  return el("div", { class: `cap ${g.level}` },
    el("span", { class: "cam" }, el("i", { class: "eye" }), g.cam),
    el("span", { class: "state" }, el("i", { class: "dot" }), g.word.toUpperCase(),
      g.why ? el("em", {}, g.why) : null),
    g.model !== undefined ? chip("model", g.model || "none named") : null,
    g.state === "running" ? chip("rate", `${num(g.rate, 0)} Hz`) : null,
    g.state === "running" ? chip("behind", `${num(g.late, 0)} ms`) : null,
    typeof document !== "undefined" ? rateSpark(g.rates, now) : null,
    g.size ? chip("frame", g.size) : null);
}

// -- the table -----------------------------------------------------------

// The status strip's cells and the console's tab marks, from one fold. Pure:
// exported for the test. A level is "" (nothing to say), "ok", "live" (it is
// happening: armed, a mission running, a lock held), "warn" or "err".
function statusOf(s, now) {
  const age = (t) => (t ? (now - t) / 1000 : Infinity);
  const v = s.v, cells = [], tabs = {};
  const fresh = v && age(s.vAt) < 2;
  // Gone quiet: the last word stays, with its age, as a warning. A starved
  // link (pictures filling a slow deck connection) showed a calm "disarmed"
  // while nothing had arrived for seconds (2026-11-23).
  const armedWord = !v ? "--" : v.armed ? "ARMED" : "disarmed";
  cells.push(["vehicle", v && !fresh ? `${armedWord}  ${num(age(s.vAt), 1)} s old` : armedWord,
    !v ? "stale" : !fresh ? "warn" : v.armed ? "armed" : "ok"]);
  cells.push(["mode", v ? v.mode || "--" : "--", ""]);
  cells.push(["depth", v && fin(v.depth_m) ? `${num(-v.depth_m, 2)} m deep` : "--", ""]);
  cells.push(["heading", v ? `${num(v.yaw_deg, 0)} deg` : "--", ""]);
  cells.push(["battery", v ? `${num(v.battery_voltage, 1)} V` : "--", ""]);
  const running = age(s.aliveAt) < MISSION_ALIVE_S;
  const task = s.task && running ? ` / ${s.task.task || s.task.name || ""}` : "";
  cells.push(["mission", running ? `${s.missionName || "running"}${task}` : "none", running ? "live" : ""]);
  const doing = s.doing && s.doing.now;
  // /arati/doing is latched, sent on change: current only while the manager is heard.
  const heardMgr = managerHeard(s, now);
  cells.push(["verb", !s.doing ? "--" : !heardMgr ? `${doing ? doing.verb : "idle"}, manager silent` : doing ? doing.verb : "idle",
    !s.doing ? "stale" : !heardMgr ? "warn" : doing ? "live" : ""]);
  const rungs = CAMERAS.map((c) => [c, s.locks && age(s.locks[c] && s.locks[c].at) < 2 ? rungOf(s.locks[c].m).rung : null]);
  const held = rungs.filter(([, r]) => r && r !== "lost");
  cells.push(["lock", held.length ? held.map(([c, r]) => `${c} ${r}`).join("  ") : rungs.every(([, r]) => r) ? "lost" : "--", held.length ? "live" : ""]);
  const loc = s.loc && age(s.locAt) < 2 ? s.loc : null;
  const anchored = loc && loc.anchored && loc.frame === "pool";
  cells.push(["navigation", !loc ? "--" : anchored ? `anchored  ${num(loc.sigma_xy_m, 2)} m` : loc.usable ? `${loc.aiding || "aided"}` : `unusable`, !loc ? "stale" : anchored ? "ok" : loc.usable ? "" : "warn"]);
  // ROS levels: 0 ok, 1 warn, 2 error, 3 stale. A row with no data is
  // unknown, never a fault: the bench has no barometer, not a broken one.
  const rows = healthNow(s, now);
  const count = (lvl) => rows.filter((r) => r.level === lvl).length;
  const [errs, warns, unknown] = [count(2), count(1), count(3)];
  const said = [errs && `${errs} error${errs > 1 ? "s" : ""}`, warns && `${warns} warning${warns > 1 ? "s" : ""}`,
    unknown && `${unknown} unknown`].filter(Boolean).join("  ");
  const worst = !rows.length ? -1 : errs ? 2 : warns ? 1 : unknown ? 3 : 0;
  cells.push(["health", worst < 0 ? "--" : said || "all ok", worst < 0 ? "stale" : LEVEL[worst]]);
  const l = s.link && age(s.linkAt) < 3 ? s.link : null;
  cells.push(["link", l ? `${num(100 * l.bytes_per_s / (l.capacity_bytes_per_s || NaN), 0)} %  drops ${num(l.board_drop_pct, 1)} %` : "--", !l ? "stale" : l.board_drop_pct > 1 ? "warn" : "ok",
    l ? signalBars(l.board_drop_pct, DROP_BARS) : 0]);
  // This screen's link to Kutum, apart from the board's line above: the lag
  // and the scale Kutum put the viewers' video at for it (link.py).
  // The lag is measured on the state's arrival; with the state silent it is unknown.
  const lag = fresh ? s.lag : NaN;
  const lagLvl = !fin(lag) ? "stale" : lag > 2 ? "err" : lag > 0.5 ? "warn" : "ok";
  cells.push(["to kutum", fin(lag) ? `lag ${num(lag, 2)} s  ${videoWords(s.video, s.videoBy)}` : "--", lagLvl,
    signalBars(lag, LAG_BARS)]);
  tabs.Cockpit = v && v.armed ? "live" : "";
  tabs.Thrust = v && v.armed ? "live" : "";
  tabs.Mission = running ? "live" : "";
  tabs.Vision = held.length ? "live" : "";
  tabs.Map = tabs.Localization = !loc ? "" : anchored ? "ok" : loc.usable ? "" : "warn";
  tabs.Health = worst < 0 ? "" : LEVEL[Math.min(worst, 3)] === "ok" ? "ok" : LEVEL[Math.min(worst, 3)];
  tabs.Link = lagLvl === "err" || lagLvl === "warn" ? lagLvl : !l ? "" : l.board_drop_pct > 1 ? "warn" : "";
  return { cells, tabs };
}

// -- intent: what Arati is trying to do, how far it is, whether it gets there
//
// Built only from what the vehicle already says: the verb and the fields its
// sender set (/arati/doing), the Move action's feedback (the board's own
// progress, or a vision verb's pixel error), the state, the filter, the
// lock, the task clock and the manager's health grades. A goal is shown with
// its target, where the vehicle is, the error, and the verb's own tolerance
// where the verb has one (err_px, tolerance_m). Nothing here invents a band.
// The verdict is the error's own history over the last STALL_S, with both
// numbers shown, so an operator can judge the word. STALL_S is a display
// window, not a vehicle threshold.
const STALL_S = 3;
const MOTION = new Set(["go_to", "vision_align", "vision_move"]);
const wrap180 = (d) => ((((d + 180) % 360) + 360) % 360) - 180;

// The goals of the verb running now, as numbers. Pure; exported for the test.
function goalsOf(d, f, s) {
  const v = s.v || {}, fb = s.fb || {};
  const pos = s.odom && s.odom.pose && s.odom.pose.pose && s.odom.pose.pose.position;
  const out = [];
  const progress = fb.phase === d.verb && fin(fb.current_value);
  if (d.verb === "set_depth") out.push({ what: "depth", want: f.target, now: v.depth_m, err: v.depth_m - f.target, unit: "m" });
  if (d.verb === "surface") out.push({ what: "depth", want: 0, now: v.depth_m, err: v.depth_m, unit: "m" });
  if (d.verb === "turn") out.push({ what: "heading", want: f.target, now: v.yaw_deg, err: wrap180(v.yaw_deg - f.target), unit: "deg" });
  if (d.verb === "go_to") {
    const e = pos ? Math.hypot(pos.x - f.x_m, pos.y - f.y_m) : NaN;
    out.push({ what: "distance to point", want: `${num(f.x_m, 2)}, ${num(f.y_m, 2)}`,
      now: pos ? `${num(pos.x, 2)}, ${num(pos.y, 2)}` : NaN, err: e, band: f.tolerance_m, unit: "m" });
  }
  if (d.verb === "vision_align" || d.verb === "vision_move") {
    const ex = fb.err_x_px, ey = fb.err_y_px;
    const axes = [ex, ey].filter(fin);
    const worst = axes.length ? Math.max(...axes.map(Math.abs)) : NaN;
    out.push({ what: "pixel error (worst axis)", want: 0, now: fin(ex) || fin(ey) ? `x ${num(ex, 0)}  y ${num(ey, 0)}` : NaN,
      err: worst, band: f.err_px, unit: "px" });
  }
  if (progress) out.push({ what: "board's progress", want: 100, now: 100 * fb.current_value, err: 100 * (1 - fb.current_value), unit: "%", progress: true });
  return out;
}

// Why the verb cannot reach its goal, from evidence only. Pure; exported.
function cannotOf(d, f, s, now) {
  const why = [], v = s.v || {}, spec = VERBS[d.verb] || {};
  const age = (t) => (t ? (now - t) / 1000 : Infinity);
  const moves = spec.board || MOTION.has(d.verb);
  if (age(s.vAt) > 2) why.push(`no /arati/state for ${fin(age(s.vAt)) ? num(age(s.vAt), 0) + " s" : "ever"}: every number here is old`);
  else if (moves && v.armed === false && d.verb !== "surface") why.push("disarmed: the board moves nothing");
  const rows = healthNow(s, now);
  const baro = rows.find((r) => r.name === "barometer" || r.name.endsWith(": barometer"));
  if (spec.board && d.verb !== "surface" && baro && baro.level === 2)
    why.push(d.verb === "move_distance"
      ? `barometer unhealthy (${baro.message}): move_distance requires healthy depth control`
      : `barometer unhealthy (${baro.message}): the board refuses AUTO`);
  if (d.verb === "vision_align" || d.verb === "vision_move") {
    const cam = f.camera || "forward";
    const { rung } = rungOf((s.lock || {})[cam]);
    const la = age((s.lockAt || {})[cam]);
    if (la > 1) why.push(`${cam} lock silent ${fin(la) ? num(la, 1) + " s" : "since start"}: nothing to steer on`);
    else if (rung === "lost") why.push(`${cam} lock is lost: the verb steers on nothing`);
  }
  if (d.verb === "go_to" && s.odomAt && age(s.odomAt) > 2) why.push(`no /arati/odom for ${num(age(s.odomAt), 0)} s: the point is steered on an old estimate`);
  const task = (s.tasks || []).find((t) => t.state === "running");
  if (task && fin(task.deadline_s) && task.elapsed_s + age(task.at) > task.deadline_s) why.push(`task ${task.task} is past its deadline`);
  return why;
}

// Is the error closing? The oldest and newest error inside STALL_S, so the
// verdict is two numbers anyone can check. Pure; exported for the test.
function verdictOf(g, hist, now) {
  const e = Math.abs(g.err);
  if (!fin(e)) return { word: "unknown", cls: "stale", say: "no measurement" };
  if (fin(g.band) && e <= g.band) return { word: "inside", cls: "good", say: `within ${num(g.band, 2)} ${g.unit}` };
  const win = (hist || []).filter((h) => (now - h.t) / 1000 <= STALL_S && fin(h.e));
  if (!win.length || (now - win[0].t) / 1000 < STALL_S * 0.66) return { word: "starting", cls: "", say: "under 2 s of history" };
  const a = win[0].e, b = win[win.length - 1].e;
  const span = num((win[win.length - 1].t - win[0].t) / 1000, 1);
  if (b < a) return { word: "closing", cls: "live", say: `${num(a, 2)} to ${num(b, 2)} ${g.unit} in ${span} s` };
  return { word: "not closing", cls: "warn", say: `${num(a, 2)} to ${num(b, 2)} ${g.unit} in ${span} s` };
}

// The run as a strip, oldest at the left: one block per verb, as wide as it
// lasted (at least a label's room), coloured by how it ended; the running
// verb last, breathing. What the mission has done, read in one look.
// The states are doing.py's.
const RUN_FILL = { done: "var(--mb-teal)", failed: "var(--mb-red)", refused: "var(--mb-red)",
  canceled: "var(--mb-amber)", running: "var(--mb-sea)" };
const RUN_STRIP_N = 9;
function runBlocks(doing, ageNow) {
  const past = (doing.recent || []).slice(0, doing.now ? RUN_STRIP_N - 1 : RUN_STRIP_N).reverse().map((r) => ({
    verb: r.verb, state: r.state, s: fin(r.ended - r.since) ? r.ended - r.since : NaN, msg: r.message || "" }));
  if (doing.now) past.push({ verb: doing.now.verb, state: "running",
    s: fin(doing.stamp - doing.now.since) ? doing.stamp - doing.now.since + (fin(ageNow) ? ageNow : 0) : NaN, msg: "running now" });
  return past;
}
function runStrip(doing, ageNow) {
  const b = runBlocks(doing, ageNow);
  if (!b.length) return null;
  const W = 600, H = 46, gap = 3, room = W - gap * (b.length - 1);
  const w0 = b.map((x) => 20 + Math.sqrt(Math.max(0, fin(x.s) ? x.s : 0)) * 14);
  const k = room / w0.reduce((a, c) => a + c, 0);
  let x = 0;
  const parts = b.map((blk, i) => {
    const w = w0[i] * k, g = svg("g", {}, svg("title", {}, `${blk.verb} ${blk.state}${fin(blk.s) ? ` ${num(blk.s, 1)} s` : ""}${blk.msg ? `: ${blk.msg}` : ""}`),
      svg("rect", { x, y: 4, width: w, height: 22, rx: 3, fill: RUN_FILL[blk.state] || "var(--mb-ink-3)",
        opacity: blk.state === "running" ? 1 : 0.55, class: blk.state === "running" ? "alarm" : "", style: phase(1200) }),
      svg("text", { x: x + w / 2, y: 19, "text-anchor": "middle", class: "rs-verb" }, fitText(blk.verb.replace("move_", "").replace("_", " "), Math.max(2, Math.floor(w / 7)))),
      svg("text", { x: x + w / 2, y: 40, "text-anchor": "middle", class: "rs-s" }, fin(blk.s) ? `${num(blk.s, blk.s < 10 ? 1 : 0)} s` : ""));
    x += w + gap;
    return g;
  });
  return svg("svg", { viewBox: `0 0 ${W} ${H}`, class: "runstrip", preserveAspectRatio: "xMinYMid meet" }, ...parts);
}

// Arati from above, bow up, centred on the origin, in millimetres times k:
// the 702 x 176 mm body with its rounded bow, the roll pods at mid-length
// (to 319.5 mm across), the vertical tunnels at +-259 mm as rings, the
// lateral tunnels at +-177 mm as bands, and the stern pusher (hull_geometry.yaml).
function aratiTop(k, cls) {
  const s = (v) => (v * k).toFixed(2), hw = 88, bow = -351, stern = 351;
  const body = `M${s(-hw)} ${s(bow + hw)} A${s(hw)} ${s(hw)} 0 0 1 ${s(hw)} ${s(bow + hw)} `
    + `L${s(hw)} ${s(stern - 60)} L${s(62)} ${s(stern - 8)} L${s(-62)} ${s(stern - 8)} L${s(-hw)} ${s(stern - 60)} Z`;
  const pod = (x) => svg("rect", { x: s(x - 44), y: s(-70), width: s(88), height: s(140), rx: s(44), class: `${cls} pod` });
  return svg("g", {},
    pod(-116), pod(116),
    svg("path", { d: body, class: cls }),
    ...[-259.5, 259.5].map((z) => svg("circle", { cx: 0, cy: s(z), r: s(34), class: "tunnel" })),
    ...[-176.5, 176.5].map((z) => svg("rect", { x: s(-hw), y: s(z - 30), width: s(2 * hw), height: s(60), class: "tunnel band" })),
    svg("rect", { x: s(-45), y: s(stern - 8), width: s(90), height: s(14), rx: s(4), class: "pusher" }),
    svg("path", { d: `M0 ${s(bow + 20)} l${s(-22)} ${s(40)} h${s(44)} z`, class: "pnose" }));
}

// The diver's view: the hull from above, where the filter puts it, at the
// board's heading, with the track it left over the last TRAIL_S. North up,
// a metre grid, scaled to the track (never under PLAN_MIN_M across). The
// filter's own sigma is a ring, so a drifting dead-reckoned track reads as
// the guess it is.
const TRAIL_S = 120, PLAN_MIN_M = 3;
function noteTrail(s, m, at) {
  s.locNow = m; s.locNowAt = at;
  if (!fin(m.x_m) || !fin(m.y_m)) return;
  const t = (s.trail = s.trail || []);
  const last = t[t.length - 1];
  if (!last || at - last.t >= 200) t.push({ t: at, x: m.x_m, y: m.y_m });
  while (t.length && (at - t[0].t) / 1000 > TRAIL_S) t.shift();
}
function planFrame(trail) {
  const xs = trail.map((p) => p.x), ys = trail.map((p) => p.y);
  const span = Math.max(PLAN_MIN_M, Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)) * 1.25;
  return { n: (Math.max(...xs) + Math.min(...xs)) / 2, e: (Math.max(...ys) + Math.min(...ys)) / 2, span };
}
// The untether countdown (`/arati/mission/countdown`, from the mission's
// countdown()). T0 is fixed from the last message by this screen's clock, so
// the count goes on after the pulled tether cuts the link, and past T0 it
// reads time since the vehicle went autonomous. A message older than
// CD_SHOW_S past its T0 is history, not a run.
const CD_SHOW_S = 900, CD_GO_S = 3, CD_LINK_S = 2.5;
function countdownOf(s, now) {
  const m = s.cd;
  if (!m || !fin(m.total) || !fin(m.remaining) || !s.cdAt) return { phase: "idle" };
  const t0 = s.cdAt + m.remaining * 1000, left = (t0 - now) / 1000, total = Math.max(1, m.total);
  const linked = (now - s.cdAt) / 1000 <= CD_LINK_S;
  if (left > 0) return { phase: "count", left, total, linked, tone: left <= 3 ? "red" : left <= 10 ? "amber" : "calm" };
  if (-left <= CD_GO_S) return { phase: "go", since: -left, total, linked };
  if (-left <= CD_SHOW_S) return { phase: "run", since: -left, total, linked };
  return { phase: "idle" };
}
// One strip, as wide as the space under the gauges: the number on the left,
// then one tick per second lit for the seconds still to count, over a bar
// that drains continuously. Animation phase comes from a negative delay, so a
// redraw does not restart it.
function countdownView(c, missionName) {
  const W = 1200, H = 130, x0 = 330, x1 = W - 20;
  const tone = c.phase === "count" ? c.tone : c.phase === "idle" ? "idle" : "auto";
  const head = c.phase === "count" ? "pull the tether" : c.phase === "go" ? "tether out" : c.phase === "run" ? "autonomous" : "untether countdown";
  const kids = [svg("line", { x1: x0, y1: 104, x2: x1, y2: 104, class: "cd-track" })];
  if (c.phase === "count") {
    const n = Math.min(120, Math.round(c.total)), lit = Math.ceil(c.left), step = (x1 - x0) / n;
    for (let i = 0; i < n; i++) {
      const x = x0 + step * (i + 0.5);
      kids.push(svg("line", { x1: x, y1: 40, x2: x, y2: 88, class: i < lit ? "cd-tick on" : "cd-tick" }));
    }
    kids.push(svg("line", { x1: x0, y1: 104, x2: x1, y2: 104, pathLength: 1, class: "cd-sweep",
      style: `animation-duration:${c.total}s;animation-delay:${-(c.total - c.left)}s` }));
  } else if (c.phase !== "idle") kids.push(svg("line", { x1: x0, y1: 104, x2: x1, y2: 104, class: "cd-ring-auto" }));
  const big = c.phase === "count" ? String(Math.ceil(c.left)) : c.phase === "go" ? "go" : c.phase === "run" ? clock(c.since) : "--";
  const pulse = c.phase === "count" && c.left <= 3 ? { style: `animation-delay:${-(1 - (c.left % 1))}s` } : {};
  const sub = c.phase === "count" ? `of ${Math.round(c.total)} s${c.linked ? "" : ", counting here: no link"}`
    : c.phase === "go" ? "the mission is arming"
    : c.phase === "run" ? `since T0${c.linked ? "" : ", counted here"}`
    : "waiting for a mission's countdown";
  kids.push(svg("text", { x: 20, y: 26, class: "cd-head" }, head));
  kids.push(svg("text", { x: 20, y: 110, class: `cd-big${c.phase === "run" ? " clock" : ""}`, ...pulse }, big));
  kids.push(svg("text", { x: x0, y: 26, class: "cd-sub" }, sub));
  if (missionName) kids.push(svg("text", { x: x1, y: 26, class: "cd-name" }, missionName));
  return svg("svg", { viewBox: `0 0 ${W} ${H}`, class: `cd ${tone} ${c.phase}`, preserveAspectRatio: "xMidYMid meet" }, ...kids);
}

function planView(s, now) {
  const W = 600, H = 300, loc = s.locNow, fresh = loc && (now - s.locNowAt) / 1000 <= FRESH_S;
  const trail = s.trail || [];
  const head = el("h3", {}, el("span", {}, "from above, north up"),
    el("span", { class: "note" }, loc ? `${loc.frame || ""}${fin(loc.sigma_xy_m) ? ` \u00b1${num(loc.sigma_xy_m, 1)} m` : ""}${loc.usable ? "" : ", not usable"}` : ""));
  if (!trail.length) {
    // No position: the hull still has a heading, so it is drawn where it
    // points, north up, and said to be heading only.
    const yaw0 = s.v && fin(s.v.yaw_deg) ? s.v.yaw_deg : NaN;
    if (!fin(yaw0)) return el("div", {}, head, el("div", { class: "note" }, fresh ? "no position yet" : "no /arati/localization/state: localization:=true?"));
    const k0 = (H * 0.78) / 702, armed0 = s.v && s.v.armed;
    return el("div", {}, head, svg("svg", { viewBox: `0 0 ${W} ${H}`, class: "plan heading-only", preserveAspectRatio: "xMidYMid meet" },
      svg("rect", { x: 0, y: 0, width: W, height: H, class: "pool" }),
      svg("line", { x1: W / 2, y1: 6, x2: W / 2, y2: H - 6, class: "pg" }), svg("line", { x1: 6, y1: H / 2, x2: W - 6, y2: H / 2, class: "pg" }),
      svg("text", { x: 10, y: 20, class: "pscale" }, "N \u2191"),
      svg("text", { x: W - 8, y: H - 10, "text-anchor": "end", class: "pscale" },
        fresh ? "heading only: no position yet" : "heading only: localization:=true for position"),
      svg("g", { transform: `translate(${W / 2} ${H / 2}) rotate(${yaw0.toFixed(1)})` }, aratiTop(k0, armed0 ? "hull armed" : "hull"))));
  }
  const f = planFrame(trail), k = Math.min(W, H) / f.span;
  const P = (n, e) => [W / 2 + (e - f.e) * k, H / 2 - (n - f.n) * k];
  const grid = [];
  const step = f.span > 12 ? 5 : f.span > 6 ? 2 : 1;
  for (let e = Math.ceil((f.e - (W / k) / 2) / step) * step; e <= f.e + (W / k) / 2; e += step) {
    const [x] = P(f.n, e); grid.push(svg("line", { x1: x, y1: 0, x2: x, y2: H, class: e === 0 ? "pg axis" : "pg" }));
  }
  for (let n = Math.ceil((f.n - (H / k) / 2) / step) * step; n <= f.n + (H / k) / 2; n += step) {
    const [, y] = P(n, f.e); grid.push(svg("line", { x1: 0, y1: y, x2: W, y2: y, class: n === 0 ? "pg axis" : "pg" }));
  }
  const pts = trail.map((p) => P(p.x, p.y).map((v) => v.toFixed(1)).join(",")).join(" ");
  const last = trail[trail.length - 1], [hx, hy] = P(last.x, last.y);
  const yaw = s.v && fin(s.v.yaw_deg) ? s.v.yaw_deg : fin(loc && loc.yaw_deg) ? loc.yaw_deg : 0;
  const L = Math.max(14, 0.702 * k), Wd = Math.max(5, 0.176 * k);
  const sig = loc && fin(loc.sigma_xy_m) ? loc.sigma_xy_m * k : NaN;
  const armed = s.v && s.v.armed;
  return el("div", {}, head, svg("svg", { viewBox: `0 0 ${W} ${H}`, class: `plan${fresh ? "" : " stale"}`, preserveAspectRatio: "xMidYMid meet" },
    svg("rect", { x: 0, y: 0, width: W, height: H, class: "pool" }), ...grid,
    svg("text", { x: W - 6, y: H - 8, "text-anchor": "end", class: "pscale" }, `grid ${step} m`),
    svg("text", { x: 10, y: 20, class: "pscale" }, "N \u2191"),
    trail.length > 1 && svg("polyline", { points: pts, class: "ptrail" }),
    svg("circle", { cx: P(trail[0].x, trail[0].y)[0], cy: P(trail[0].x, trail[0].y)[1], r: 4, class: "pstart" }),
    // A sigma wider than the view is said in the heading, not drawn over it.
    fin(sig) && sig > 4 && sig < Math.min(W, H) / 2 && svg("circle", { cx: hx, cy: hy, r: Math.min(sig, W), class: "psigma" }),
    svg("g", { transform: `translate(${hx.toFixed(1)} ${hy.toFixed(1)}) rotate(${yaw.toFixed(1)})` },
      aratiTop(L / 702, armed ? "hull armed" : "hull"))));
}

// Every NAMED_VALUE_FLOAT channel the board sends, as it sends it: the
// manager forwards them all on /arati/board_link, so a channel the firmware
// adds (upstream ask: the hull's BME280 pressure, now only on the board's
// OLED) appears here with no change to this panel. A value the board has not
// refreshed in BOARD_VALUE_OLD_S is shown old.
const BOARD_VALUE_OLD_S = 5;
function boardValueRows(link) {
  return ((link && link.named) || []).map((n) => [n.name, fin(n.value) ? +n.value.toPrecision(4) : null,
    fin(n.age_s) && n.age_s > BOARD_VALUE_OLD_S ? n.age_s : null]);
}
function boardValues(s, now) {
  const rows = boardValueRows(s.link);
  const head = el("h3", {}, el("span", {}, "from the board"),
    el("span", { class: "note" }, s.link ? `${rows.length} channels, ${num(s.link.bytes_per_s / 1000, 1)} kB/s, ${num(s.link.host_lost_pct, 1)} % lost` : ""));
  if (!s.link || (now - s.linkAt) / 1000 > FRESH_S) return el("div", {}, head, el("div", { class: "note" }, "no /arati/board_link"));
  return el("div", {}, head, el("div", { class: "boardvals" }, ...rows.map(([k, v, old]) =>
    el("div", { class: old !== null ? "bv old" : v === null ? "bv absent" : "bv" }, el("span", {}, k),
      el("b", {}, v === null ? "--" : String(v)), old !== null ? el("i", {}, `${num(old, 0)} s`) : null))));
}

function intentDraw(s, now) {
  const d = s.doing && s.doing.now;
  const live = ageS(s.aliveAt) < MISSION_ALIVE_S && s.missionName;
  const task = (s.tasks || []).find((t) => t.state === "running");
  const head = el("div", { class: "row" }, el("span", { class: "note" }, "mission"),
    live ? el("b", { class: "live" }, s.missionName) : el("span", {}, "none"),
    task ? el("span", {}, `task ${task.task}`) : null);
  const strip = s.doing ? runStrip(s.doing, ageS(s.dAt)) : null;
  if (!d) return [head, strip, el("div", { class: "note" }, s.doing ? "idle: no verb running, so no goal" : "no /arati/doing: is the manager running?")];
  const spec = VERBS[d.verb] || { defaults: {} };
  const f = { ...(spec.defaults || {}), ...(d.fields || {}) };
  const out = [head, strip, el("div", { class: "row" }, el("b", { class: "live" }, d.verb),
    el("span", { class: "note" }, spec.board ? "on the board" : "on Kutum"),
    el("span", {}, fieldsText(d.fields) || "defaults"))];
  // A timed verb's clock: how much of its duration has run.
  const ran = fin(s.doing.stamp) && fin(d.since) ? s.doing.stamp - d.since + ageS(s.dAt) : NaN;
  if (fin(f.duration) && f.duration > 0 && fin(ran)) {
    out.push(el("div", { class: "row" }, el("span", { class: "note" }, "time"), el("span", {}, `${num(ran, 1)} of ${num(f.duration, 1)} s`)));
    out.push(el("div", { class: "bar" }, el("b", { style: `width:${Math.max(0, Math.min(100, (100 * ran) / f.duration))}%` })));
  }
  const why = cannotOf(d, f, s, now);
  if (why.length) out.push(el("div", { class: "cannot" }, el("b", { class: "err" }, "cannot"), ...why.map((w) => el("span", { class: "err" }, w))));
  const goals = goalsOf(d, f, s);
  if (!goals.length) {
    const note = d.verb === "move_distance"
      ? `Target ${num(f.target, 2)} m along ${f.target_name}. Waiting for board progress.`
      : `${d.verb} reports no measurable goal: it is timed, or a one-shot`;
    out.push(el("div", { class: "note" }, note));
  }
  for (const g of goals) {
    const vd = verdictOf(g, (s.hist || {})[g.what], now);
    const fmt = (x) => (typeof x === "string" ? x : num(x, g.unit === "px" || g.unit === "%" ? 0 : 2));
    out.push(el("h3", {}, el("span", {}, g.what)));
    out.push(kv(["want", `${fmt(g.want)} ${g.unit}`], ["now", `${fmt(g.now)} ${g.unit}`],
      ["error", `${fmt(Math.abs(g.err))} ${g.unit}${fin(g.band) ? ` of ${num(g.band, 2)} allowed` : ""}`],
      ["verdict", `${vd.word}: ${vd.say}`, why.length && vd.word !== "inside" ? "err" : vd.cls]));
    const full = g.progress ? 100 : fin(g.band) ? 4 * g.band : NaN;
    const frac = g.progress ? g.now / 100 : fin(full) ? 1 - Math.min(1, Math.abs(g.err) / full) : NaN;
    if (fin(frac)) out.push(el("div", { class: "bar" }, el("b", { style: `width:${Math.max(0, Math.min(100, 100 * frac))}%` })));
  }
  return out;
}

// -- Vitals: the vehicle at a glance, drawn to be read from the corner of an eye
// A redraw replaces the drawing, which restarts a CSS animation; a negative
// delay taken from the clock puts each one back where it was, so the water
// keeps flowing across redraws instead of stuttering at every message.
function phase(ms) { return `animation-delay:-${Date.now() % ms}ms`; }

const HEALTH_FILL = { ok: "var(--mb-teal)", warn: "var(--mb-amber)", err: "var(--mb-red)", stale: "var(--mb-ink-3)" };

// Pure, for the test: what the drawing says, from the folded state.
// Roll and pitch in degrees from /arati/imu: body FRD, world NED (the
// board's convention, node_telemetry), so roll + is starboard down and pitch
// + is nose up. A covariance of -1 is "no orientation", which is null here.
function attitudeOf(m) {
  const q = m && m.orientation, c = m && m.orientation_covariance;
  if (!q || (c && c[0] < 0) || ![q.w, q.x, q.y, q.z].every(fin)) return null;
  const { w, x, y, z } = q, D = 180 / Math.PI;
  return { roll: Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * D,
    pitch: Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))) * D };
}

// The last DEPTH_TRACE_S of depth below the surface, for the trace and rate.
const DEPTH_TRACE_S = 60;
function noteDepth(s, depth_m, at) {
  if (!fin(depth_m)) return;
  const h = (s.dh = s.dh || []);
  h.push([at, -depth_m]);
  while (h.length && (at - h[0][0]) / 1000 > DEPTH_TRACE_S) h.shift();
}
// Metres a second, + going down, over the last 2 s; NaN with under 1 s heard.
function depthRate(h, now) {
  const r = (h || []).filter(([t]) => (now - t) / 1000 <= 2);
  if (r.length < 2 || (r[r.length - 1][0] - r[0][0]) / 1000 < 1) return NaN;
  return (r[r.length - 1][1] - r[0][1]) / ((r[r.length - 1][0] - r[0][0]) / 1000);
}

// /arati/esc_rpm keeps each ESC's slot; a slot with no measured speed is
// INT32_MIN (node_telemetry), which is absence, never a speed to draw or scale by.
const RPM_ABSENT = -2147483648;
const rpmOf = (data) => Array.from(data || []).map((r) => (r === RPM_ABSENT ? null : r));
const rpmPeak = (rpm) => Math.max(1000, ...rpm.filter((r) => r !== null).map((r) => Math.abs(r)));

// /arati/esc_temp: deg C per ESC slot, NaN where that ESC has not reported. Each ESC
// reports every 1 to 2 s over USB and every 5 s over LoRa (srot #201), and not at all
// with its power cut, so each slot keeps its last reading and the time it arrived:
// shown with its age, never as a current zero. ESC_TEMP_HOT is the review's bar
// (srot_replay esc_temp_c, measured-bars §126).
const ESC_TEMP_HOT = 90;
function foldEscTemp(s, data) {
  const now = heard();
  s.temp = s.temp || [];
  Array.from(data || []).forEach((t, i) => {
    if (Number.isFinite(t)) s.temp[i] = { c: t, at: now };
  });
  s.tAt = now;
}
const escTempCell = (t) => {
  if (!t) return ["--", ""];
  const age = ageS(t.at);
  const txt = `${num(t.c, 0)} C` + (age > FRESH_S ? ` (${num(age, 0)} s ago)` : "");
  return [txt, t.c >= ESC_TEMP_HOT ? "warn" : age > FRESH_S ? "stale" : ""];
};

function vitalsOf(s, now) {
  const v = s.v || {};
  const stale = !s.vAt || (now - s.vAt) / 1000 > FRESH_S;
  const d = s.dAt && (now - s.dAt) / 1000 <= FRESH_S ? s.demand || {} : {};
  const rows = healthNow(s, now);
  const health = BOARD_LINES.map(([label, key]) => {
    const r = rows.find((x) => x.name === key || x.name.endsWith(`: ${key}`));
    return [label, r ? LEVEL[Math.min(r.level, 3)] : "stale", r ? r.message : "not graded yet"];
  });
  const rpm = s.rAt && (now - s.rAt) / 1000 <= FRESH_S ? s.rpm || [] : [];
  return {
    stale, ageS: s.vAt ? (now - s.vAt) / 1000 : NaN,
    armed: !!v.armed, mode: v.mode || "", yaw: v.yaw_deg, below: fin(v.depth_m) ? -v.depth_m : NaN,
    surge: d.x, sway: d.y, health, rpm, peak: rpmPeak(rpm),
    pack: s.pAt && (now - s.pAt) / 1000 <= FRESH_S && s.pack ? s.pack.voltage : NaN,
    rail: v.battery_voltage,
    att: s.aAt && (now - s.aAt) / 1000 <= FRESH_S ? s.att : null,
    trace: stale ? [] : (s.dh || []).map(([t, d]) => [(t - now) / 1000, d]),
    rate: stale ? NaN : depthRate(s.dh, now),
    // Where the filter puts the hull, and whether it says to trust it.
    nav: s.locAt && (now - s.locAt) / 1000 <= FRESH_S && s.loc ? {
      x: s.loc.x_m, y: s.loc.y_m, sigma: s.loc.sigma_xy_m, frame: s.loc.frame,
      usable: !!s.loc.usable, why: s.loc.reason || s.loc.aiding || "",
    } : null,
    yawTrace: stale ? [] : (s.yh || []).map(([t, y]) => [(t - now) / 1000, y]),
    packTrace: (s.ph || []).map(([t, y]) => [(t - now) / 1000, y]),
    railTrace: stale ? [] : (s.rh || []).map(([t, y]) => [(t - now) / 1000, y]),
    yawRate: stale ? NaN : yawRate(s.yh, now),
    temps: Array.from(s.temp || [], (t) => escTempCell(t)),
    // What the running verb wants of depth and heading, for the bugs.
    wantDepth: wantOf(s.doing, "set_depth"),
    wantHeading: wantOf(s.doing, "turn"),
    verb: s.doing && s.doing.now ? s.doing.now.verb : "",
  };
}
// The running verb's target, when it is the verb named: set_depth's is a
// depth as altitude (negative below), so it comes back as metres below;
// turn's is an absolute heading.
function wantOf(doing, verb) {
  const n = doing && doing.now;
  if (!n || n.verb !== verb) return NaN;
  const t = { ...((VERBS[verb] || {}).defaults || {}), ...(n.fields || {}) }.target;
  return !fin(t) ? NaN : verb === "set_depth" ? -t : t;
}
// Any 60 s trace, kept the way depth is.
function noteTrace(s, key, value, at) {
  if (!fin(value)) return;
  const h = (s[key] = s[key] || []);
  h.push([at, value]);
  while (h.length && (at - h[0][0]) / 1000 > DEPTH_TRACE_S) h.shift();
}
// Degrees a second over the last 2 s, + turning right, unwrapped across north.
function yawRate(h, now) {
  const r = (h || []).filter(([t]) => (now - t) / 1000 <= 2);
  if (r.length < 2 || (r[r.length - 1][0] - r[0][0]) / 1000 < 1) return NaN;
  let turned = 0;
  for (let i = 1; i < r.length; i++) turned += wrap180(r[i][1] - r[i - 1][1]);
  return turned / ((r[r.length - 1][0] - r[0][0]) / 1000);
}

// The navigation reason's room on the Vitals drawing: from x 400 to the
// divider at 672 less a margin, 250 units at 11 px mono, which renders at
// about 7.2 units a character (38 ran past it on the ScreenPad, 2026-11-24).
const NAV_WHY_CHARS = 34;
// A string cut to `n` characters, the cut marked; whole if it fits.
function fitText(s, n) {
  s = String(s || "");
  return s.length <= n ? s : `${s.slice(0, n - 1).trimEnd()}\u2026`;
}

// The chain drawn: two camera lanes (frame, detect, track, lock) meeting at
// the frame-to-command stage, then the demand and the board's half along the
// bottom, right to left. One box per stage of chain.py's message, placed by
// its key; what the board does not send is a dashed box naming its ask, so
// the gap is on the drawing, not only in a list (bead 318.2: the raw topic
// graph flattened ~90 nodes into one unreadable band).
const CHAIN_AT = {
  "frame:forward": [1, 0], "detect:forward": [2, 0], "track:forward": [3, 0], "lock:forward": [4, 0],
  "frame:downward": [1, 1], "detect:downward": [2, 1], "track:downward": [3, 1], "lock:downward": [4, 1],
  command: [5, 0.5], demand: [5, 2], "board loop": [4, 2], mixer: [3, 2], rpm: [2, 2], imu: [1, 2],
  "camera trigger": [0, 0.5],
};
const CHAIN_LINKS = [
  ["camera trigger", "frame:forward"], ["camera trigger", "frame:downward"],
  ["frame:forward", "detect:forward"], ["detect:forward", "track:forward"], ["track:forward", "lock:forward"],
  ["frame:downward", "detect:downward"], ["detect:downward", "track:downward"], ["track:downward", "lock:downward"],
  ["lock:forward", "command"], ["lock:downward", "command"], ["command", "demand"],
  ["demand", "board loop"], ["board loop", "mixer"], ["mixer", "rpm"],
];
// Each stage as a box: where, what it says, and its state. `live` is heard
// in the window; `idle` is silent with a stated reason (a detector paused
// until a mission asks, a command until a vision verb drives); `silent` is
// silent with none, the alarm; `absent` is not sent by the board at all.
function chainBoxes(c) {
  const out = [];
  if (!c) return out;
  for (const k of c.order || []) {
    const r = c.stages[k], at = CHAIN_AT[k];
    if (!r || !at) continue;
    const quiet = !(r.n > 0) || (fin(r.last_s) && r.last_s > 2);
    const state = !quiet ? "live" : r.idle ? "idle" : "silent";
    out.push({ key: k, at, label: r.label, state, hz: fin(r.hz) && r.n > 1 ? r.hz : null,
      p50: quiet ? null : r.age_ms_p50, p95: quiet ? null : r.age_ms_p95, why: r.idle || r.ask || "" });
  }
  for (const n of c.not_sent || []) {
    const at = CHAIN_AT[n.label];
    if (at) out.push({ key: n.label, at, label: n.label, state: "absent", hz: null, p50: null, p95: null, why: n.ask });
  }
  return out;
}

const CHAIN_W = 120, CHAIN_H = 54, CHAIN_DX = 132, CHAIN_DY = 78;
function chainSvg(boxes) {
  const where = {};
  for (const b of boxes) where[b.key] = [8 + b.at[0] * CHAIN_DX, 8 + b.at[1] * CHAIN_DY];
  const worst = Math.max(1, ...boxes.map((b) => (fin(b.p50) ? b.p50 : 0)));
  const s = svg("svg", { class: "chain", viewBox: `0 0 ${8 + 6 * CHAIN_DX} ${8 + 2 * CHAIN_DY + CHAIN_H + 8}` },
    svg("defs", {}, svg("marker", { id: "chain-head", viewBox: "0 0 8 8", refX: 7, refY: 4, markerWidth: 7, markerHeight: 7, orient: "auto" },
      svg("path", { d: "M0,0 L8,4 L0,8 z", class: "head" }))));
  for (const [a, b] of CHAIN_LINKS) {
    if (!where[a] || !where[b]) continue;
    const [ax, ay] = where[a], [bx, by] = where[b];
    // Edge to edge: across a row from side to side, down from bottom to top.
    let x1 = ax + CHAIN_W, y1 = ay + CHAIN_H / 2, x2 = bx, y2 = by + CHAIN_H / 2;
    if (bx < ax) { x1 = ax; x2 = bx + CHAIN_W; }
    else if (bx === ax) { x1 = x2 = ax + CHAIN_W / 2; y1 = ay + CHAIN_H; y2 = by; }
    s.append(svg("line", { x1, y1, x2, y2, class: "link", "marker-end": "url(#chain-head)" }));
  }
  for (const b of boxes) {
    const [x, y] = where[b.key];
    const words = b.state === "live" ? [fin(b.hz) ? `${num(b.hz, 1)} Hz` : "heard", fin(b.p50) ? `${num(b.p50, 0)} / ${num(b.p95, 0)} ms` : ""]
      : b.state === "idle" ? ["idle", fitText(b.why, 19)]
        : b.state === "absent" ? ["not sent", fitText(b.why.split(":")[0], 19)]
          : ["SILENT", "no reason given"];
    const g = svg("g", { class: `stage ${b.state}` },
      svg("title", {}, `${b.label}: ${b.why || b.state}`),
      svg("rect", { x, y, width: CHAIN_W, height: CHAIN_H, rx: 3 }),
      svg("text", { x: x + 8, y: y + 15, class: "name" }, fitText(b.label, 18)),
      svg("text", { x: x + 8, y: y + 32, class: "big" }, words[0]),
      svg("text", { x: x + 8, y: y + 46, class: "small" }, words[1]));
    if (fin(b.p50)) g.append(svg("rect", { x, y: y + CHAIN_H - 3, width: Math.max(2, (CHAIN_W * b.p50) / worst), height: 3, class: "age" }));
    s.append(g);
  }
  return s;
}

// The depth tape's marks inside a window of `span` metres centred on `at`:
// [metres, long?] every 5 cm, long (and labelled) every 10 cm.
function tapeTicks(at, span) {
  const out = [], lo = Math.ceil((at - span / 2) * 20), hi = Math.floor((at + span / 2) * 20);
  for (let i = lo; i <= hi; i++) out.push([i / 20, i % 2 === 0]);
  return out;
}

// A 60 s trace as a sparkline in a box, with its last value and a label.
function spark(x, y, w, h, label, pts, fmt, opts = {}) {
  const T = (tx, ty, txt, a = {}) => svg("text", { x: tx, y: ty, ...a }, txt);
  const vals = pts.map(([, v]) => v);
  const out = [T(x, y - 6, label, { class: "lbl" }), svg("rect", { x, y, width: w, height: h, class: "well" })];
  if (vals.length < 2) return [...out, T(x + w / 2, y + h / 2 + 4, "no data", { class: "absent", "text-anchor": "middle" })];
  let lo = Math.min(...vals), hi = Math.max(...vals);
  const pad = Math.max(opts.minSpan || 0, hi - lo) / 2, mid = (hi + lo) / 2;
  lo = mid - pad * 1.15; hi = mid + pad * 1.15;
  const X = (t) => x + w + (t / DEPTH_TRACE_S) * w;
  const Y = (v) => (opts.down ? y + ((v - lo) / (hi - lo)) * h : y + h - ((v - lo) / (hi - lo)) * h);
  const line = pts.map(([t, v]) => `${X(t).toFixed(1)},${Y(v).toFixed(1)}`).join(" ");
  return [...out, svg("polyline", { points: line, class: "trace" }),
    T(x + w, y - 6, fmt(vals[vals.length - 1]), { class: "sv", "text-anchor": "end" }),
    T(x + 3, y + h - 4, fmt(opts.down ? hi : lo), { class: "unit" }),
    T(x + 3, y + 11, fmt(opts.down ? lo : hi), { class: "unit" })];
}

// A bar from lo to hi with a value, amber under warn and red under bad.
function gaugeBar(x, y, w, label, v, lo, hi, warn, bad, unit) {
  const T = (tx, ty, txt, a = {}) => svg("text", { x: tx, y: ty, ...a }, txt);
  const f = fin(v) ? Math.max(0, Math.min(1, (v - lo) / (hi - lo))) : 0;
  const cls = !fin(v) ? "" : v <= bad ? "bad" : v <= warn ? "warn" : "good";
  return [T(x, y, label, { class: "lbl" }),
    T(x + w, y, fin(v) ? `${v.toFixed(1)} ${unit}` : `-- ${unit}`, { class: `gv ${cls}`, "text-anchor": "end" }),
    svg("rect", { x, y: y + 6, width: w, height: 8, rx: 4, class: "well" }),
    fin(v) && svg("rect", { x, y: y + 6, width: Math.max(8, w * f), height: 8, rx: 4, class: `gfill ${cls}` })];
}

function vitalsSvg(g) {
  const T = (x, y, txt, a = {}) => svg("text", { x, y, ...a }, txt);
  const deg = (a) => `${String(Math.round(((a % 360) + 360) % 360) % 360).padStart(3, "0")}\u00b0`;

  // -- Depth tape: the scale slides past a fixed window, as an altimeter's
  // does; the reading sits in the window's middle, the set_depth target is an
  // amber bug, and the bar beside it is the vertical speed (down is down).
  const tx = 34, tw = 86, ty0 = 54, ty1 = 404, tc = (ty0 + ty1) / 2, SPAN = 1.0, K = (ty1 - ty0) / SPAN;
  const at = fin(g.below) ? g.below : 0, Yd = (d) => tc + (d - at) * K;
  const tape = [
    T(tx + tw / 2, 30, "DEPTH", { class: "lbl", "text-anchor": "middle" }),
    svg("defs", {},
      svg("clipPath", { id: "mb-tape" }, svg("rect", { x: tx, y: ty0, width: tw, height: ty1 - ty0, rx: 6 })),
      svg("linearGradient", { id: "mb-deep", x1: 0, y1: 0, x2: 0, y2: 1 },
        svg("stop", { offset: "0", "stop-color": "var(--mb-glass)", "stop-opacity": 0.45 }),
        svg("stop", { offset: "1", "stop-color": "var(--mb-sea)", "stop-opacity": 0.15 }))),
    svg("rect", { x: tx, y: ty0, width: tw, height: ty1 - ty0, rx: 6, class: "well" }),
    svg("g", { "clip-path": "url(#mb-tape)" },
      svg("rect", { x: tx, y: Math.max(ty0, Yd(0)), width: tw, height: Math.max(0, ty1 - Math.max(ty0, Yd(0))), fill: "url(#mb-deep)" }),
      Yd(0) > ty0 && svg("g", { transform: `translate(${tx - 6} ${Yd(0)})` }, svg("path", { d: "M0 0 q6 -4 12 0 t12 0 t12 0 t12 0 t12 0 t12 0 t12 0 t12 0", class: "wave", style: phase(1600) })),
      // Above the surface is air: no marks, and the line says so.
      Yd(0) > ty0 + 14 && T(tx + tw / 2, Yd(0) - 8, "SURFACE", { class: "ladder", "text-anchor": "middle" }),
      ...tapeTicks(at, SPAN).filter(([d]) => d > -1e-9).map(([d, long]) => svg("g", {},
        svg("line", { x1: tx + tw - (long ? 22 : 12), y1: Yd(d), x2: tx + tw, y2: Yd(d), class: long ? "tick long" : "tick" }),
        long && d > 1e-9 && T(tx + 8, Yd(d) + 5, d.toFixed(1), { class: "tape" }))),
      fin(g.wantDepth) && svg("path", { d: `M${tx + tw} ${Yd(g.wantDepth)} l-14 -9 v18 z`, class: "bug" })),
    // The window: the reading, boxed, across the tape.
    svg("path", { d: `M${tx - 8} ${tc - 22} h${tw + 8} l14 22 l-14 22 h-${tw + 8} z`, class: "readout" }),
    T(tx + tw / 2 + 2, tc + 10, fin(g.below) ? g.below.toFixed(2) : "--.--", { class: "rd", "text-anchor": "middle" }),
    T(tx + tw / 2, ty1 + 22, fin(g.wantDepth) ? `target ${g.wantDepth.toFixed(2)} m` : "metres below", { class: fin(g.wantDepth) ? "unit want" : "unit", "text-anchor": "middle" }),
  ];
  // Vertical speed: +-0.3 m/s to the window's edges.
  const vs = fin(g.rate) ? Math.max(-1, Math.min(1, g.rate / 0.3)) : 0;
  const vsi = [svg("rect", { x: tx + tw + 22, y: ty0, width: 8, height: ty1 - ty0, rx: 4, class: "well" }),
    svg("line", { x1: tx + tw + 18, y1: tc, x2: tx + tw + 34, y2: tc, class: "tick long" }),
    fin(g.rate) && Math.abs(vs) > 0.01 && svg("rect", { x: tx + tw + 22, y: vs > 0 ? tc : tc + vs * (tc - ty0), width: 8,
      height: Math.abs(vs) * (tc - ty0), rx: 3, class: "vsfill" }),
    T(tx + tw + 26, ty1 + 22, !fin(g.rate) ? "--" : Math.abs(g.rate) < 0.02 ? "hold" : `${g.rate > 0 ? "\u2193" : "\u2191"}${Math.abs(g.rate).toFixed(2)}`,
      { class: `unit${fin(g.rate) && Math.abs(g.rate) >= 0.02 ? " moving" : ""}`, "text-anchor": "middle" })];

  // -- Compass: heading up, the ring turns and the hull stays; the heading
  // once, under the hull, and the turn rate under it; turn's target a bug.
  const cx = 330, cy = 222, R = 168, yaw = fin(g.yaw) ? g.yaw : 0;
  const ring = [];
  for (let a = 0; a < 360; a += 5) {
    const r = (a * Math.PI) / 180, len = a % 30 === 0 ? 16 : a % 10 === 0 ? 10 : 5;
    ring.push(svg("line", { x1: cx + (R - len) * Math.sin(r), y1: cy - (R - len) * Math.cos(r),
      x2: cx + R * Math.sin(r), y2: cy - R * Math.cos(r), class: a % 30 === 0 ? "tick long" : "tick" }));
  }
  for (let a = 0; a < 360; a += 30) {
    const r = (a * Math.PI) / 180, px = cx + (R - 34) * Math.sin(r), py = cy - (R - 34) * Math.cos(r);
    const card = { 0: "N", 90: "E", 180: "S", 270: "W" }[a];
    ring.push(T(px, py + 6, card || String(a), { class: card ? (a === 0 ? "card north" : "card") : "deg", "text-anchor": "middle",
      transform: `rotate(${yaw} ${px} ${py})` }));
  }
  if (fin(g.wantHeading)) {
    ring.push(svg("path", { d: `M${cx} ${cy - R + 2} l-9 -14 h18 z`, class: "bug", transform: `rotate(${g.wantHeading} ${cx} ${cy})` }));
  }
  // The hull is Arati from above (aratiTop), bow to the lubber line: the
  // card turns under it, so the heading is read where the bow points.
  const L = 132, W = 176 * (L / 702), hx = cx - W / 2, hy = cy - L / 2 - 28;
  const arrow = (x1, y1, x2, y2) => svg("line", { x1, y1, x2, y2, class: "flow", style: phase(600), "marker-end": "url(#mb-tip)" });
  const thrust = [];
  if (fin(g.surge) && Math.abs(g.surge) > 0.02) {
    const len = 60 * Math.min(1, Math.abs(g.surge));
    thrust.push(g.surge > 0 ? arrow(cx, hy - 4, cx, hy - 4 - len) : arrow(cx, hy + L + 4, cx, hy + L + 4 + len));
  }
  if (fin(g.sway) && Math.abs(g.sway) > 0.02) {
    const len = 60 * Math.min(1, Math.abs(g.sway)), sx = g.sway > 0 ? hx + W + 4 : hx - 4;
    thrust.push(arrow(sx + Math.sign(g.sway) * 20, hy + L / 2, sx + Math.sign(g.sway) * (20 + len), hy + L / 2));
  }
  const rateTxt = !fin(g.yawRate) ? "" : Math.abs(g.yawRate) < 2 ? "steady" : `${g.yawRate > 0 ? "\u21bb" : "\u21ba"} ${Math.abs(g.yawRate).toFixed(0)}\u00b0/s`;
  const compass = [
    svg("defs", {}, svg("marker", { id: "mb-tip", viewBox: "0 0 10 10", refX: 5, refY: 5, markerWidth: 5, markerHeight: 5, orient: "auto-start-reverse" },
      svg("path", { d: "M0 0 L10 5 L0 10 z", class: "tip" }))),
    svg("circle", { cx, cy, r: R, class: "ring" }),
    svg("g", { transform: `rotate(${-yaw} ${cx} ${cy})`, class: fin(g.yaw) ? "" : "unknown" }, ...ring),
    svg("path", { d: `M${cx} ${cy - R - 2} l-9 -15 h18 z`, class: "lubber" }),
    g.armed && svg("circle", { cx, cy: hy + L / 2, r: L / 2 + 8, class: "glow", style: phase(2400) }),
    svg("g", { transform: `translate(${cx} ${hy + L / 2})` }, aratiTop(L / 702, g.armed ? "hull armed" : "hull")),
    ...thrust,
    T(cx, cy + 78, fin(g.yaw) ? deg(g.yaw) : "---", { class: "hdg", "text-anchor": "middle" }),
    T(cx, cy + 102, rateTxt || (fin(g.wantHeading) ? `to ${deg(g.wantHeading)}` : "heading"), { class: rateTxt && rateTxt !== "steady" ? "unit moving" : "unit", "text-anchor": "middle" }),
  ];

  // -- Attitude: a horizon with a roll scale over it and a labelled ladder.
  const ax = 640, ay = 172, AR = 104, PK = AR / 30;
  const att = g.att, roll = att ? att.roll : 0;
  const rollScale = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60].map((d) => {
    const r = (d * Math.PI) / 180, l = d % 30 === 0 ? 12 : 7;
    return svg("line", { x1: ax + (AR + 4) * Math.sin(r), y1: ay - (AR + 4) * Math.cos(r), x2: ax + (AR + 4 + l) * Math.sin(r), y2: ay - (AR + 4 + l) * Math.cos(r), class: d % 30 === 0 ? "tick long" : "tick" });
  });
  const horizon = [
    T(ax, 30, "ATTITUDE", { class: "lbl", "text-anchor": "middle" }),
    svg("defs", {}, svg("clipPath", { id: "mb-ball" }, svg("circle", { cx: ax, cy: ay, r: AR }))),
    svg("circle", { cx: ax, cy: ay, r: AR, class: "sky" }),
    att ? svg("g", { "clip-path": "url(#mb-ball)" },
      svg("g", { transform: `rotate(${-att.roll} ${ax} ${ay}) translate(0 ${Math.max(-AR, Math.min(AR, att.pitch * PK))})` },
        svg("rect", { x: ax - 2 * AR, y: ay, width: 4 * AR, height: 2 * AR, class: "sea" }),
        svg("line", { x1: ax - 2 * AR, y1: ay, x2: ax + 2 * AR, y2: ay, class: "horizon" }),
        ...[-20, -10, 10, 20].flatMap((d) => [
          svg("line", { x1: ax - (d % 20 ? 14 : 26), y1: ay - d * PK, x2: ax + (d % 20 ? 14 : 26), y2: ay - d * PK, class: "rung" }),
          T(ax + (d % 20 ? 20 : 32), ay - d * PK + 4, String(Math.abs(d)), { class: "ladder" })])))
      : T(ax, ay + 4, "NO ATTITUDE", { class: "absent", "text-anchor": "middle" }),
    svg("circle", { cx: ax, cy: ay, r: AR, class: "ballrim" }),
    ...rollScale,
    svg("path", { d: `M${ax} ${ay - AR + 2} l-7 12 h14 z`, class: "rollptr", transform: `rotate(${-roll} ${ax} ${ay})` }),
    svg("path", { d: `M${ax - 46} ${ay} h28 l8 8 l8 -8 h28`, class: "wings" }),
    T(ax - 8, ay + AR + 30, att ? `ROLL ${roll >= 0 ? "+" : ""}${roll.toFixed(1)}\u00b0` : "ROLL --", { class: "att", "text-anchor": "end" }),
    T(ax + 8, ay + AR + 30, att ? `PITCH ${att.pitch >= 0 ? "+" : ""}${att.pitch.toFixed(1)}\u00b0` : "PITCH --", { class: "att" }),
  ];

  // -- ESCs: a spinner each by its rpm, its temperature under it.
  const n = Math.max(g.rpm.length, g.temps.length);
  const escs = n ? Array.from({ length: n }, (_, i) => {
    const r = i < g.rpm.length ? g.rpm[i] : null, x = ax - ((n - 1) * 34) / 2 + i * 34, y = 352;
    const f = r === null ? 0 : Math.abs(r) / g.peak, [tt, tc2] = g.temps[i] || ["--", ""];
    const blades = r === null ? null : svg("g", { class: f > 0.01 ? "spin" : "",
      style: f > 0.01 ? `animation-duration:${(0.3 + 1.7 * (1 - f)).toFixed(2)}s;animation-direction:${r < 0 ? "reverse" : "normal"};${phase(1000)}` : "" },
      svg("path", { d: `M${x} ${y - 10} L${x + 3} ${y} L${x - 3} ${y} z M${x} ${y + 10} L${x - 3} ${y} L${x + 3} ${y} z`, class: "blade" }));
    return svg("g", {}, svg("title", {}, `ESC ${i + 1}: ${r === null ? "no speed" : `${r} rpm`}, ${tt}`),
      svg("circle", { cx: x, cy: y, r: 13, class: r === null ? "esc absent" : "esc", "stroke-dasharray": r === null ? "3 3" : null }),
      blades, T(x, y + 30, tt.replace(" C", "\u00b0").split(" (")[0], { class: `et ${tc2}`, "text-anchor": "middle" }));
  }) : [T(ax, 356, "no ESC speeds or temperatures", { class: "absent", "text-anchor": "middle" })];
  const escHead = T(ax, 322, "ESCS  rpm / \u00b0C", { class: "lbl", "text-anchor": "middle" });

  // -- The right column: what it is, the packs, and three minutes of trend.
  const rx = 790, rw = 196;
  const state = g.stale ? (fin(g.ageS) ? `${Math.round(g.ageS)} s OLD` : "NO STATE") : g.armed ? "ARMED" : "DISARMED";
  const killed = (g.health.find(([l]) => l === "kill line") || [])[1] === "err";
  const words = [
    T(rx, 40, state, { class: `state ${g.stale ? "stale" : g.armed ? "armed" : ""}` }),
    T(rx, 66, g.mode ? g.mode.replace("_", " ") : "mode --", { class: `mode ${/AUTO|DEPTH/.test(g.mode) ? "hold" : g.mode === "SURFACE" ? "surf" : ""}` }),
    g.verb && T(rx + rw, 66, g.verb, { class: "unit moving", "text-anchor": "end" }),
    ...gaugeBar(rx, 96, rw, "THRUSTER PACK", g.pack, 12.8, 16.8, 13.6, 13.2, "V"),
    ...gaugeBar(rx, 132, rw, "ELECTRONICS", g.rail, 10.0, 12.6, 11.1, 10.6, "V"),
    ...spark(rx, 182, rw, 50, "DEPTH 60 s", g.trace, (v) => `${v.toFixed(2)} m`, { down: true, minSpan: 0.3 }),
    ...spark(rx, 262, rw, 50, "HEADING 60 s", g.yawTrace, (v) => deg(v), { minSpan: 20 }),
    ...spark(rx, 342, rw, 40, "PACK 60 s", g.packTrace.length ? g.packTrace : g.railTrace, (v) => `${v.toFixed(2)} V`, { minSpan: 0.2 }),
  ];
  // Position and navigation, one line under the ESCs.
  const nav = !g.nav ? [T(ax, 408, "no localization", { class: "absent", "text-anchor": "middle" })] : [
    svg("text", { x: ax, y: 408, class: `nav ${g.nav.usable ? "ok" : "warn"}`, "text-anchor": "middle" }, svg("title", {}, g.nav.why || g.nav.frame),
      `${fin(g.nav.x) ? `N ${g.nav.x.toFixed(2)}  E ${g.nav.y.toFixed(2)}` : "no position"}${fin(g.nav.sigma) ? `  \u00b1${g.nav.sigma.toFixed(1)} m` : ""}  ${g.nav.usable ? "NAV OK" : "NAV NOT USABLE"}`)];

  // -- The board's lines along the bottom; a bad one breathes. A pulled kill
  // switch is said across the hull in red: it is the one state that must
  // never be read as a dot.
  const health = g.health.map(([label, lvl, msg], i) => {
    const x = 20 + i * 162;
    return svg("g", {}, svg("title", {}, msg),
      svg("circle", { cx: x + 6, cy: 452, r: 6, fill: HEALTH_FILL[lvl], class: lvl === "err" || lvl === "warn" ? "alarm" : "", style: phase(1200) }),
      T(x + 18, 457, label, { class: `hl ${lvl}` }));
  });
  const banner = killed ? [svg("rect", { x: cx - 120, y: cy + 104, width: 240, height: 34, rx: 6, class: "killed", style: phase(1200) }),
    T(cx, cy + 128, "KILL SWITCH PULLED", { class: "killtxt", "text-anchor": "middle" })] : [];

  return svg("svg", { viewBox: "0 0 1000 470", class: `vitals${g.stale ? " stale" : ""}`, preserveAspectRatio: "xMidYMid meet" },
    svg("line", { x1: 770, y1: 14, x2: 770, y2: 420, class: "divider" }),
    svg("line", { x1: 14, y1: 430, x2: 986, y2: 430, class: "divider" }),
    ...tape, ...vsi, ...compass, ...banner, ...horizon, escHead, ...escs, ...nav, ...words, ...health);
}

// The kill row. KILL_ST (srot #219) is the state the board acts on and outlives the
// power board's ESP-NOW, which died 15 cm down on 2026-12-18 and took KILL with it:
// 0 clear by the power board, 1 cut, 2 unknown, 3 clear witnessed by the ESCs.
// A board without it falls back to KILL, which is silent whenever that link is.
function killRow(st, kill, fault, inh) {
  const f = fault !== null && fault >= 0.5 ? "  FAULT" : "";
  const latched = inh !== null && inh >= 0.5 ? "  OUTPUTS INHIBITED" : "";
  if (st !== null && [0, 1, 2, 3].includes(st)) {
    const word = ["clear", "ENGAGED", "UNKNOWN", "clear (ESCs witness; power board out of reach)"][st];
    return ["kill", word + f + latched, st === 1 || st === 2 || f || latched ? "bad" : ""];
  }
  if (kill === null) return ["kill", "-- (no power-board link)" + latched, latched ? "bad" : "stale"];
  return ["kill", (kill >= 0.5 ? "ENGAGED" : "clear") + f + latched, kill >= 0.5 || f || latched ? "bad" : ""];
}

// The live hold score (/arati/hold_score, arati_control/hold_score.py): the last
// 20 s of the board's CTRL_TRACE against the same bars `srot_replay.py --review`
// prints after the run. No trace is said in words, never drawn as a passing zero.
const HOLD_ROWS = [
  ["depth_sd_m", "depth sd", (x) => num(100 * x, 1, " cm")],
  ["tilt_rms_deg", "roll/pitch rms", (x) => num(x, 1, " deg")],
  ["thrust_step_sd", "thrust step sd", (x) => num(x, 3)],
  ["heave_buzz_1_3hz", "heave buzz 1-3 Hz", (x) => num(100 * x, 0, " %")],
  ["reversals_per_s", "reversals", (x) => num(x, 2, " /s")],
];
function holdView(h, age) {
  if (!h || age > HEALTH_STALE_S) return [el("div", { class: "note" }, "no /arati/hold_score: is the manager running?")];
  if (!h.trace || !h.values) return [el("span", { class: "big" }, "--"), el("div", { class: "note" }, h.why || "no score yet")];
  const miss = HOLD_ROWS.filter(([k]) => !(h.values[k] !== null && h.values[k] <= h.bars[k]));
  const per = Object.entries(h.per_output || {}).map(([k, v]) => `M${k} ${v[1] === null ? "--" : num(v[1], 1)}`).join("  ");
  return [
    el("span", { class: "big " + (miss.length ? "bad" : "ok") },
      miss.length ? `${miss.length} bar${miss.length > 1 ? "s" : ""} missed` : "holding",
      el("span", { class: "unit" }, ` last ${num(h.span_s, 0)} s${h.armed ? "" : ", disarmed"}`)),
    kv(...HOLD_ROWS.map(([k, label, fmt]) => {
      const x = h.values[k], ok = x !== null && x <= h.bars[k];
      return [label, `${x === null ? "--" : fmt(x)}  (bar ${fmt(h.bars[k])})`, ok ? "" : "bad"];
    })),
    el("div", { class: "note" }, `reversals/s per thruster: ${per || "--"}`),
  ];
}

// The flow path (/arati/flow_path, arati_control/flow_path.py): dead reckoning
// from the downward camera and the board heading only, north up, from where the
// board last armed. Blind time is printed beside the distance it would hide.
function trackView(s) {
  const st = s.st, pts = s.pts || [];
  if (!st || ageS(s.stAt) > HEALTH_STALE_S) return [el("div", { class: "note" }, "no /arati/flow_path: is the downward flow running?")];
  // The map of the run stands on the same path: what the cameras found since the arm.
  const m = s.map && ageS(s.mapAt) <= HEALTH_STALE_S ? s.map : null;
  const things = m ? m.things.filter((t) => t.sure || t.mark) : [];
  const xs = [...pts.map((p) => p[1]), ...things.map((t) => t.y_m)];
  const ys = [...pts.map((p) => -p[0]), ...things.map((t) => -t.x_m)];
  const span = Math.max(0.5, ...xs.map(Math.abs), ...ys.map(Math.abs));
  const k = 90 / span, P = (x, y) => `${(100 + x * k).toFixed(1)},${(100 + y * k).toFixed(1)}`;
  const line = pts.map((p) => P(p[1], -p[0])).join(" ");
  const last = pts.length ? pts[pts.length - 1] : [0, 0];
  const blind = st.blind_s > 0 ? `, blind ${num(st.blind_s, 1)} s in ${st.holes}` : "";
  return [
    el("span", { class: "big" }, `${num(st.from_start_m, 2)} m`,
      el("span", { class: "unit" }, ` from the start, ${num(st.length_m, 2)} m driven${blind}`)),
    svg("svg", { viewBox: "0 0 200 200", class: "track" },
      svg("line", { x1: 100, y1: 4, x2: 100, y2: 196, class: "divider" }),
      svg("line", { x1: 4, y1: 100, x2: 196, y2: 100, class: "divider" }),
      svg("polyline", { points: line, fill: "none", stroke: "currentColor", "stroke-width": 1.5 }),
      svg("circle", { cx: 100, cy: 100, r: 3 }),
      svg("circle", { cx: 100 + last[1] * k, cy: 100 - last[0] * k, r: 4, class: "bad" }),
      ...things.flatMap((t) => [
        svg("circle", { cx: 100 + t.y_m * k, cy: 100 - t.x_m * k, r: Math.max(2, t.sd_m * k), fill: "none",
          stroke: "currentColor", "stroke-dasharray": t.mark ? "2 2" : "none", class: t.mark === "avoid" ? "bad" : "" }),
        svg("text", { x: 104 + t.y_m * k, y: 100 - t.x_m * k, "font-size": 7, fill: "currentColor" },
          `${t.name}${t.mark ? ` (${t.mark})` : ""}`)])),
    el("div", { class: "note" }, m ? `${things.length} thing${things.length === 1 ? "" : "s"} on the map, ${m.things.length - things.length} not sure`
      : "no /arati/around: the manager says nothing about what stands around"),
    el("div", { class: "note" }, `N up, half width ${num(span, 2)} m; lever arm ${st.lever_arm}${st.armed ? "" : "; disarmed"}`),
    boardModelLine(s.bv, ageS(s.bvAt)),
  ];
}

// The board's velocity model in one line. Silence is said as silence: a board
// below firmware rev 21 sends none, and a stale status is not the last one.
function boardModelLine(bv, age) {
  if (!bv || age > HEALTH_STALE_S) return el("div", { class: "note" }, "board model: no status");
  if (!bv.streaming) return el("div", { class: "note" }, "board model: not streaming (firmware before rev 21?)");
  const carried = bv.carried ? "carries both axes" : "not learnt yet";
  const warn = bv.reversed ? "; a thruster input reads REVERSED" : "";
  return el("div", { class: bv.reversed ? "note bad" : "note" },
    `board model: surge ${bv.source_x}, sway ${bv.source_y}, sigma ${num(bv.sigma, 3)} m/s, ${carried}${warn}`);
}

const INSTRUMENTS = {
  // The strip above the console's tabs: what an operator must never have to
  // look for, on every tab, and a mark on each tab whose subject needs an eye.
  Status: {
    title: "Status",
    kind: "status",
    topics: [...STATUS_TOPICS, ...CAMERAS.map(lockTopic)],
    fold: statusFold,
    draw(s) {
      const { cells, tabs } = statusOf(s, Date.now());
      statusDuties(s, tabs);
      return cells.map(statusCell);
    },
  },

  Watch: {
    title: "Watch",
    kind: "status watch",
    topics: [...STATUS_TOPICS, ...CAMERAS.map(lockTopic)],
    fold: statusFold,
    draw(s) {
      const { cells, tabs } = statusOf(s, Date.now());
      statusDuties(s, tabs);
      return cells.filter(([k]) => WATCH_CELLS.includes(k)).map(statusCell);
    },
  },

  Caption: {
    title: "Caption",
    kind: "caption",
    topics: [...CAMERAS.map((c) => hudTopic(c))],
    fold(s, topic, m) {
      const cam = CAMERAS.find((c) => topic === hudTopic(c));
      if (cam) foldCaption(s, m, cam, heard());
    },
    draw(s) {
      const now = Date.now();
      // The layout names the camera; a caption placed by hand with none
      // says each camera's, one line each.
      const cams = s.cfg && CAMERAS.includes(s.cfg.camera) ? [s.cfg.camera] : CAMERAS;
      return cams.map((c) => captionStrip(captionOf(s, c, now), now));
    },
  },

  Vitals: {
    title: "Vitals",
    kind: "vitals",
    topics: ["/arati/state", "/arati/demand", "/arati/esc_rpm", "/arati/thruster_pack", "/diagnostics",
      "/arati/localization/state", "/arati/imu", "/arati/esc_temp", "/arati/doing",
      "/arati/mission/countdown", "/arati/mission_alive"],
    fold(s, topic, m) {
      if (topic === "/arati/mission/countdown") { try { s.cd = JSON.parse(m.data); s.cdAt = heard(); } catch { /* keep */ } }
      else if (topic === "/arati/mission_alive") { s.missionName = m.data; s.aliveAt = heard(); }
      else if (topic === "/arati/state") {
        s.v = m; s.vAt = heard(); noteDepth(s, m.depth_m, s.vAt);
        noteTrace(s, "yh", m.yaw_deg, s.vAt); noteTrace(s, "rh", m.battery_voltage, s.vAt);
      }
      else if (topic === "/arati/esc_temp") foldEscTemp(s, m.data);
      else if (topic === "/arati/doing") { try { s.doing = JSON.parse(m.data); } catch { /* keep */ } }
      else if (topic === "/arati/imu") { s.att = attitudeOf(m); s.aAt = heard(); }
      else if (topic === "/arati/localization/state") { s.loc = m; s.locAt = heard(); noteTrail(s, m, s.locAt); }
      else if (topic === "/arati/demand") { s.demand = m.vector; s.dAt = heard(); }
      else if (topic === "/arati/esc_rpm") { s.rpm = rpmOf(m.data); s.rAt = heard(); }
      else if (topic === "/arati/thruster_pack") { s.pack = m; s.pAt = heard(); noteTrace(s, "ph", m.voltage, s.pAt); }
      else foldDiagnostics(s, m);
    },
    // The drawing keeps its proportions; the height left under it is the
    // untether countdown, the one thing read off this screen at the start of
    // an untethered run (owner 2026-12-18). The view from above lives on in Intent.
    draw(s) {
      const now = Date.now(), c = countdownOf(s, now);
      const name = s.missionName && (now - s.aliveAt) / 1000 <= CD_LINK_S ? s.missionName : (c.phase === "idle" ? "" : s.lastName || "");
      if (s.missionName) s.lastName = s.missionName;
      return [vitalsSvg(vitalsOf(s, now)), el("div", { class: "vcount" }, countdownView(c, name))];
    },
  },

  Vehicle: {
    title: "Vehicle",
    topics: ["/arati/state", "/arati/batighor/operate_state", "/arati/flare_order", "/arati/mission_alive",
      "/diagnostics"],
    fold(s, topic, m) {
      if (topic === "/arati/state") { s.v = m; s.at = heard(); }
      else if (topic === "/diagnostics") foldDiagnostics(s, m);
      // The runner's 2 Hz beat, carrying its name.
      else if (topic === "/arati/mission_alive") { s.missionName = m.data; s.aliveAt = heard(); }
      else if (topic === "/arati/flare_order") { try { s.flare = JSON.parse(m.data); } catch { /* keep */ } }
      else { try { s.crew = JSON.parse(m.data); } catch { /* keep */ } }
    },
    draw(s) {
      const v = s.v, h = s.crew || {};
      if (!v) return [el("div", { class: "note" }, "no /arati/state: is the manager running?")];
      const below = fin(v.depth_m) ? -v.depth_m : NaN;
      return [el("div", { class: "vehicle" }, ...vehicleBody(s, v, h, below))];
    },
  },
  Vision: {
    title: "Vision",
    topics: [...CAMERAS.flatMap((c) => [lockTopic(c), seeingTopic(c), modelTopic(c), classesTopic(c), filterTopic(c)]),
      "/arati/vision/active_camera", STAGES_TOPIC],
    fold(s, topic, m) {
      s.lock = s.lock || {}; s.lockAt = s.lockAt || {}; s.seeing = s.seeing || {}; s.model = s.model || {};
      s.emits = s.emits || {}; s.filter = s.filter || {};
      if (topic === "/arati/vision/active_camera") { s.active = m.data; return; }
      if (topic === STAGES_TOPIC) { try { s.stages = JSON.parse(m.data); s.stagesAt = heard(); } catch { /* keep */ } return; }
      for (const c of CAMERAS) {
        if (topic === lockTopic(c)) { s.lock[c] = m; s.lockAt[c] = heard(); }
        if (topic === seeingTopic(c)) s.seeing[c] = m.data;
        // The detector's own word for which model runs (latched), with its epoch:
        // a mission's model switch shows as the epoch moving.
        if (topic === modelTopic(c)) s.model[c] = `${m.database_location || "--"}  epoch ${m.database_version}`;
        if (topic === classesTopic(c)) s.emits[c] = m.data;
        if (topic === filterTopic(c)) s.filter[c] = m.data;
      }
    },
    draw(s) {
      const out = [];
      for (const c of CAMERAS) {
        // One block per camera; the theme sets them side by side when the tile is wide.
        const cam = [];
        const { rung, id, authority } = rungOf((s.lock || {})[c]);
        const at = (s.lockAt || {})[c];
        const stale = ageS(at) > 1.0;
        const live = s.active === c;
        cam.push(el("div", { class: "row" },
          el("b", { class: live ? "live" : "" }, c), live && el("span", { class: "note" }, "live"),
          stale ? el("span", { class: "stale" }, at ? `lock silent ${num(ageS(at), 1)} s` : "no lock node")
            : el("span", {}, `${id || "--"}  authority ${num(authority, 2)}`)));
        cam.push(el("div", { class: "ladder" }, ...RUNGS.map((r) => {
          const on = !stale && r === rung;
          return el("i", on ? { class: "on", style: `background:${RUNG_COLOUR[r]}` } : {}, r);
        })));
        cam.push(el("div", { class: "bar" }, el("b", { style: `width:${stale || !fin(authority) ? 0 : 100 * Math.min(1, authority)}%;background:${RUNG_COLOUR[rung] || "var(--mb-sea)"}` })));
        const notes = [(s.model || {})[c] && `model ${s.model[c]}`, (s.seeing || {})[c] && `seeing ${s.seeing[c]}`].filter(Boolean);
        if (notes.length) cam.push(el("div", { class: "note" }, notes.join("   ")));
        const k = classesOf((s.emits || {})[c], (s.filter || {})[c]);
        if (k) {
          cam.push(el("div", { class: "note" }, `emits ${k.emits.join(", ") || "nothing: no model loaded"}`));
          cam.push(el("div", { class: k.missing.length ? "err" : "note" },
            k.missing.length ? `filter names ${k.missing.join(", ")}: this model never emits it`
              : `filter ${k.filter.join(", ") || "none, every class"}`));
        }
        // What runs on this camera; an off stage carries the switch that turns
        // it on. The overlay node counts publishers: a topic the graph lists
        // is not a stage that runs (a subscriber alone lists it too).
        // overlay.py says which stages run once a second.
        const st = ageS(s.stagesAt) <= HEALTH_STALE_S ? (s.stages || {})[c] : null;
        if (!st && s.stages) cam.push(el("div", { class: "stale" }, `stages: the overlay node is silent ${num(ageS(s.stagesAt), 0)} s`));
        else if (st) {
          cam.push(el("div", { class: "stages" }, ...st.map((x) => x.on
            ? el("i", { class: "on", title: x.topic }, x.stage)
            : el("i", { class: "off", title: `off: ${x.switch}` }, el("s", {}, x.stage), el("small", {}, x.switch)))));
        } else cam.push(el("div", { class: "note" }, "stages: no word from the overlay node (batighor:=true)"));
        out.push(el("div", { class: "cam" }, ...cam));
      }
      return [el("div", { class: "cams" }, ...out)];
    },
  },

  Navigation: {
    title: "Navigation",
    topics: ["/arati/odom", "/arati/localization/aiding", "/arati/localization/motion", "/arati/localization/fix"],
    fold(s, topic, m) {
      s.track = s.track || []; s.fixes = s.fixes || [];
      if (topic === "/arati/odom") {
        // The anchor moves odometry into the pool frame: a track across it
        // would join two frames, and a fix is drawn only in the frame it is in.
        const frame = (m.header && m.header.frame_id) || "";
        if (s.odom && frame !== s.frame) { s.track = []; s.fixes = []; }
        s.frame = frame;
        s.odom = m; s.at = heard();
        const p = m.pose && m.pose.pose && m.pose.pose.position;
        if (p) {
          s.track.push({ x: p.x, y: p.y, t: s.at });
          while (s.track.length && s.at - s.track[0].t > TRACK_S * 1000) s.track.shift();
        }
      } else if (topic === "/arati/localization/aiding") s.aiding = m.data;
      else if (topic === "/arati/localization/motion") s.motion = m.data;
      else if (m.point) {
        s.nFixes = (s.nFixes || 0) + 1;
        if (((m.header && m.header.frame_id) || "") === (s.frame || "")) { s.fixes.push({ x: m.point.x, y: m.point.y }); if (s.fixes.length > 20) s.fixes.shift(); }
      }
    },
    draw(s) {
      const o = s.odom;
      const p = o && o.pose && o.pose.pose && o.pose.pose.position;
      const tw = o && o.twist && o.twist.twist && o.twist.twist.linear;
      return [
        planView(s.track || [], s.fixes || []),
        kv(["aiding", s.aiding || "--", s.aiding === "aided" ? "live" : "warn"],
          ["motion", s.motion || "--"],
          ["north, east", p ? `${num(p.x, 2)}, ${num(p.y, 2)} m` : "--"],
          ["speed", tw ? `${num(Math.hypot(tw.x, tw.y), 2)} m/s` : "--"],
          ["prop fixes", String(s.nFixes || 0)],
          ["odom age", `${num(ageS(s.at), 1)} s`, ageS(s.at) > 1 ? "warn" : ""]),
      ];
    },
  },

  // The pool, the props and Arati on them, for planning a run as much as
  // watching one: course.py's course file, the filter (anchored, or drawn by
  // its start), its fixes, and the go_to the manager is flying (/arati/doing).
  Map: {
    title: "Map",
    kind: "map",
    topics: MAP_TOPICS,
    fold: foldMap,
    head: (s, done) => el("div", {}, startControl(s, done), mapTools(s, done)),
    act: mapPointer,
    draw: (s) => drawMap(s, false),
  },

  // The same pool, read as the filter's: each fix with the correction it made,
  // the filter's and the flow's velocity as arrows, sigma, and the input ages.
  LocalizationMap: {
    title: "Localization map",
    kind: "map",
    topics: [...MAP_TOPICS, "/arati/odom", "/arati/vision/downward/velocity", FLOW_CAL],
    fold: foldMap,
    head: startControl,
    draw: (s) => drawMap(s, true),
  },

  // The decision layer: the mission, the task it is in and its clock, the
  // verb the manager runs now with what was asked of it, and how each recent
  // one ended (refusals too), whoever sent it.
  // What Arati is trying to do now: the verb's goal against where the
  // vehicle is, whether the error is closing, and what stops it (intentOf).
  Intent: {
    title: "Intent",
    topics: ["/arati/doing", "/arati/move/_action/feedback", "/arati/state", "/arati/odom",
      ...CAMERAS.map(lockTopic), "/arati/mission/task", "/arati/mission_alive", "/diagnostics",
      "/arati/localization/state", "/arati/board_link"],
    fold(s, topic, m) {
      if (topic === "/arati/board_link") { s.link = m; s.linkAt = heard(); return; }
      s.lock = s.lock || {}; s.lockAt = s.lockAt || {};
      if (topic === "/arati/doing") {
        try {
          s.doing = JSON.parse(m.data); s.dAt = heard();
          const n = s.doing.now, key = n ? `${n.verb}@${n.since}` : "";
          if (key !== s.goalKey) { s.goalKey = key; s.hist = {}; s.fb = null; }
        } catch { /* keep */ }
      } else if (topic === "/arati/move/_action/feedback") s.fb = m.feedback || m;
      else if (topic === "/arati/state") { s.v = m; s.vAt = heard(); }
      else if (topic === "/arati/odom") { s.odom = m; s.odomAt = heard(); }
      else if (topic === "/arati/localization/state") { noteTrail(s, m, heard()); return; }
      else if (topic === "/arati/mission_alive") { s.missionName = m.data; s.aliveAt = heard(); }
      else if (topic === "/diagnostics") foldDiagnostics(s, m);
      else if (topic === "/arati/mission/task") {
        try {
          const t = JSON.parse(m.data); t.at = heard();
          s.tasks = [t, ...(s.tasks || []).filter((x) => x.task !== t.task)].slice(0, 8);
        } catch { /* keep */ }
      } else for (const c of CAMERAS) if (topic === lockTopic(c)) { s.lock[c] = m; s.lockAt[c] = heard(); }
      // Each goal's error, kept for the verdict's window.
      const d = s.doing && s.doing.now;
      if (!d) return;
      const spec = VERBS[d.verb] || {};
      const t = heard();
      s.hist = s.hist || {};
      for (const g of goalsOf(d, { ...(spec.defaults || {}), ...(d.fields || {}) }, s)) {
        const h = (s.hist[g.what] = s.hist[g.what] || []);
        if (!h.length || t - h[h.length - 1].t >= 100) h.push({ t, e: Math.abs(g.err) });
        while (h.length && (t - h[0].t) / 1000 > STALL_S) h.shift();
      }
    },
    draw: (s) => [...intentDraw(s, Date.now()), planView(s, Date.now()), boardValues(s, Date.now())],
  },

  Mission: {
    title: "Mission",
    topics: ["/arati/mission_alive", "/arati/mission/task", "/arati/doing", "/diagnostics"],
    fold(s, topic, m) {
      if (topic === "/diagnostics") foldDiagnostics(s, m);
      else if (topic === "/arati/mission_alive") { s.missionName = m.data; s.aliveAt = heard(); }
      else if (topic === "/arati/mission/task") {
        try {
          const t = JSON.parse(m.data); t.at = heard();
          s.tasks = [t, ...(s.tasks || []).filter((x) => !(x.task === t.task && x.state === "running"))].slice(0, 8);
        } catch { /* keep */ }
      } else { try { s.doing = JSON.parse(m.data); s.dAt = heard(); } catch { /* keep */ } }
    },
    draw(s) {
      const live = ageS(s.aliveAt) < MISSION_ALIVE_S && s.missionName;
      const out = [el("div", { class: "row" }, el("span", { class: "note" }, "mission"),
        live ? el("b", { class: "live" }, s.missionName) : el("span", {}, "none running"))];
      // A task's start is latched: it runs only while its mission beats.
      const task = (s.tasks || []).find((t) => t.state === "running");
      if (task && !live) out.push(el("div", { class: "warn" }, `${task.task}: its mission is not running (no beat for ${num(ageS(s.aliveAt), 0)} s); last said running`));
      else if (task) {
        const el_s = task.elapsed_s + ageS(task.at);
        const left = fin(task.deadline_s) ? task.deadline_s - el_s : NaN;
        out.push(kv(["task", task.task, "live"], ["elapsed", clock(el_s)],
          ["deadline", fin(task.deadline_s) ? `${clock(left)} left of ${clock(task.deadline_s)}` : "none", left < 15 ? "warn" : ""],
          ["run budget", fin(task.budget_left_s) ? `${clock(task.budget_left_s - ageS(task.at))} left` : "off"]));
        if (fin(left)) out.push(el("div", { class: "bar" }, el("b", { style: `width:${Math.max(0, Math.min(100, (100 * left) / task.deadline_s))}%;${left < 15 ? "background:var(--mb-amber)" : ""}` })));
      } else out.push(el("div", { class: "note" }, "no task running"));
      const d = s.doing || {};
      const now = d.now;
      out.push(el("h3", {}, el("span", {}, "doing now")));
      const heardMgr = managerHeard(s, Date.now());
      if (s.doing && !heardMgr) out.push(el("div", { class: "warn" }, "the manager is silent: this is its last word, not what runs now"));
      out.push(now ? kv(["verb", now.verb, heardMgr ? "live" : "warn"], ["asked", fieldsText(now.fields) || "defaults"],
        // Both stamps are the manager's clock: the browser's may differ from Kutum's.
        ["for", clock(d.stamp - now.since + ageS(s.dAt))])
        : el("div", { class: "note" }, s.doing ? "nothing: the manager is idle" : "no /arati/doing: is the manager running?"));
      out.push(el("h3", {}, el("span", {}, "recent verbs, newest first")));
      out.push(kv(...(d.recent || []).map((r) => [`${r.verb}`, `${r.state}${fin(r.ended - r.since) ? ` ${num(r.ended - r.since, 1)} s` : ""}${r.message ? `: ${r.message}` : ""}`, STATE_CLASS[r.state] || ""])));
      const done = (s.tasks || []).filter((t) => t.state !== "running");
      if (done.length) {
        out.push(el("h3", {}, el("span", {}, "tasks ended")));
        out.push(kv(...done.map((t) => [t.task, `${t.state} after ${clock(t.elapsed_s)}`, STATE_CLASS[t.state.split(":")[0]] || "err"])));
      }
      return out;
    },
  },

  // The plan beside the map: the mission's file as the runner published it,
  // and the line of it that sent the verb running now (mission.MissionText).
  // Kutum's tmux session, the whole tab (terminalPanel).
  Terminal: {
    title: "Terminal",
    kind: "terminal",
    topics: [],
    head: () => terminalPanel(),
    fold() {},
    draw: () => [],
  },

  // Record any of Arati from here, and tick which missions keep a blackbox
  // (arati_batighor/recording.py, through operate.py's op=record).
  Recording: {
    title: "Recording",
    kind: "recording",
    topics: ["/arati/batighor/operate_state"],
    head: (s, dirty) => recordingPanel(s, dirty),
    fold(s, topic, m) {
      try {
        const h = JSON.parse(m.data);
        s.rec = h.recording || null; s.missions = h.missions || []; s.recAt = Date.now();
        if (s.onState) s.onState();
      } catch { /* keep the last */ }
    },
    draw: (s) => recordingStatus(s),
  },

  Files: {
    title: "Files",
    kind: "files",
    topics: [],
    head: () => filesPanel(),
    fold() {},
    draw: () => [],
  },

  MissionText: {
    title: "Mission text",
    topics: ["/arati/mission/source", "/arati/mission/line", "/arati/mission_alive"],
    fold(s, topic, m) {
      if (topic === "/arati/mission_alive") { s.missionName = m.data; s.aliveAt = heard(); return; }
      try {
        const d = JSON.parse(m.data);
        if (topic === "/arati/mission/source") { s.src = d; s.lines = String(d.text || "").split("\n"); s.at = null; }
        else { s.at = { ...d, t: heard() }; }
      } catch { /* keep */ }
    },
    draw: (s) => missionText(s),
  },

  Thrust: {
    title: "Thrust",
    topics: ["/arati/demand", "/arati/esc_rpm", "/arati/esc_temp", "/arati/state", "/arati/thruster_pack"],
    fold(s, topic, m) {
      if (topic === "/arati/demand") { s.demand = m.vector; s.dAt = heard(); }
      else if (topic === "/arati/esc_temp") foldEscTemp(s, m.data);
      else if (topic === "/arati/esc_rpm") {
        s.rpm = rpmOf(m.data); s.rAt = heard();
        s.peak = Math.max(s.peak || 1000, rpmPeak(s.rpm));
      } else if (topic === "/arati/thruster_pack") { s.pack = m; s.pAt = heard(); }
      else { s.state = m; s.sAt = heard(); }
    },
    draw(s) {
      // A demand not repeated is not the demand now: none rather than the last.
      const d = ageS(s.dAt) <= FRESH_S ? s.demand || {} : {};
      const rpm = s.rpm || [];
      return [
        el("div", { class: "note" }, "the demand sent to the board, -1 to 1 (NaN: a board primitive owns it)"),
        kv(...[["surge", d.x], ["sway", d.y]].map(([k, x]) =>
          [k, el("span", { class: "demand" }, centreBar(x), el("b", {}, num(x, 2)))])),
        el("div", { class: "note" }, rpm.length
          ? `ESC rpm, as each ESC reports it (scale: ${num(s.peak, 0)} rpm)`
          : "no ESC rpm: the board has not announced its ESCs (none is shown as zero)"),
        // As many bars as ESCs the board reports: the hull's count is the board's to say.
        rpm.length ? el("div", { style: `display:grid;grid-template-columns:repeat(${rpm.length},1fr);gap:4px;align-items:end;height:70px` },
          ...rpm.map((r, i) => el("div", { style: "display:flex;flex-direction:column;align-items:center;gap:2px;height:100%;justify-content:flex-end" },
            r === null ? el("span", { class: "note" }, "--")
              : el("div", { style: `width:100%;height:${(100 * Math.abs(r)) / s.peak}%;background:${r < 0 ? "var(--mb-amber)" : "var(--mb-sea)"};border-radius:2px 2px 0 0` }),
            el("span", { class: "note" }, String(i + 1))))) : null,
        el("div", { class: "note" }, (s.temp || []).length
          ? `ESC temperature, last reading of each (warn at ${ESC_TEMP_HOT} C)`
          : "no ESC temperature yet: ESCs unpowered, or a board before srot #198"),
        (s.temp || []).length ? kv(...Array.from(s.temp, (t, i) => [`M${i + 1}`, ...escTempCell(t)])) : null,
        kv(["demand age", `${num(ageS(s.dAt), 1)} s`, ageS(s.dAt) > FRESH_S ? "warn" : ""],
          ["ESC age", `${num(ageS(s.rAt), 1)} s`, ageS(s.rAt) > FRESH_S ? "warn" : ""],
          ["thruster pack", ageS(s.pAt) <= FRESH_S ? num(s.pack && s.pack.voltage, 2, " V") : "--"],
          ["electronics", ageS(s.sAt) <= FRESH_S ? num(s.state && s.state.battery_voltage, 2, " V") : "--"]),
      ];
    },
  },

  // The flow path the downward camera alone says the hull drove, and what the
  // board's velocity model is doing beside it: which source carries each axis
  // (camera, the RPM model, the demand model, or nothing) and its sigma, so a
  // camera gap shows what is holding the velocity.
  Track: {
    title: "Track",
    topics: ["/arati/flow_path", "/arati/flow_path/status", "/arati/board_velocity/status", "/arati/around"],
    fold(s, topic, m) {
      if (topic === "/arati/around") {
        try { s.map = JSON.parse(m.data); s.mapAt = heard(); } catch { /* keep */ }
        return;
      }
      if (topic === "/arati/board_velocity/status") {
        try { s.bv = JSON.parse(m.data); s.bvAt = heard(); } catch { /* keep */ }
        return;
      }
      if (topic === "/arati/flow_path/status") {
        try {
          const st = JSON.parse(m.data);
          if (s.st && st.samples < s.st.samples) s.pts = [];   // restarted on arm or disarm
          s.st = st; s.stAt = heard();
        } catch { /* keep */ }
        return;
      }
      s.pts = s.pts || [];
      s.pts.push([m.point.x, m.point.y]);
      if (s.pts.length > 3000) s.pts.splice(0, s.pts.length - 3000);
    },
    draw: trackView,
  },

  Hold: {
    title: "Hold",
    topics: ["/arati/hold_score"],
    fold(s, topic, m) { try { s.h = JSON.parse(m.data); s.at = heard(); } catch { /* keep */ } },
    draw(s) { return holdView(s.h, ageS(s.at)); },
  },

  // The hull and its power, from the SROT power board over ESP-NOW (HULL_KPA,
  // KILL, the packs) and the board: the same rows as arati-dash's HULL AND
  // POWER panel. A channel older than 2 s is absent and reads "--", never 0:
  // a zero hull pressure would read as a vacuum. The trend is ten minutes of
  // HULL_DKPA, the change since the hull was sealed, because a seal that is
  // going shows as a slope long before a leak sensor gets wet.
  Hull: {
    title: "Hull",
    topics: ["/arati/board_link", "/arati/thruster_pack", "/arati/state"],
    fold(s, topic, m) {
      if (topic === "/arati/thruster_pack") { s.pack = m; s.pAt = heard(); return; }
      if (topic === "/arati/state") { s.st = m; s.sAt = heard(); return; }
      s.l = m; s.at = heard();
      const d = hullNamed(m, "HULL_DKPA");
      if (d !== null) {
        const now = Date.now(); s.trend = (s.trend || []).filter((p) => now - p[0] <= HULL_TREND_S * 1000);
        if (!s.trend.length || now - s.trend[s.trend.length - 1][0] >= 2000) s.trend.push([now, d]);
      }
    },
    draw(s) {
      if (!s.l || ageS(s.at) > HEALTH_STALE_S) return [el("div", { class: "note" }, "no /arati/board_link: is the manager running?")];
      const v = (k) => hullNamed(s.l, k);
      const air = v("HULL_C");
      const kpa = v("HULL_KPA"), dkpa = v("HULL_DKPA"), leak = v("LEAK"), kill = v("KILL"), fault = v("KILL_FAULT");
      const kst = v("KILL_ST"), inh = v("KILL_INH");
      const gaps = v("ESPN_GAPS"), gapms = v("ESPN_GAPMS"), curr = v("CURR"), wtemp = v("WTEMP");
      const pack = ageS(s.pAt) <= FRESH_S && s.pack ? s.pack.voltage : null;
      const rail = ageS(s.sAt) <= FRESH_S && s.st ? s.st.battery_voltage : null;
      const link = kpa !== null || kill !== null;
      return [
        el("span", { class: "big" }, kpa === null ? "--" : num(kpa, 1), el("span", { class: "unit" }, " kPa inside the hull")),
        el("div", { class: dkpa === null ? "note" : "" }, dkpa === null
          ? (kpa === null ? "no power-board link: hull pressure unknown" : "no sealed reference yet (HULL_REF_KPA)")
          : `${dkpa >= 0 ? "+" : ""}${num(dkpa, 2)} kPa since sealed`),
        hullTrend(s.trend || []),
        kv(["leak", leak === null ? "--" : leak >= 0.5 ? "WET" : "dry", leak === null ? "stale" : leak >= 0.5 ? "bad" : ""],
          killRow(kst, kill, fault, inh),
          ["esp-now", gaps === null ? "--" : `${num(gaps, 0)} gaps, longest ${num(gapms, 0)} ms${link ? "" : "  (no link now)"}`, link ? "" : "stale"],
          ["thrusters", pack === null ? "--" : num(pack, 2, " V")],
          ["electronics", fin(rail) ? num(rail, 2, " V") : "--"],
          ["current", curr === null ? "--" : num(curr, 1, " A")],
          ["air inside", air === null ? "-- (no HULL_C yet)" : num(air, 1, " C"), air === null ? "stale" : ""],
          ["water", wtemp === null ? "--" : num(wtemp, 1, " C")]),
      ];
    },
  },

  Link: {
    title: "Link",
    topics: ["/arati/board_link"],
    fold(s, topic, m) { s.l = m; s.at = heard(); },
    draw(s) {
      const l = s.l;
      if (!l) return [el("div", { class: "note" }, "no /arati/board_link")];
      // The manager sends it once a second; older, it is the line as it was.
      if (ageS(s.at) > HEALTH_STALE_S) return [el("div", { class: "stale" }, `board_link silent ${num(ageS(s.at), 0)} s: the manager is not publishing`)];
      const use = l.capacity_bytes_per_s > 0 ? l.bytes_per_s / l.capacity_bytes_per_s : NaN;
      return [
        el("span", { class: "big" }, num(100 * use, 0), el("span", { class: "unit" }, "% of the line")),
        el("div", { class: "bar" }, el("b", { style: `width:${fin(use) ? Math.min(100, 100 * use) : 0}%;${use > 0.8 ? "background:var(--mb-amber)" : ""}` })),
        kv(["bytes/s", num(l.bytes_per_s, 0)],
          ["board drops", num(l.board_drop_pct, 1, " %"), l.board_drop_pct > 1 ? "warn" : ""],
          ["board errors", num(l.board_errors, 0)],
          ["message types", String((l.rates || []).length)],
          ["named channels", String((l.named || []).length)]),
        el("div", { class: "note" }, "frames per second, by message"),
        kv(...[...(l.rates || [])].sort((a, b) => b.hz - a.hz).map((r) => [r.type, num(r.hz, 1, " Hz")])),
        el("div", { class: "note" }, "the board's named channels (-- once stale)"),
        kv(...[...(l.named || [])].sort((a, b) => a.name.localeCompare(b.name))
          .map((n) => [n.name, num(n.value, 3), n.age_s > 2 ? "stale" : ""])),
      ];
    },
  },

  // Photons to thrust (chain.py): each stage's rate and how old its data is
  // when seen. A bar per stage scales with its age; a stage with no stamp has
  // a rate and "--", and what the board does not send is listed with its ask.
  Chain: {
    title: "Chain",
    // chain.py publishes it twice a second.
    topics: ["/arati/batighor/chain"],
    fold(s, topic, m) { try { s.c = JSON.parse(m.data); s.at = heard(); } catch { /* keep */ } },
    draw(s) {
      const c = s.c;
      if (!c) return [el("div", { class: "note" }, "no /arati/batighor/chain: is the chain meter running?")];
      const rows = (c.order || []).map((k) => c.stages[k]);
      const worst = Math.max(1, ...rows.map((r) => (fin(r.age_ms_p95) ? r.age_ms_p95 : 0)));
      const out = [chainSvg(chainBoxes(c)), el("div", { class: "note" }, `age when seen, p50 / p95 over ${num(c.window_s, 0)} s`)];
      for (const r of rows) {
        // n > 0 with no rate is one message in the window: heard, not silent.
        const quiet = !(r.n > 0) || (fin(r.last_s) && r.last_s > 2);
        out.push(kv([r.label,
          quiet ? (r.idle ? `silent ${r.idle}` : "silent")
            : `${fin(r.hz) ? num(r.hz, 1, " Hz") : `${r.n} msg`}   ${num(r.age_ms_p50, 1)} / ${num(r.age_ms_p95, 1)} ms`,
          quiet && !r.idle ? "stale" : ""]));
        if (!quiet && fin(r.age_ms_p50)) {
          out.push(el("div", { class: "bar" }, el("b", { style: `width:${Math.min(100, (100 * r.age_ms_p50) / worst)}%` })));
        }
        if (r.ask) out.push(el("div", { class: "note" }, r.ask));
      }
      out.push(el("div", { class: "note" }, "not sent by the board"));
      out.push(kv(...(c.not_sent || []).map((n) => [n.label, n.ask, "stale"])));
      out.push(kv(["view age", `${num(ageS(s.at), 1)} s`, ageS(s.at) > 2 ? "warn" : ""]));
      return out;
    },
  },

  Health: {
    title: "Health",
    topics: ["/diagnostics"],
    fold: (s, topic, m) => foldDiagnostics(s, m),
    // Kutum's rows have their own instrument beside this one; shown here too
    // they pushed the board's rows off a small panel.
    draw: (s) => [healthRows(healthNow(s, Date.now()), "!kutum.")],
  },

  // Kutum's own rows (clock, disk, Hailo, power, temperature), on their own.
  Kutum: {
    title: "Kutum",
    topics: ["/diagnostics"],
    fold: (s, topic, m) => foldDiagnostics(s, m),
    draw: (s) => [healthRows(healthNow(s, Date.now()), "kutum.")],
  },
};

// The last message of every topic an instrument read, and when it came, for
// this app session. Lichtblick hands a panel only what arrives after it
// mounts: a latched topic (the course, the mission's text, /arati/doing)
// arrives once, so a panel opened on a second tab, or re-laid-out, waited for
// a change that might never come. A panel that mounts is handed these first,
// at their own arrival times, so an old one reads as old.
const LAST = new Map();

function foldAt(spec, s, topic, m, at, rx) {
  HEARD = at;
  SENT = rx || null;
  try { spec.fold(s, topic, m); } finally { HEARD = 0; SENT = null; }
}

function makePanel(spec) {
  return (context) => {
    if (typeof context.setDefaultPanelTitle === "function") context.setDefaultPanelTitle(spec.title);
    const root = mount(context, spec.kind);
    // The Vitals window is a dash, not a workbench: its first start closes
    // the app's left sidebar, once per profile, so the operator can open it
    // again and it stays open.
    if (spec.kind === "vitals") setTimeout(() => {
      try {
        if (localStorage.getItem("mb.vitals.sidebar")) return;
        const b = document.querySelector('[data-testid="left-sidebar-button"]');
        if (b && /^Hide/.test(b.getAttribute("aria-label") || "")) b.click();
        localStorage.setItem("mb.vitals.sidebar", "closed");
      } catch { /* no storage: leave the sidebar as it is */ }
    }, 1500);
    // The panel's config from the layout (views.instrument(name, **config)).
    const s = { cfg: context.initialState || {} };
    let dirty = true;
    // A control built once (spec.head): a redrawn button can lose its click.
    if (spec.head) root.append(spec.head(s, () => { dirty = true; }));
    const box = el("div", { class: "body" });
    root.append(box);
    if (spec.act) spec.act(s, box, () => { dirty = true; });
    for (const topic of spec.topics) {
      const last = LAST.get(topic);
      if (last) foldAt(spec, s, topic, last.m, last.at, last.rx);
    }
    context.subscribe(spec.topics.map((topic) => ({ topic })));
    context.watch("currentFrame");
    context.onRender = (renderState, done) => {
      for (const ev of renderState.currentFrame || []) {
        const at = Date.now();
        LAST.set(ev.topic, { m: ev.message, at, rx: ev.receiveTime });
        foldAt(spec, s, ev.topic, ev.message, at, ev.receiveTime);
        dirty = true;
      }
      done();
    };
    const draw = () => {
      // A drawing that fits its panel needs the panel's size: the map's last
      // box, read before it is replaced (one redraw late on a resize).
      const was = box.querySelector("svg.map");
      if (was) { const r = was.getBoundingClientRect(); s.mapPx = { w: r.width, h: r.height }; }
      box.replaceChildren(...spec.draw(s).filter(Boolean));
    };
    // Ages move with no message, and a silent node is what an operator must see.
    const tick = setInterval(() => { dirty = true; }, 1000);
    let raf = 0;
    const loop = setInterval(() => {
      if (!dirty) return;
      dirty = false;
      cancelAnimationFrame(raf);
      raf = requestAnimationFrame(draw);
    }, REDRAW_MS);
    draw();
    return () => { clearInterval(tick); clearInterval(loop); cancelAnimationFrame(raf); };
  };
}

// -- the desktop app's layouts, kept in step with Kutum's --------------------
// The desktop app imports a layout file once and keeps its own copy in
// IndexedDB (`lichtblick-layouts`, keyed by the file it came from), so a view
// changed on Kutum never reached it. This runs once per app start, in the
// app's own page: each copy that came from one of Kutum's files and that the
// operator has not edited (`working` empty) takes Kutum's version; an edited
// one is left as the operator made it. The browser reads Kutum's copy anyway.

// Pure: which stored records to replace with which served data, and which are
// held back because the operator edited them. `served` is {name: data}.
// Exported for the test.
// Did the operator change anything the layout file says? Every value the
// baseline holds must still be in the working copy. Keys the working copy
// adds are not edits: the app writes its defaults (cameraState, publish,
// showXAxisLabels...) into a panel's config when the panel first mounts,
// choosing a tab writes the Tab panel's activeTabIdx, and a 3D panel writes
// its camera back as it renders (an angle of 200 returns as -160, the
// distance creeps). Counting any of them as an edit kept the console from
// ever taking Kutum's layout again. Where the camera looks is a view, like
// the open tab, so Kutum's camera replaces it.
function said(base, work) {
  if (Array.isArray(base) || base === null || typeof base !== "object") return JSON.stringify(base) === JSON.stringify(work);
  if (work === null || typeof work !== "object" || Array.isArray(work)) return false;
  return Object.keys(base).every((k) => said(base[k], work[k]));
}

function unedited(base, work) {
  const cfg = (d) => (d && d.configById) || {};
  // Global variables are selections made while watching (the track the
  // Detectors panel follows), like the open tab: not the layout's design.
  const { configById: bc, globalVariables: bg, ...bRest } = base || {};
  const { configById: wc, globalVariables: wg, ...wRest } = work || {};
  if (!said(bRest, wRest)) return false;
  return Object.entries(cfg(base)).every(([id, c]) => {
    if (!(id in cfg(work))) return false;
    if (id.startsWith("Tab!") && c) { const { activeTabIdx, ...rest } = c; return said(rest, cfg(work)[id]); }
    if (id.startsWith("3D!") && c) { const { cameraState, ...rest } = c; return said(rest, cfg(work)[id]); }
    return said(c, cfg(work)[id]);
  });
}

function layoutUpdates(records, served, now) {
  const update = [], edited = [];
  for (const r of records) {
    const L = r && r.layout;
    const name = L && typeof L.from === "string" ? L.from.replace(/\.json$/, "") : null;
    if (!name || !(name in served)) continue;
    let data = served[name];
    const old_rev = L.working && olderRev(L.working.data, data);
    if (!old_rev && JSON.stringify(L.baseline && L.baseline.data) === JSON.stringify(data)) continue;
    if (old_rev) {
      data = takeKutums(L.working.data, L.working.data, data);
    } else if (L.working) {
      const old = L.baseline && L.baseline.data;
      if (!unedited(old, L.working.data)) { edited.push(name); continue; }
      data = takeKutums(old, L.working.data, data);
    }
    update.push({ ...r, layout: { ...L, baseline: { data, savedAt: now }, working: undefined } });
  }
  return { update, edited };
}

// Kutum's layout `data`, with what the app added to `old` in `work` kept
// beneath it: its defaults, any setting made in a key the file never wrote,
// the tab that was open and the selections made while watching.
function takeKutums(old, work, data) {
  const was = (work && work.configById) || {};
  const oldCfg = (old && old.configById) || {};
  const cfg = { ...(data.configById || {}) };
  for (const id of Object.keys(cfg)) {
    const w = was[id];
    if (!w || typeof w !== "object") continue;
    const added = Object.fromEntries(Object.entries(w).filter(([k]) => !(k in (oldCfg[id] || {}))));
    cfg[id] = { ...added, ...cfg[id] };
    if (id.startsWith("Tab!") && Number.isInteger(w.activeTabIdx) && w.activeTabIdx < (cfg[id].tabs || []).length) cfg[id].activeTabIdx = w.activeTabIdx;
  }
  const vars = work && work.globalVariables;
  const mine = data.globalVariables;
  return { ...data, configById: cfg, ...(vars && mine ? { globalVariables: { ...mine, ...vars, ...(mine.layoutRev ? { layoutRev: mine.layoutRev } : {}) } } : {}) };
}

// True when `work` was made from another revision of Kutum's `data` (views.py
// stamps `layoutRev`; a copy with none is older than the stamp).
function olderRev(work, data) {
  const rev = (d) => d && d.globalVariables && d.globalVariables.layoutRev;
  return Boolean(rev(data)) && rev(work) !== rev(data);
}

// In a browser, Lichtblick replaces a layout's baseline with Kutum's on load
// and keeps its working copy over it, so the console goes on drawing an old
// layout (B-152). A working copy made from another revision is dropped, with
// the open tab and the watched selections kept. A copy of the current
// revision is an operator's and stays. Pure; exported for the test.
function staleWorking(records) {
  const update = [];
  for (const r of records) {
    const L = r && r.layout;
    if (!L || !L.working || !L.baseline || !olderRev(L.working.data, L.baseline.data)) continue;
    update.push({ ...r, layout: { ...L, baseline: { ...L.baseline, data: takeKutums(L.working.data, L.working.data, L.baseline.data) }, working: undefined } });
  }
  return update;
}

// Nothing of an operator's is lost without a copy: the dropped one stays in
// this browser under this key, one per layout.
function keepCopy(L) {
  try { localStorage.setItem(`arati.batighor.replaced.${L.name}`, JSON.stringify(L.working.data)); } catch { /* full or blocked */ }
}

const idb = (req) => new Promise((ok, no) => { req.onsuccess = () => ok(req.result); req.onerror = () => no(req.error); });

// Batighor's own address: the page's origin in a browser (Kutum serves it),
// and in the desktop app whoever it last connected to, on 8000 there.
async function kutumBase() {
  if (typeof location !== "undefined" && /^https?:$/.test(location.protocol)) return location.origin;
  if (typeof indexedDB === "undefined") return null;
  const recents = await idb(indexedDB.open("lichtblick-recents"));
  const list = (await idb(recents.transaction("recents").objectStore("recents").getAll())).flat();
  recents.close();
  const url = list.map((x) => x && x.extra && x.extra.url).find((u) => typeof u === "string" && u.startsWith("ws"));
  return url ? `http://${new URL(url).hostname}:8000` : null;
}

// The Files panel: the missions and the deck on Kutum, read only
// (shelves.py). Built once in `head`, so a click is never lost to a redraw.
// Kutum's tmux session, drawn natively in the panel. ttyd (started by arati-up on
// TERMINAL_PORT) runs `tmux attach`; the panel speaks ttyd's WebSocket protocol and
// draws with xterm.js (vendored beside this file, wrapped in by panels.py as XTERM).
// Not an iframe: the Lichtblick desktop app serves its page from file:// under
// `default-src 'self'` and refuses to frame another site (net::ERR_BLOCKED_BY_CSP,
// 1.31, 2026-12-18), while its WebSocket connections are allowed.
const TERMINAL_PORT = 7681;
// ttyd 1.7 frames: the first byte says what the rest is.
const TTY_IN = "0", TTY_RESIZE = "1", TTY_OUT = 48, TTY_TITLE = 49;
const TERM_THEME = {
  background: "#05070c", foreground: "#e4e8ef", cursor: "#22d3c5", cursorAccent: "#05070c",
  selectionBackground: "#2b3448", black: "#0b0f17", brightBlack: "#5b6475",
  red: "#ff2a14", brightRed: "#ff5a48", green: "#22d3c5", brightGreen: "#5ee8dc",
  yellow: "#f88701", brightYellow: "#ffab45", blue: "#5a8dff", brightBlue: "#8aaeff",
  magenta: "#c07bff", brightMagenta: "#d6a6ff", cyan: "#22d3c5", brightCyan: "#7af0e6",
  white: "#c9d1dc", brightWhite: "#ffffff",
};
function terminalPanel() {
  if (typeof document !== "undefined" && XTERM_CSS && !document.querySelector("style[data-xterm]")) {
    const st = document.createElement("style"); st.dataset.xterm = "1"; st.textContent = XTERM_CSS;
    document.head.appendChild(st);
  }
  const say = el("div", { class: "note term-note" }, "terminal: finding Kutum");
  const host = el("div", { class: "term" });
  const root = el("div", { class: "term-root" }, say, host);
  const term = new XTERM.Terminal({
    fontFamily: '"Zed Mono", "JetBrains Mono", ui-monospace, monospace', fontSize: 13, lineHeight: 1.1,
    cursorBlink: true, cursorStyle: "bar", scrollback: 4000, allowProposedApi: true, theme: TERM_THEME,
    // tmux draws box lines and the status bar's glyphs; let the font's own glyphs join.
    customGlyphs: true, minimumContrastRatio: 1,
  });
  // Unicode 11 widths, so the status bar's glyphs take the cells tmux counted.
  if (XTERM_UNICODE11) { term.loadAddon(new XTERM_UNICODE11.Unicode11Addon()); term.unicode.activeVersion = "11"; }
  const enc = new TextEncoder(), dec = new TextDecoder();
  let ws = null, opened = false, retry = null;
  const send = (kind, body) => { if (ws && ws.readyState === 1) ws.send(enc.encode(kind + body)); };
  // Columns and rows from the box xterm draws into and its measured cell size.
  const fit = () => {
    const core = term._core, cell = core && core._renderService && core._renderService.dimensions;
    const w = cell && cell.css && cell.css.cell.width, h = cell && cell.css && cell.css.cell.height;
    if (!w || !h || !host.clientWidth || !host.clientHeight) return;
    const cols = Math.max(20, Math.floor((host.clientWidth - 12) / w));
    const rows = Math.max(5, Math.floor((host.clientHeight - 8) / h));
    if (cols !== term.cols || rows !== term.rows) term.resize(cols, rows);
  };
  term.onResize(({ cols, rows }) => send(TTY_RESIZE, JSON.stringify({ columns: cols, rows })));
  // tmux's copy arrives as OSC 52 (set-clipboard on): put it on the operator's clipboard.
  term.parser.registerOscHandler(52, (data) => {
    const b64 = data.slice(data.indexOf(";") + 1);
    if (b64 && b64 !== "?" && navigator.clipboard) {
      try { navigator.clipboard.writeText(new TextDecoder().decode(Uint8Array.from(atob(b64), (c) => c.charCodeAt(0)))).catch(() => {}); } catch (_) { /* not base64 */ }
    }
    return true;
  });
  // Ctrl+Shift+C copies xterm's own selection (Shift+drag makes one past tmux's mouse);
  // Ctrl+Shift+V pastes. Plain Ctrl+C stays an interrupt.
  term.attachCustomKeyEventHandler((e) => {
    if (e.type !== "keydown" || !e.ctrlKey || !e.shiftKey) return true;
    if (e.code === "KeyC" && term.hasSelection()) { navigator.clipboard && navigator.clipboard.writeText(term.getSelection()).catch(() => {}); return false; }
    if (e.code === "KeyV" && navigator.clipboard) { navigator.clipboard.readText().then((t) => t && term.paste(t)).catch(() => {}); return false; }
    return true;
  });
  term.onData((d) => send(TTY_IN, d));
  term.onBinary((d) => send(TTY_IN, d));
  const connect = async () => {
    clearTimeout(retry);
    const base = await kutumBase().catch(() => null);
    if (!base) { say.textContent = "terminal: no Kutum to ask, connect first; retrying"; retry = setTimeout(connect, 3000); return; }
    const hostname = new URL(base).hostname;
    say.textContent = `terminal: connecting to ${hostname}:${TERMINAL_PORT}`;
    ws = new WebSocket(`ws://${hostname}:${TERMINAL_PORT}/ws`, ["tty"]);
    ws.binaryType = "arraybuffer";
    ws.onopen = () => {
      fit();
      ws.send(enc.encode(JSON.stringify({ AuthToken: "", columns: term.cols, rows: term.rows })));
      say.textContent = `Kutum's tmux, live   prefix: backtick   windows: 1 dash  2 raw  3 bag  4 shell   copy: drag or Ctrl+Shift+C   paste: Ctrl+Shift+V`;
      term.focus();
    };
    ws.onmessage = (e) => {
      const d = new Uint8Array(e.data);
      if (d[0] === TTY_OUT) term.write(d.subarray(1));
      else if (d[0] === TTY_TITLE) say.title = dec.decode(d.subarray(1));
    };
    ws.onclose = () => {
      ws = null;
      term.write("\r\n\x1b[38;2;248;135;1m-- the terminal closed; reconnecting. On Kutum: arati-up --\x1b[0m\r\n");
      say.textContent = "terminal: not connected, retrying every 3 s (On Kutum: arati-up)";
      retry = setTimeout(connect, 3000);
    };
  };
  // xterm needs its box in the page before it can measure: open once it has a size.
  const ro = new ResizeObserver(() => {
    if (!opened && host.clientWidth && host.clientHeight) {
      // The DOM renderer: xterm's WebGL addon drew every glyph a fraction of its cell
      // at the desktop app's 2.5x scale (2026-12-18), so it is not loaded yet.
      // Zed Mono first: xterm measures its cell once, at open, and a cell measured
      // on the fallback face stays wrong after the real one arrives.
      opened = true;
      const ready = document.fonts && document.fonts.load ? document.fonts.load('13px "Zed Mono"') : Promise.resolve();
      ready.catch(() => {}).then(() => { term.open(host); fit(); connect(); });
      return;
    }
    if (opened && term.element) fit();
  });
  ro.observe(host);
  return root;
}

// What a profile records, in the operator's words; recording.py holds the arguments.
const REC_WHAT = {
  everything: "every topic, raw images left out: the blackbox's set",
  telemetry: "the vehicle and the board: state, IMU, demand, ESCs, link, verbs, log",
  training: "for training: every camera's own picture 5 times a second, with all the vehicle felt and did",
  vision: "every camera topic and the detections, JPEG not raw",
  custom: "the topics your regex matches",
};
const REC_FORMAT = {
  zstd_fast: "MCAP, zstd fast (default)", zstd_small: "MCAP, zstd small (slower, smaller)",
  fastwrite: "MCAP, no compression, no index (fastest write)", none: "MCAP, uncompressed",
  sqlite3: "SQLite .db3 (older tools)",
};

function recordingPanel(s, dirty) {
  const msg = el("div", { class: "msg" });
  const say = (t, bad) => { msg.textContent = t; msg.className = `msg${bad ? " bad" : ""}`; dirty(); };
  const call = async (cmd, fields) => {
    const who = readName();
    if (!who) { say("type your name in the Drive tab first: the log says who recorded", true); return; }
    try {
      const r = await callAny("/arati/batighor/operate", { who, op: "record", cmd, mission: "", confirms: [],
        fields_json: JSON.stringify(fields || {}) });
      say(r.message || (r.ok ? "ok" : "refused"), !r.ok);
    } catch (e) { say(`Kutum did not answer: ${e && e.message ? e.message : e}`, true); }
  };
  const profile = el("select", { "aria-label": "profile" },
    ...Object.keys(REC_WHAT).map((k) => el("option", { value: k }, k)));
  const fmt = el("select", { "aria-label": "format" },
    ...Object.entries(REC_FORMAT).map(([k, v]) => el("option", { value: k }, v)));
  const regex = el("input", { placeholder: "^/arati/(state|imu|demand)$", size: "34", "aria-label": "topic regex" });
  const what = el("div", { class: "note" });
  const showWhat = () => { what.textContent = REC_WHAT[profile.value]; regex.style.display = profile.value === "custom" ? "" : "none"; };
  profile.addEventListener("change", showWhat);
  showWhat();
  const start = el("button", { class: "go", onclick: () => call("start", { profile: profile.value, format: fmt.value, regex: regex.value }) }, "Record");
  const stop = el("button", { class: "danger", onclick: () => call("stop") }, "Stop");
  // One tick per mission; the list is the deck's, so it holds for a shell's run too.
  const boxes = el("div", { class: "rec-boxes" });
  s.onState = () => {
    const on = new Set((s.rec && s.rec.blackbox) || []);
    const names = s.missions && s.missions.length ? s.missions : [...on];
    if (boxes.dataset.names !== names.join(",")) {
      boxes.dataset.names = names.join(",");
      boxes.replaceChildren(...(names.length ? names.map((n) => {
        const c = el("input", { type: "checkbox", "data-m": n, "aria-label": `blackbox ${n}` });
        c.addEventListener("change", () => call("blackbox", { mission: n, on: c.checked }));
        return el("label", { class: "rec-box" }, c, el("span", {}, n));
      }) : [el("div", { class: "note" }, "no missions listed yet: is batighor:=true running on Kutum?")]));
    }
    for (const c of boxes.querySelectorAll("input")) if (document.activeElement !== c) c.checked = on.has(c.dataset.m);
    const live = !!(s.rec && s.rec.now);
    start.disabled = live; stop.disabled = !live;
  };
  s.onState();
  // Two parts around the live status the body draws: the CSS orders them
  // controls, status, blackbox, so what records now sits under its buttons.
  return el("div", { class: "rec" },
    el("div", { class: "rec-ctl" },
      el("h3", {}, el("span", {}, "record now")),
      el("div", { class: "row" }, profile, fmt, start, stop),
      el("div", { class: "row" }, regex), what, msg),
    el("div", { class: "rec-bb" },
      el("h3", {}, el("span", {}, "blackbox: these missions record themselves on every run")),
      boxes,
      el("div", { class: "note" }, "a ticked mission writes <run>/blackbox/<mission>-<time>/: its own bag and verdict.json. ",
        "Read one on Kutum: tools/pool/blackbox.py show latest")));
}

function recordingStatus(s) {
  const r = s.rec;
  if (!r) return [el("div", { class: "note" }, "no word from Kutum: is batighor:=true running on Kutum?")];
  const out = [];
  if (r.now) {
    out.push(el("div", { class: "rec-live" }, el("b", {}, "● REC"), ` ${r.now.profile}`, el("span", { class: "note" }, `  ${r.now.format}`)));
    out.push(kv(["for", clock(r.now.for_s + (Date.now() - s.recAt) / 1000)], ["size", `${num(r.now.size_mb, 1)} MB`],
      ["by", r.now.who], ["to", r.now.path], ...(r.now.regex ? [["topics", r.now.regex]] : [])));
  } else out.push(el("div", { class: "note" }, "nothing is recording from here (arati-up keeps its session bag either way)"));
  if (r.last) {
    out.push(el("h3", {}, el("span", {}, "last recording")));
    out.push(kv(["what", `${r.last.profile}, ${r.last.format}`], ["size", `${num(r.last.size_mb, 1)} MB`],
      ["took", clock(r.last.ended - r.last.since)], ["in", r.last.path]));
  }
  out.push(el("h3", {}, el("span", {}, "where")));
  out.push(kv(["run folder", r.run_dir], ["free", fin(r.free_gb) ? `${num(r.free_gb, 1)} GB` : "--", fin(r.free_gb) && r.free_gb < 2 ? "warn" : ""],
    ["blackbox on", (r.blackbox || []).join(", ") || "no mission"]));
  return out;
}

function filesPanel() {
  const list = el("div", { class: "files-list" });
  const view = el("pre", { class: "files-view" }, "pick a file");
  const title = el("div", { class: "files-title note" }, "");
  let base = null, picked = null;
  const show = async (shelf, path) => {
    picked = `${shelf}/${path}`;
    title.textContent = `${shelf}/${path}  (read only)`;
    for (const b of list.querySelectorAll("button")) b.classList.toggle("on", b.dataset.key === picked);
    try {
      const r = await fetch(`${base}/files/${encodeURIComponent(shelf)}/${path.split("/").map(encodeURIComponent).join("/")}`, { cache: "no-store" });
      view.textContent = r.ok ? await r.text() : `not shown: ${(await r.text()).trim()}`;
    } catch (e) { view.textContent = `Kutum did not answer: ${e}`; }
  };
  const load = async () => {
    base = base || await kutumBase().catch(() => null);
    if (!base) { list.replaceChildren(el("div", { class: "note" }, "no Kutum to ask: connect first")); return; }
    try {
      const shelves = await (await fetch(`${base}/files/index.json`, { cache: "no-store" })).json();
      list.replaceChildren(...Object.entries(shelves).flatMap(([shelf, files]) => [
        el("div", { class: "lbl" }, `${shelf} (${files.length})`),
        ...(files.length ? files.map((f) => el("button", { class: `file${`${shelf}/${f.path}` === picked ? " on" : ""}`,
          "data-key": `${shelf}/${f.path}`, "aria-label": f.path,
          title: `${f.path}: ${num(f.size / 1024, 1)} KB, ${new Date(f.mtime * 1000).toLocaleString()}${f.why ? `; cannot be shown: ${f.why}` : ""}`,
          ...(f.why ? { disabled: "" } : {}),
          onclick: () => show(shelf, f.path) }, f.why ? `${f.path} (${f.why})` : f.path))
          : [el("div", { class: "note" }, "empty or not on this machine")]),
      ]));
    } catch (e) { list.replaceChildren(el("div", { class: "note" }, `Kutum did not answer: ${e}`)); }
  };
  load();
  return el("div", { class: "files" },
    el("div", { class: "files-side" }, el("button", { class: "file refresh", onclick: () => { load(); if (picked) show(...picked.split(/\/(.*)/s, 2)); } }, "refresh"), list),
    el("div", { class: "files-main" }, title, view));
}

async function syncLayouts() {
  if (typeof location === "undefined" || typeof indexedDB === "undefined") return;
  if (/^https?:$/.test(location.protocol)) {
    // The app replaces a baseline with Kutum's some seconds after this runs
    // (seen in Chrome, 2026-11-25: the first pass found the working copy
    // still matching the old baseline), so look again until it has.
    for (const wait of BROWSER_SYNC_S) {
      await new Promise((ok) => setTimeout(ok, wait * 1000));
      if (await syncBrowserLayouts()) return;
    }
    // Nothing stale left: a later deploy in this tab may reload it again.
    try { sessionStorage.removeItem("arati.batighor.staleWorking"); } catch { /* none */ }
    return;
  }
  if (location.protocol !== "file:") return;
  const KEY = "arati.batighor.layoutSync";
  const kutum = await kutumBase();
  if (!kutum) return;
  const base = `${kutum}/layouts/`;
  const names = await (await fetch(base + "index.json", { cache: "no-store" })).json();
  const served = {};
  for (const n of names) served[n] = await (await fetch(`${base}${encodeURIComponent(n)}.json`, { cache: "no-store" })).json();
  const db = await idb(indexedDB.open("lichtblick-layouts"));
  const store = () => db.transaction("layouts", "readwrite").objectStore("layouts");
  const { update, edited } = layoutUpdates(await idb(store().getAll()), served, new Date().toISOString());
  for (const r of update) await idb(store().put(r));
  db.close();
  if (edited.length) console.warn(`[batighor] kept your edits to ${edited.join(", ")}; Revert in the layout's menu takes Kutum's`);
  if (!update.length) { try { sessionStorage.removeItem(KEY); } catch { /* none */ } return; }
  console.info(`[batighor] ${update.length} layout(s) taken from Kutum: ${update.map((r) => r.layout.name).join(", ")}`);
  // The app read the old copies before this ran: one reload shows the new ones.
  // Guarded, so a copy the app rewrites cannot reload it forever.
  const mark = update.map((r) => r.layout.name).join(",");
  try {
    if (sessionStorage.getItem(KEY) === mark) return;
    sessionStorage.setItem(KEY, mark);
  } catch { return; }
  location.reload();
}

// The browser's half of the sync: drop working copies made of an old layout.
// True when it reloaded the page.
const BROWSER_SYNC_S = [0, 4, 6, 10];
async function syncBrowserLayouts() {
  const KEY = "arati.batighor.staleWorking";
  const db = await idb(indexedDB.open("lichtblick-layouts"));
  if (!db.objectStoreNames.contains("layouts")) { db.close(); return false; }
  const store = () => db.transaction("layouts", "readwrite").objectStore("layouts");
  const records = await idb(store().getAll());
  const update = staleWorking(records);
  for (const r of records) if (update.some((u) => u.layout.name === r.layout?.name)) keepCopy(r.layout);
  for (const r of update) await idb(store().put(r));
  db.close();
  if (!update.length) return false;
  console.info(`[batighor] ${update.length} layout(s) taken from Kutum: ${update.map((r) => r.layout.name).join(", ")}`);
  // Guarded, so a copy the app rewrites cannot reload it forever.
  const mark = update.map((r) => `${r.layout.name}@${r.layout.baseline.data.globalVariables.layoutRev}`).join(",");
  try {
    if (sessionStorage.getItem(KEY) === mark) return false;
    sessionStorage.setItem(KEY, mark);
  } catch { return false; }
  location.reload();
  return true;
}

module.exports = {
  countdownOf, healthNow, managerHeard, hullNamed, vitalsOf, rpmOf, foldEscTemp, escTempCell, signalBars, WATCH_CELLS, captionOf, foldCaption, fitText, NAV_WHY_CHARS,
  attitudeOf, depthRate, runBlocks, boardValueRows, yawRate, wantOf, tapeTicks, noteTrail, planFrame, vitalsSvg, chainBoxes, chainSvg, classesOf, staleWorking, layoutUpdates,
  activate(extensionContext) {
    syncLayouts().catch((e) => console.warn(`[batighor] layout sync: ${e}`));
    for (const [name, spec] of Object.entries(INSTRUMENTS)) {
      extensionContext.registerPanel({ name, initPanel: makePanel(spec) });
    }
  },
  rungOf,
  goalsOf,
  cannotOf,
  verdictOf,
  poolMap,
  runInPool,
  fewPoints,
  swumCurve,
  propAt,
  drawMap,
  statusOf,
  noteLag,
  shouldReport,
  videoWords,
  layoutUpdates,
  placeByStart,
  makePanel,
  LAST,
  INSTRUMENTS,
};
