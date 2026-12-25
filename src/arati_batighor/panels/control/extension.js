// The Control Center: a browser's one way to drive the vehicle (operate.py serves it).
//
// Plain DOM, no build: serve.py zips this file into a .foxe and puts
// `const VERBS = {...}` above it, read from arati_control/commands.py and
// the Move action, `TUNABLE` and `CAMERAS` from crew.py, and the shared
// helpers of panels/common.js, so the panel keeps no list of its own. Its
// look is theme/batighor.css.
//
// One team drives, and all of it may (crew.py): a typed name, kept in this
// browser, is all it takes. STOP, SURFACE and DISARM always one press, with no
// name; ARM only through two ticks; any verb with its own fields; start and
// abort a named mission. Every answer is shown as it came.

const SERVICE = "/arati/batighor/operate";
const STATE = "/arati/batighor/operate_state";
// One latched message holding the last 200 lines: a bridge hands a new viewer one message, so
// the history cannot travel as a stream.
const LOG = "/arati/batighor/log_tail";
const ROSOUT = "/rosout";
const VEHICLE = "/arati/state";
const ANYONE = ["stop", "surface", "disarm"];
// Under each key, what it does to the vehicle: three red keys alike in a
// hurry are a guess. Shortened from each verb's help in arati_control/
// commands.py; stop is the board's brake, which older firmware coasts.
const DOES = { stop: "brake", surface: "brake, then surface", disarm: "motors off" };

// The heartbeat belongs to this browser, not to one panel. Opening another
// view unmounts the Control Center; a beat kept in the panel stopped with it,
// and 3 s later the verb its operator had sent was cancelled (seen in the
// desktop app, 2026-11-21). Kept here it lives as long as the page: a closed
// tab, a dead laptop or a dropped link still end it. It calls through
// whichever Batighor panel is mounted (common.js callAny).
const BEAT = { who: "" };
function beat() {
  if (!BEAT.who) return;
  callAny(SERVICE, { who: BEAT.who, op: "heartbeat", cmd: "", fields_json: "{}", mission: "", confirms: [] })
    .catch(() => { /* a missed beat is crew.py's to judge */ });
}
setInterval(beat, 1000);

// Two panels from one: the Control Center drives the vehicle (the keys, who
// is here, a verb, a mission, the log), and Detectors chooses the live camera
// and tunes the detectors. As one panel it needed 1042 px and showed a
// third of it, ARM and SEND below the fold (Cockpit, 2026-11-22).
// Keys: the emergency keys alone, tall, for the ScreenPad: the touchscreen
// under the operator's hands, where a key is a thumb's reach away.
// ControlCenter is the cockpit's: no verb card, because a mission arms
// itself and the operator drives the stack from Kutum's terminals, where its
// logs are; the card took a third of the column (owner, 2026-12-17). Drive is
// the DRIVE tab's, the one place a verb is typed or ARM pressed by hand.
const PARTS = {
  ControlCenter: ["safe", "mission", "log"],
  Drive: ["safe", "command", "mission", "log"],
  Detectors: ["detectors"],
  Keys: ["safe"],
  // The main screen's half when the keys are on the screen under it (Vitals).
  Command: ["command", "mission", "log"],
  // The record of who asked for what, beside every node's log.
  CrewLog: ["log"],
};

const TITLE = { ControlCenter: "Control Center", Drive: "Drive", Detectors: "Detectors", Keys: "Keys", Command: "Command",
  CrewLog: "Crew log" };

// A typed verb line, in the `arati` CLI's own grammar (cli.py):
// `<verb> --field value ...`, booleans as true/false/1/0/yes/no/on/off.
// Checked here against the same verb table before it is sent, and operate.py
// checks again. `arm` is refused on the line: its two ticks are the Arm
// button's. `head` is the CLI's, resolved there from the live heading; here
// it is refused rather than sent as a word.
const TRUE = ["1", "true", "t", "yes", "y", "on"], FALSE = ["0", "false", "f", "no", "n", "off"];
function parseVerbLine(line, verbs) {
  const words = String(line || "").trim().split(/\s+/).filter(Boolean);
  if (!words.length) return { error: "type a verb, e.g. move_forward --duration 3" };
  const [cmd, ...rest] = words;
  const v = verbs[cmd];
  if (!v) return { error: `no verb ${cmd}; the list is in the Send menu` };
  if (cmd === "arm") return { error: "arm is the Arm... button: it asks for the propellers and the kill switch" };
  const fields = {};
  for (let i = 0; i < rest.length; i += 2) {
    const flag = rest[i];
    if (!flag.startsWith("--")) return { error: `${flag}: fields are --name value` };
    const f = flag.slice(2), kind = v.fields[f];
    if (!kind) return { error: `${cmd} has no field ${f}; it has ${Object.keys(v.fields).join(", ") || "none"}` };
    const raw = rest[i + 1];
    if (raw === undefined) return { error: `--${f} has no value` };
    if (kind === "boolean") {
      const w = raw.toLowerCase();
      if (!TRUE.includes(w) && !FALSE.includes(w)) return { error: `--${f} is true or false, not ${raw}` };
      fields[f] = TRUE.includes(w);
    } else if (kind === "string") fields[f] = raw;
    else {
      if (raw.toLowerCase() === "head") return { error: `--${f} head is the CLI's (it reads the heading there); type the degrees` };
      const x = Number(raw);
      if (!Number.isFinite(x)) return { error: `--${f} is a number, not ${raw}` };
      fields[f] = x;
    }
  }
  const missing = Object.keys(v.fields).filter((f) => !(f in v.defaults) && !(f in fields));
  if (missing.length) return { error: `${cmd} needs ${missing.map((f) => `--${f}`).join(" ")}` };
  return { cmd, fields };
}

function initPanel(context, kind = "ControlCenter") {
  const parts = PARTS[kind];
  if (typeof context.setDefaultPanelTitle === "function") context.setDefaultPanelTitle(TITLE[kind]);
  const box = mount(context, kind === "Keys" ? "pad" : undefined);

  let state = {};
  let vehicle = null, vehicleAt = 0;
  const lines = [];
  const canCall = typeof context.callService === "function";

  // -- who am I -------------------------------------------------------
  const name = el("input", { placeholder: "your name", size: "12" });
  name.value = readName();
  name.addEventListener("change", () => keepName(name.value.trim()));
  // Typing is not a ROS frame, so it redraws itself: without this, every key
  // stayed disabled after a name was typed until some message arrived.
  name.addEventListener("input", () => draw());
  const me = () => name.value.trim();

  const msg = el("div", { class: "msg" });
  function say(text, bad) {
    msg.textContent = text;
    msg.className = "msg" + (bad ? " bad" : "");
  }

  async function call(op, extra) {
    if (!canCall) {
      say("this connection cannot call services", true);
      return { ok: false };
    }
    const req = Object.assign(
      { who: me(), op, cmd: "", fields_json: "{}", mission: "", confirms: [] },
      extra || {},
    );
    try {
      const res = await context.callService(SERVICE, req);
      if (op !== "heartbeat") say(res.message || (res.ok ? "ok" : "refused"), !res.ok);
      return res;
    } catch (err) {
      say(`Kutum did not answer: ${err && err.message ? err.message : err}`, true);
      return { ok: false };
    }
  }

  // -- who is here ----------------------------------------------------
  const crewLine = el("div", { class: "row" });

  // -- one press for anyone -------------------------------------------
  const safe = ANYONE.map((v) =>
    el("button", { class: "danger", onclick: () => call("command", { cmd: v }) },
      el("b", {}, v), el("small", {}, DOES[v])));

  // -- arm, behind two ticks ------------------------------------------
  const tProps = el("input", { type: "checkbox" });
  const tKill = el("input", { type: "checkbox" });
  const armGo = el("button", { class: "danger" }, "Arm");
  const armDlg = el(
    "dialog",
    {},
    el("p", {}, "Before arming"),
    el("div", { class: "kv" },
      tProps, el("label", {}, "propellers clear"),
      tKill, el("label", {}, "a person on the kill switch")),
    el("div", { class: "row", style: "margin-top:12px" }, armGo,
      el("button", { onclick: () => armDlg.close() }, "Cancel")),
  );
  const syncArm = () => { armGo.disabled = !(tProps.checked && tKill.checked); };
  tProps.addEventListener("change", syncArm);
  tKill.addEventListener("change", syncArm);
  armGo.addEventListener("click", async () => {
    const confirms = [];
    if (tProps.checked) confirms.push("propellers_clear");
    if (tKill.checked) confirms.push("kill_switch_manned");
    armDlg.close();
    await call("command", { cmd: "arm", confirms });
  });
  const bArm = el("button", {
    onclick: () => { tProps.checked = false; tKill.checked = false; syncArm(); armDlg.showModal(); },
  }, "Arm...");

  // -- any verb, with its own fields ----------------------------------
  const verbs = Object.keys(VERBS).filter((v) => v !== "arm" && !ANYONE.includes(v)).sort();
  const pick = el("select", {}, ...verbs.map((v) => el("option", { value: v }, v)));
  const fields = el("div", { class: "kv" });
  const help = el("div", { class: "note" });
  function drawFields() {
    const v = VERBS[pick.value];
    fields.replaceChildren();
    help.textContent = v.help;
    for (const [f, kind] of Object.entries(v.fields)) {
      const d = v.defaults[f];
      const input = kind === "boolean"
        ? el("input", { type: "checkbox", "data-f": f, "data-k": kind })
        : el("input", {
          "data-f": f, "data-k": kind, size: "8",
          type: kind === "float" || kind === "double" ? "number" : "text",
          step: "any", placeholder: d === undefined ? "" : String(d),
        });
      if (kind === "boolean" && d === true) input.checked = true;
      fields.append(el("label", {}, f), input);
    }
  }
  pick.addEventListener("change", drawFields);
  // One press, one goal: a double click or a held Enter must not send the
  // verb again once the first has finished (two yaw_left 90 is 180 degrees).
  let sending = false;
  const bSend = el("button", {
    class: "go",
    onclick: async () => {
      if (sending) return;
      // Only what the operator filled in is sent; the verb's defaults do the rest.
      const out = {};
      for (const i of fields.querySelectorAll("input")) {
        const k = i.dataset.k;
        if (k === "boolean") { if (i.checked !== (VERBS[pick.value].defaults[i.dataset.f] === true)) out[i.dataset.f] = i.checked; }
        else if (i.value !== "") out[i.dataset.f] = k === "string" ? i.value : Number(i.value);
      }
      sending = true;
      try {
        return await call("command", { cmd: pick.value, fields_json: JSON.stringify(out) });
      } finally {
        setTimeout(() => { sending = false; }, 400);
      }
    },
  }, "Send");

  // -- the same, typed: the CLI's grammar, Enter sends, arrows recall --
  const typed = el("input", { class: "cli", placeholder: "move_forward --duration 3 --gain 60", spellcheck: "false" });
  const typedSays = el("div", { class: "note" });
  const recall = [];
  let back = 0;
  typed.addEventListener("keydown", async (e) => {
    if (e.key === "ArrowUp" || e.key === "ArrowDown") {
      if (!recall.length) return;
      back = Math.max(0, Math.min(recall.length, back + (e.key === "ArrowUp" ? 1 : -1)));
      typed.value = back ? recall[recall.length - back] : "";
      e.preventDefault();
      return;
    }
    if (e.key !== "Enter") return;
    const got = parseVerbLine(typed.value, VERBS);
    if (got.error) { typedSays.textContent = got.error; typedSays.className = "note bad"; return; }
    recall.push(typed.value.trim());
    back = 0;
    typedSays.textContent = `sent: ${got.cmd} ${JSON.stringify(got.fields)}`;
    typedSays.className = "note";
    const res = await call("command", { cmd: got.cmd, fields_json: JSON.stringify(got.fields) });
    if (res && res.ok) typed.value = "";
  });

  // -- missions -------------------------------------------------------
  const mPick = el("select");
  const bStart = el("button", { class: "go", onclick: () => call("mission", { mission: mPick.value }) }, "Start");
  const bAbort = el("button", { onclick: () => call("abort") }, "Abort");

  // -- the detectors: the live camera, and their settings -------
  // (not during a mission). Built once: redrawing the inputs
  // each frame would wipe what an operator is typing.
  const camButtons = CAMERAS.map((c) =>
    el("button", { onclick: () => call("camera", { cmd: c }) }, c));
  // What a setting left at the detector's declared default does: a bare "" or
  // 0 reads as nothing set, when each one means something (detector_setup.py).
  const UNSET = {
    active_model: ["", "model_path, as launched"],
    classes: ["", "every class the model emits"],
    nms_iou: [0, "as compiled"],
  };
  const now = {};            // "camera.setting" -> the cell showing its value
  const setButtons = [];
  const modelLists = {};     // camera -> the datalist of its registry keys
  const tuneGrid = el("div", { class: "kv" });
  for (const cam of CAMERAS) {
    for (const [s, kind] of Object.entries(TUNABLE)) {
      const key = `${cam}.${s}`;
      const input = el("input", { size: "10", type: kind === "float" && !UNSET[s] ? "number" : "text", step: "any",
        placeholder: UNSET[s] ? "value or default" : "value" });
      const row = el("div", { class: "row tune" });
      if (s === "active_model") {
        // The detector's registry keys; typing "a,b" for two models still works.
        // In the row, not the grid: a grid child shifts the odd/even label colours.
        const list = el("datalist", { id: `bh-models-${cam}` });
        input.setAttribute("list", list.id);
        modelLists[cam] = list;
        row.append(list);
      }
      const set = el("button", {
        onclick: () => {
          if (input.value === "") return undefined;
          // "default" puts a setting back to what the detector declares.
          const back = input.value.trim() === "default" && UNSET[s];
          const value = back ? UNSET[s][0] : kind === "float" ? Number(input.value) : input.value;
          return call("tune", { cmd: key, fields_json: JSON.stringify(value) });
        },
      }, "Set");
      setButtons.push(set);
      now[key] = el("span", { class: "live" });
      row.prepend(now[key]);
      row.append(input, set);
      tuneGrid.append(el("label", {}, key), row);
    }
  }
  const tuneNote = el("span");

  const vehLine = el("div", { class: "row" });
  const log = el("div", { class: "log" });

  // First and pinned: in a small window the name above it pushed STOP below
  // the fold, and a key that needs a scroll is not one press.
  const has = (p) => parts.includes(p);
  if (has("safe")) {
    const cSafe = card(box, "anyone, one press", null, "pinned");
    cSafe.append(el("div", { class: "keys" }, ...safe), vehLine);
  }
  // On every panel: settings take a name too, the same one, kept in this browser.
  card(box, "who").append(el("div", { class: "row" }, name, crewLine));
  if (has("command")) {
    const cVerb = card(box, "command");
    cVerb.append(el("div", { class: "row" }, bArm, pick, bSend), help, fields,
      el("div", { class: "row" }, el("span", { class: "prompt" }, "$"), typed), typedSays);
  }
  if (has("mission")) {
    const cMission = card(box, "mission");
    cMission.append(el("div", { class: "row" }, mPick, bStart, bAbort));
  }
  if (has("detectors")) {
    const cDet = card(box, "detectors", tuneNote);
    cDet.append(el("div", { class: "row" }, el("span", { class: "note" }, "live camera"), ...camButtons), tuneGrid);
  }
  // Every answer, wherever the press was made.
  box.append(msg);
  if (has("log")) {
    const cLog = card(box, "log");
    cLog.className += " fill";
    cLog.append(log);
  }
  box.append(armDlg);
  drawFields();

  // -- drawing --------------------------------------------------------
  function draw() {
    BEAT.who = readName();         // the kept name: one half typed is nobody
    const named = me() !== "";
    const here = state.here || [];
    crewLine.replaceChildren(...[
      named ? null : el("span", { class: "warn" }, "type your name to drive"),
      el("span", { class: here.length ? "live" : "stale" }, here.length ? `here: ${here.join(", ")}` : "nobody here yet"),
      state.mission ? el("span", { class: "live" }, `mission ${state.mission} running`) : null,
    ].filter(Boolean));            // replaceChildren writes a null as the text "null"
    bArm.disabled = bSend.disabled = bStart.disabled = typed.disabled = !named;
    bAbort.disabled = !state.mission;            // like stop: anyone may end a mission
    for (const b of camButtons) {
      b.disabled = !named;
      b.classList.toggle("on", state.camera === b.textContent);
    }
    const tuning = state.tuning || {};
    for (const [key, cell] of Object.entries(now)) {
      const [cam, s] = key.split(".");
      const v = (tuning[cam] || {})[s];
      const unset = UNSET[s] && v === UNSET[s][0];
      cell.textContent = !tuning[cam] || v === null || v === undefined ? "--" : unset ? UNSET[s][1] : v === "" ? '""' : String(v);
      cell.className = unset ? "note" : "live";
      cell.title = cell.textContent;   // the whole value, where the column cuts it
    }
    for (const [cam, list] of Object.entries(modelLists)) {
      // `models` is "key=stem,key2=stem2" or bare stems; the key is what
      // active_model takes (detector_params._parse_models_param).
      const keys = String((tuning[cam] || {}).models || "").split(",")
        .map((p) => p.split("=")[0].trim()).filter(Boolean);
      if (list.dataset.keys !== keys.join(",")) {
        list.dataset.keys = keys.join(",");
        list.replaceChildren(...keys.map((k) => el("option", { value: k })));
      }
    }
    for (const b of setButtons) b.disabled = !named || Boolean(state.mission);
    tuneNote.textContent = state.mission
      ? `settings closed while ${state.mission} runs`
      : "settings: with a name, while no mission runs";
    const ms = state.missions || [];
    if (mPick.options.length !== ms.length) {
      mPick.replaceChildren(...ms.map((m) => el("option", { value: m }, m)));
    }
    // The state is sent every 0.5 s telemetry tick: older than 2 s, it is
    // the vehicle as it was, and says so.
    const old = vehicle && (Date.now() - vehicleAt) / 1000 > 2;
    vehLine.replaceChildren(...(vehicle
      ? [el("span", { class: old ? "warn" : vehicle.armed ? "armed" : "ok" },
          (vehicle.armed ? "ARMED" : "disarmed") + (old ? `, ${num((Date.now() - vehicleAt) / 1000, 0)} s old` : "")),
        el("span", {}, vehicle.mode || "--"),
        // Depth below the surface, as the Status strip says it (depth_m is altitude).
        el("span", {}, `${num(Number.isFinite(vehicle.depth_m) ? -vehicle.depth_m : NaN, 2, " m")} deep`),
        el("span", {}, `heading ${num(vehicle.yaw_deg, 0)}`),
        el("span", {}, `battery ${num(vehicle.battery_voltage, 1, " V")}`)]
      : [el("span", { class: "stale" }, "no /arati/state yet")]));
    const text = lines.length ? lines.slice(-200).join("\n")
      : "nothing yet: every press is recorded here, and every node's warnings and errors arrive as they happen";
    if (log.textContent !== text) {
      const stuck = log.scrollTop + log.clientHeight >= log.scrollHeight - 4;
      log.textContent = text;
      if (stuck) log.scrollTop = log.scrollHeight;
    }
  }

  // Two records, one card, in time order: the crew's (who asked for what,
  // what it answered) and every node's warnings and errors from /rosout, the
  // board's refusals and the stack's faults that no press caused.
  const crewLog = [], nodeLog = [];
  // rcl_interfaces/Log: WARN is 30, ERROR 40, FATAL 50.
  const LEVEL_NAME = { 30: "WARNING", 40: "ERROR", 50: "FATAL" };
  function nodeLine(m) {
    const t = (m.stamp?.sec ?? 0) + (m.stamp?.nanosec ?? 0) / 1e9;
    const head = `${LEVEL_NAME[m.level] || m.level} ${m.name}`;
    return { t, key: `${head}: ${m.msg}`,
      text: `${clock(t)}  ${head}: ${m.msg}` };
  }

  function merge() {
    lines.length = 0;
    for (const e of [...crewLog, ...nodeLog].sort((a, b) => a.t - b.t)) lines.push(e.text);
  }

  context.subscribe([{ topic: STATE }, { topic: LOG }, { topic: VEHICLE }, { topic: ROSOUT }]);
  context.watch("currentFrame");
  context.onRender = (renderState, done) => {
    for (const ev of renderState.currentFrame || []) {
      if (ev.topic === STATE) {
        try { state = JSON.parse(ev.message.data); } catch { /* keep the last */ }
      } else if (ev.topic === LOG) {
        try {
          const fresh = JSON.parse(ev.message.data).map(logLine);
          crewLog.splice(0, crewLog.length, ...fresh);
          merge();
        } catch { /* keep the last */ }
      } else if (ev.topic === ROSOUT) {
        if (ev.message.level >= 30) {
          foldNodeLog(nodeLog, nodeLine(ev.message));
          if (nodeLog.length > 200) nodeLog.splice(0, nodeLog.length - 200);
          merge();
        }
      } else if (ev.topic === VEHICLE) {
        vehicle = ev.message; vehicleAt = Date.now();
      }
    }
    draw();
    done();
  };

  if (!canCall) say("this connection cannot call services: connect through foxglove_bridge", true);
  draw();
}

// One record of the crew's log as a line. Exported for the test.
const clock = (t) => new Date(t * 1000).toLocaleTimeString([], { hour12: false });

function logLine(raw) {
  let e;
  try { e = JSON.parse(raw); } catch { return { t: 0, text: String(raw) }; }
  let text = e.event;
  // A verb's end carries its outcome: a failed disarm must not read like one that took.
  if (text !== undefined && e.ok === false) text += `  FAILED${e.message ? `: ${e.message}` : ""}`;
  else if (text !== undefined && e.message) text += `: ${e.message}`;
  if (text === undefined) {
    text = [e.op, e.cmd, e.mission].filter(Boolean).join(" ");
    text += e.ok ? "  ok" : `  REFUSED: ${e.message || ""}`;
  }
  const t = e.t || 0;
  return { t, text: e.operator ? `${clock(t)}  ${e.operator}: ${text}` : `${clock(t)}  ${text}` };
}

// A node that says the same thing every second (the lock's "camera looks
// degraded", Kutum 2026-11-23) filled the whole card. A repeat, digits aside,
// replaces its earlier line: the newest text, with how many times it came.
function foldNodeLog(list, e) {
  // Measurements fold (1.27, 7/8, 1043); a lone small whole number is an id
  // (thruster 3, channel 12) and stays, so two failing thrusters stay two lines.
  const key = String(e.key).replace(/\d+(?:[./]\d+)+|\d{3,}/g, "#");
  const i = list.findIndex((x) => x.key === key);
  const n = i < 0 ? 1 : list[i].n + 1;
  if (i >= 0) list.splice(i, 1);
  list.push({ ...e, key, n, text: n > 1 ? `${e.text}  (x${n})` : e.text });
}

module.exports = {
  foldNodeLog, logLine, parseVerbLine,
  activate(extensionContext) {
    for (const name of Object.keys(PARTS)) {
      extensionContext.registerPanel({ name, initPanel: (context) => initPanel(context, name) });
    }
  },
};
