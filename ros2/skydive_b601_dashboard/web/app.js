// SKYDIVE dashboard: cameras, state, and one-step controls of the B601-DM
// through rosbridge. Settings (namespace, cameras) live in localStorage.

import { Ros } from "./ros.js";

const $ = (id) => document.getElementById(id);
const host = location.hostname || "localhost";
const STORE = "skydive.settings.v1";
const INSTRUCTION_STORE = "skydive.instruction";
const INSTRUCTION_TOPIC = "/skydive/instruction";
// In the box until someone writes another (or empties it) in this browser
const DEFAULT_INSTRUCTION =
  "Pick up the banana and put it in the area outlined with black tape.";
const IMAGE_TYPES = ["sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"];
const ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"];
const MAX_CAMERAS = 4;
// The jaw (both fingers) at the gripper's full opening: 2 x finger_travel_m
// (arm.params.yaml), measured on the arm
const JAW_MAX_MM = 75;

const defaults = {
  namespace: "/b601",
  cameras: null, // null: the first image topics found
  cameraRoles: {}, // image topic -> what it shows ("WRIST", "SIDE", ...), on its tile
  quality: 65,
  ws: `ws://${host}:9090`,
  video: `http://${host}:9081`,
};
const settings = { ...defaults, ...JSON.parse(localStorage.getItem(STORE) || "{}") };
const ns = "/" + settings.namespace.replace(/^\/+|\/+$/g, "");
const topic = (name) => `${ns}/${name}`;

const state = {
  connected: false, // rosbridge
  armConnected: false, // the driver has a bus open
  port: "",
  running: false,
  armed: false,
  faulted: false,
  error: "",
  pose: "",
  jogActive: false,
  lastStates: 0,
  arm: {}, // measured arm joint positions (rad)
  gripper: null, // the gripper joint (rad of its motor from closed), J7
};

// ---------- the log line ----------

// Rounded, and never "-0"
const fixed = (value, digits) => {
  const text = value.toFixed(digits);
  return Number(text) === 0 ? (0).toFixed(digits) : text;
};

const escapeHtml = (s) =>
  String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
let current = null; // {label, kind, source}

function log(label, kind, detail = "", source = "") {
  current = { label, kind, source };
  const status = { moving: "MOVING", done: "DONE", refused: "REFUSED", error: "ERROR", info: "OK" }[kind] || "";
  const html =
    `<span>${escapeHtml(label)}</span> · <span class="${kind}">${status}</span>` +
    (detail ? ` <span class="dim">${escapeHtml(detail)}</span>` : "");
  $("log").innerHTML = html;
  $("robot-log").innerHTML = html; // the same line inside SETTINGS
  if (kind === "refused" || kind === "error") showRefusal(kind, label, detail);
}

// A refused or failed action, large under GRIP until the next one
function showRefusal(kind, label, why) {
  $("refusal-kind").textContent = kind === "error" ? "ERROR" : "REFUSED";
  $("refusal-time").textContent = clockText(new Date());
  $("refusal-what").textContent = label;
  $("refusal-why").textContent = why || "(no reason given)";
  $("refusal").classList.toggle("error", kind === "error");
  $("refusal").hidden = false;
  // Below the controls: scrolled into view on a short screen
  $("refusal").scrollIntoView({ block: "nearest" });
}
const clearRefusal = () => ($("refusal").hidden = true);

// The local time (this computer's), top right
const clockText = (d) => d.toLocaleTimeString("en-GB", { hour12: false });
function tick() {
  const now = new Date();
  $("clock").textContent = clockText(now);
  $("clock").dateTime = now.toISOString();
  $("clock").title = now.toDateString();
}
tick();
setInterval(tick, 1000);

// What to do next, while nothing has been done yet
function hint() {
  if (current) return;
  let text = "READY FOR INPUT";
  if (!state.connected) text = "NO LINK TO ROSBRIDGE";
  else if (!state.armConnected) text = "NO ARM — SETTINGS → SERIAL PORT → CONNECT";
  else if (state.faulted) text = "FAULT — SETTINGS → CONNECT TO RECOVER";
  else if (!state.armed) text = "TORQUE OFF — SETTINGS → TORQUE ON";
  $("log").innerHTML = `<span class="log-idle">${text}</span>`;
}

// ---------- connection ----------

const ros = new Ros(settings.ws);
$("endpoint").textContent = settings.ws;
$("robot-name").textContent = ns;

let heardInstruction = false;
ros.on("open", () => {
  state.connected = true;
  // Another dashboard may hold a newer instruction (latched): listen first, and
  // send ours only if nobody has one
  heardInstruction = false;
  setTimeout(() => {
    if (state.connected && !heardInstruction && $("instruction").value)
      ros.publish(INSTRUCTION_TOPIC, { data: $("instruction").value });
  }, 1500);
  if (settings.cameras === null) autoPickCameras();
  render();
});
ros.on("close", () => {
  state.connected = false;
  render();
});

ros.advertise(INSTRUCTION_TOPIC, "std_msgs/msg/String", true);
ros.advertise(topic("gripper_command"), "std_msgs/msg/Float64");

ros.subscribe(topic("arm_status"), "skydive_b601_interfaces/msg/ArmStatus", (m) => {
  const wasPose = state.pose;
  // Commands sent as topics (the jaw slider, joint_command) are refused there
  if (state.rejected !== undefined && m.rejected_commands > state.rejected)
    log("COMMAND", "refused", m.last_rejection);
  state.rejected = m.rejected_commands;
  Object.assign(state, {
    armConnected: m.connected,
    port: m.port,
    running: m.running,
    armed: m.armed,
    faulted: m.faulted,
    error: m.error,
    pose: m.pose,
  });
  if (m.faulted && current?.kind !== "error") log("FAULT", "error", `${m.error} — SETTINGS → CONNECT to recover`);
  else if (wasPose && !m.pose && current?.source === "pose" && current.kind === "moving") log(current.label, "done");
  render();
});

ros.subscribe(
  topic("joint_states"),
  "sensor_msgs/msg/JointState",
  (m) => {
    state.lastStates = performance.now();
    const joints = [];
    m.name.forEach((name, i) => {
      const deg = (m.position[i] * 180) / Math.PI;
      if (ARM_JOINTS.includes(name)) {
        state.arm[name] = m.position[i];
        joints.push(`<span><b>${name.replace("joint", "J")}</b>${fixed(deg, 1)}°</span>`);
      }
      if (name === "gripper") {
        state.gripper = m.position[i];
        joints.push(`<span><b>J7</b>${fixed(deg, 1)}°</span>`);
        $("j7-rad").textContent = fixed(m.position[i], 3);
        $("j7-deg").textContent = fixed(deg, 1);
      }
      if (name === "finger_left") showJaw(2 * m.position[i] * 1000);
    });
    $("joints").innerHTML = joints.join("");
  },
  { throttle_rate: 100 },
);

ros.subscribe(
  topic("tool_pose"),
  "geometry_msgs/msg/PoseStamped",
  (m) => {
    const p = m.pose.position;
    const mm = (v) => fixed(v * 1000, 0);
    $("xyz").textContent = `${mm(p.x)} / ${mm(p.y)} / ${mm(p.z)}`;
    toolZmm = mm(p.z);
    document.querySelectorAll(".tool-z-value").forEach((el) => (el.textContent = toolZmm));
    const [r, pi, y] = rpy(m.pose.orientation).map((v) => fixed((v * 180) / Math.PI, 0));
    $("rpy").textContent = `${r} / ${pi} / ${y}`;
    const [tilt, twist] = tiltAndTwist(p, m.pose.orientation).map((v) => fixed((v * 180) / Math.PI, 0));
    $("tilt-twist").textContent = `${tilt} / ${twist}`;
  },
  { throttle_rate: 100 },
);

ros.subscribe(topic("jog_active"), "std_msgs/msg/Bool", (m) => {
  const was = state.jogActive;
  state.jogActive = m.data;
  if (was && !m.data && current?.source === "jog" && current.kind === "moving") log(current.label, "done");
  render();
});

ros.subscribe(INSTRUCTION_TOPIC, "std_msgs/msg/String", (m) => {
  heardInstruction = true;
  const box = $("instruction");
  if (document.activeElement !== box && box.value !== m.data) {
    box.value = m.data;
    localStorage.setItem(INSTRUCTION_STORE, m.data);
    // When it changed: an agent done with its task looks here for more
    const time = new Date().toLocaleTimeString("ja-JP", { hour12: false });
    $("instruction-meta").className = "meta sent";
    $("instruction-meta").textContent = `UPDATED ${time}`;
  }
});

// skydive_b601.arm_frame.tilt_and_twist: how far the gripper points below the
// horizontal, and how far it has turned about that axis from level
function tiltAndTwist(p, q) {
  const { x, y, z, w } = q;
  const pointing = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)];
  const side = [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];
  const tilt = Math.asin(Math.max(-1, Math.min(1, -pointing[2])));
  const heading = Math.atan2(p.y, p.x);
  const across = [-Math.sin(heading), Math.cos(heading), 0];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const along = dot(across, pointing);
  const level = across.map((v, i) => v - pointing[i] * along);
  const norm = Math.hypot(...level);
  if (norm < 1e-9) return [tilt, 0];
  const l = level.map((v) => v / norm);
  const cross = [l[1] * side[2] - l[2] * side[1], l[2] * side[0] - l[0] * side[2], l[0] * side[1] - l[1] * side[0]];
  return [tilt, Math.atan2(dot(cross, pointing), dot(l, side))];
}

function rpy(q) {
  const { x, y, z, w } = q;
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [roll, pitch, yaw];
}

// ---------- state on screen ----------

function render() {
  const link = $("chip-link");
  link.textContent = state.connected ? "LINK" : "NO LINK";
  link.className = "chip";

  const torque = $("chip-torque");
  if (!state.connected) torque.textContent = "TORQUE —";
  else if (!state.armConnected) torque.textContent = "NO ARM";
  else if (state.faulted) torque.textContent = "FAULT";
  else if (state.armed) torque.textContent = "TORQUE ON";
  else torque.textContent = "TORQUE OFF";

  const ready = state.connected && state.armed && !state.faulted;
  document.querySelectorAll(".needs-armed").forEach((el) => {
    el.disabled = !ready;
    if (!ready) el.title = state.armConnected ? "SETTINGS → TORQUE ON first" : "SETTINGS → CONNECT first";
  });
  $("torque-on").disabled = !state.connected || state.armed || state.faulted || !state.running;
  $("stop").disabled = !state.connected;
  $("stop").classList.toggle("busy", state.jogActive || Boolean(state.pose));
  // Closing the bus with torque on would drop the arm: the driver refuses it too
  $("connect").disabled = !state.connected || state.armed || !$("set-port").value;
  $("disconnect").disabled = !state.connected || state.armed || !state.armConnected;
  $("gripper-zero").disabled = !state.connected || !state.armConnected || state.armed || state.faulted;
  const portStatus = $("port-status");
  if (!state.connected) [portStatus.textContent, portStatus.className] = ["NO LINK", "port-status"];
  else if (state.faulted) [portStatus.textContent, portStatus.className] = [`FAULT · ${state.port}`, "port-status bad"];
  else if (state.armConnected) [portStatus.textContent, portStatus.className] = [`CONNECTED · ${state.port}`, "port-status ok"];
  else [portStatus.textContent, portStatus.className] = ["NOT CONNECTED", "port-status bad"];
  // Torque and the port are in SETTINGS: point there while the arm cannot move
  $("open-settings").classList.toggle("attention", state.connected && !ready);
  hint();
}

setInterval(() => {
  const live = $("live");
  const age = (performance.now() - state.lastStates) / 1000;
  let [cls, text] = ["dead", "NO LINK"];
  if (state.connected && !state.lastStates) [cls, text] = ["stale", "NO DATA"];
  else if (state.connected && age < 1) [cls, text] = ["ok", `LIVE · ${age.toFixed(1)} s`];
  else if (state.connected) [cls, text] = ["stale", `STALE · ${age.toFixed(0)} s`];
  live.className = `live ${cls}`;
  live.querySelector("b").textContent = text;
}, 200);

// ---------- controls ----------

// The serial port list in SETTINGS
async function refreshPorts() {
  const select = $("set-port");
  try {
    const { ports = [], current = "", saved = "" } = await call("list_ports");
    const all = [...ports];
    for (const p of [current, saved]) if (p && !all.includes(p)) all.push(p);
    select.innerHTML = all.length
      ? all
          .map((p) => {
            const tag = p === current ? "  · IN USE" : p === saved ? "  · LAST USED" : ports.includes(p) ? "" : "  · NOT FOUND";
            return `<option value="${escapeHtml(p)}">${escapeHtml(p.replace("/dev/serial/by-id/", "by-id/") + tag)}</option>`;
          })
          .join("")
      : `<option value="">NO SERIAL ADAPTER FOUND</option>`;
    select.value = current || saved || all[0] || "";
  } catch (err) {
    select.innerHTML = `<option value="">NO DRIVER (${escapeHtml(err.message)})</option>`;
  }
  render();
}
$("refresh-ports").onclick = refreshPorts;
$("connect").onclick = () =>
  act("CONNECT", "system", async () => {
    const result = await call("connect", { port: $("set-port").value });
    refreshPorts();
    return result;
  });
$("disconnect").onclick = () => act("DISCONNECT", "system", () => call("disconnect"));
$("gripper-zero").onclick = () => {
  const now = state.gripper === null ? "?" : state.gripper.toFixed(3);
  if (
    confirm(
      `Set the gripper's zero where it is now (J7 reads ${now} rad)?\n` +
        "Close the gripper fully by hand first. The zero is kept on the Jetson.",
    )
  )
    act("GRIPPER ZERO", "system", () => call("gripper_set_zero"));
};

async function act(label, source, work) {
  clearRefusal();
  log(label, "moving", "", source);
  try {
    const result = await work();
    if (result && result.success === false) log(label, "refused", result.message, source);
    else if (source === "jog" || source === "pose") log(label, "moving", `${result.duration_s.toFixed(1)} s`, source);
    else log(label, "info", result?.message || "", source);
  } catch (err) {
    log(label, "error", err.message, source);
  }
}

const call = (name, args = {}) => ros.call(topic(name), args);

$("torque-on").onclick = () => act("TORQUE ON", "system", () => call("enable_torque"));
$("torque-off").onclick = () => {
  if (confirm("Torque off: the arm falls under its own weight. Move it to REST first.\nTurn torque off now?"))
    act("TORQUE OFF", "system", () => call("disable_torque"));
};

for (const pose of ["ready", "rest"]) {
  $(`pose-${pose}`).onclick = () =>
    act(`MOVE TO ${pose.toUpperCase()}`, "pose", async () => {
      await call("jog_stop").catch(() => {});
      return call("move_to_pose", { pose, speed_rad_s: 0 });
    });
}

$("stop").onclick = () =>
  act("STOP", "system", async () => {
    await call("jog_stop").catch(() => {});
    // Holding the measured pose also ends a pose move
    if (state.armed && ARM_JOINTS.every((n) => n in state.arm))
      ros.publish(topic("joint_command"), { name: ARM_JOINTS, position: ARM_JOINTS.map((n) => state.arm[n]) });
    return { message: "holding" };
  });
ros.advertise(topic("joint_command"), "sensor_msgs/msg/JointState");

let moveMm = 20;
const stepMm = () => moveMm;
document.querySelectorAll("#move-step [data-mm]").forEach((button) => {
  button.onclick = () => {
    moveMm = Number(button.dataset.mm);
    $("step-mm-value").textContent = moveMm;
    document.querySelectorAll("#move-step [data-mm]").forEach((b) => {
      b.classList.toggle("active", b === button);
      b.setAttribute("aria-checked", b === button);
    });
  };
});

const AXES = { x: 0, y: 1, z: 2 };

// control_mode, from the launch (config.json): EASY moves relative to the arm
// (FORWARD along it, LEFT / RIGHT swing it, the gripper tilts and twists);
// TRADITIONAL along the base axes, with roll / pitch / yaw
let controlMode = "easy";
function setControlMode(mode) {
  controlMode = mode === "traditional" ? "traditional" : "easy";
  document.body.classList.toggle("mode-easy", controlMode === "easy");
  document.body.classList.toggle("mode-traditional", controlMode === "traditional");
}
fetch("config.json", { cache: "no-store" })
  .then((r) => (r.ok ? r.json() : {}))
  .then((c) => setControlMode(c.control_mode))
  .catch(() => setControlMode("easy"));
const jogFrame = () => (controlMode === "easy" ? "arm" : "base");

// Buttons name directions as seen from behind the robot (its camera). In the
// base frame (TRADITIONAL): +X forward, +Y left, +Z up; relative to the arm
// (EASY): forward along it, left (a swing), up
document.querySelectorAll("[data-move]").forEach((button) => {
  const [axis, sign] = button.dataset.move.split(",");
  button.onclick = () => {
    const translation = [0, 0, 0];
    translation[AXES[axis]] = (Number(sign) * stepMm()) / 1000;
    act(`${button.dataset.name} ${stepMm()} mm`, "jog", () =>
      call("jog", { translation_m: translation, rotation_rad: [0, 0, 0], frame: jogFrame() }),
    );
  };
});

let rotDeg = 5;
document.querySelectorAll("#rot-step [data-deg]").forEach((button) => {
  button.onclick = () => {
    rotDeg = Number(button.dataset.deg);
    $("rot-step-value").textContent = rotDeg;
    document.querySelectorAll("#rot-step [data-deg]").forEach((b) => {
      b.classList.toggle("active", b === button);
      b.setAttribute("aria-checked", b === button);
    });
  };
});

document.querySelectorAll("[data-turn]").forEach((button) => {
  const [axis, sign] = button.dataset.turn.split(",");
  button.onclick = () => {
    const rotation = [0, 0, 0];
    rotation[AXES[axis]] = (Number(sign) * rotDeg * Math.PI) / 180;
    act(`${button.dataset.name} ${rotDeg}°`, "jog", () =>
      call("jog", { translation_m: [0, 0, 0], rotation_rad: rotation, frame: "base" }),
    );
  };
});
// EASY: [twist, tilt, 0] relative to the arm
document.querySelectorAll("[data-easy-turn]").forEach((button) => {
  const [index, sign] = button.dataset.easyTurn.split(",").map(Number);
  button.onclick = () => {
    const rotation = [0, 0, 0];
    rotation[index] = (sign * rotDeg * Math.PI) / 180;
    act(`${button.dataset.name} ${rotDeg}°`, "jog", () =>
      call("jog", { translation_m: [0, 0, 0], rotation_rad: rotation, frame: "arm" }),
    );
  };
});


let jawTimer = null;
let jawTouched = false; // the slider follows the measured jaw until it is used
let measuredJawMm = null;
function showJaw(mm) {
  measuredJawMm = mm;
  $("jaw").textContent = fixed(mm, 0);
  wristView.jawMm = fixed(mm, 0);
  document.querySelectorAll(".jaw-value").forEach((el) => (el.textContent = wristView.jawMm));
  if (!jawTouched) {
    $("jaw-target").value = Math.round(mm);
    $("jaw-target-value").textContent = Math.round(mm);
  }
}
function sendJaw() {
  jawTimer = null;
  const mm = Number($("jaw-target").value);
  ros.publish(topic("gripper_command"), { data: Math.min(mm / JAW_MAX_MM, 1) });
  log(`JAW ${mm} mm`, "info", "", "grip");
}
$("jaw-target").oninput = () => {
  jawTouched = true;
  $("jaw-target-value").textContent = $("jaw-target").value;
  if (!jawTimer) jawTimer = setTimeout(sendJaw, 100); // at most 10 per second while dragging
};
$("jaw-target").onchange = () => {
  clearTimeout(jawTimer);
  sendJaw();
};
// Jaw steps: from where the jaw is (on an object: its width), or from the last
// step's target while the fingers are still getting there
const JAW_STEP_FOLLOW_MS = 1500;
let lastJawStep = { mm: null, at: 0 };
document.querySelectorAll("[data-jaw]").forEach((button) => {
  button.onclick = () => {
    const recent = performance.now() - lastJawStep.at < JAW_STEP_FOLLOW_MS;
    const from = recent ? lastJawStep.mm : measuredJawMm;
    if (from === null) return;
    const mm = Math.min(Math.max(Math.round(from + Number(button.dataset.jaw)), 0), JAW_MAX_MM);
    lastJawStep = { mm, at: performance.now() };
    jawTouched = true;
    $("jaw-target").value = mm;
    $("jaw-target-value").textContent = mm;
    clearTimeout(jawTimer);
    sendJaw();
  };
});

// ---------- the sign for agents (sends nothing) ----------

const SIGN_STORE = "skydive.sign";
let signMove = localStorage.getItem(SIGN_STORE) === "move"; // WAIT until switched
// While the instruction is being written the sign says WAIT; leaving the box
// brings back what it said before
let writingInstruction = false;
function showSign() {
  const sign = $("go-sign");
  const move = signMove && !writingInstruction;
  sign.textContent = move ? "YOU SHOULD MOVE" : "YOU SHOULD WAIT (DO NOT MOVE)";
  sign.className = "go-sign " + (move ? "move" : "wait");
  sign.setAttribute("aria-pressed", String(signMove));
}
$("go-sign").onclick = () => {
  signMove = !signMove;
  localStorage.setItem(SIGN_STORE, signMove ? "move" : "wait");
  showSign();
};
showSign();

// ---------- instruction ----------

const box = $("instruction");
box.value = localStorage.getItem(INSTRUCTION_STORE) ?? DEFAULT_INSTRUCTION;
box.addEventListener("focus", () => {
  writingInstruction = true;
  showSign();
});
box.addEventListener("blur", () => {
  writingInstruction = false;
  showSign();
});
let instructionTimer = null;
box.oninput = () => {
  $("instruction-meta").className = "meta";
  $("instruction-meta").textContent = "EDITING…";
  clearTimeout(instructionTimer);
  instructionTimer = setTimeout(() => {
    localStorage.setItem(INSTRUCTION_STORE, box.value);
    ros.publish(INSTRUCTION_TOPIC, { data: box.value });
    const time = new Date().toLocaleTimeString("ja-JP", { hour12: false });
    $("instruction-meta").className = "meta" + (state.connected ? " sent" : "");
    $("instruction-meta").textContent = state.connected
      ? `SENT ${time} → ${INSTRUCTION_TOPIC}`
      : `SAVED ${time} (NO LINK: sent when connected)`;
  }, 500);
};

// ---------- cameras ----------

let cameraCleanups = [];
let autoCameras = []; // shown until cameras are chosen in the settings

function chosenCameras() {
  return (settings.cameras ?? autoCameras).slice(0, MAX_CAMERAS);
}

// A SIDE camera shows how high the fingertips are: the tool's height is put on
// it, with when to grip (closed higher up, the fingers slip off the object) and
// that the table is safe (agents afraid of hitting it grip too high)
let toolZmm = "—";
const isSide = (topicName) => /\bSIDE\b/i.test(roleOf(topicName));
// A WRIST camera shows how wide the jaw is and how to grip: by the fingertips
// bending, seen there (the gripper's numbers did not tell a good grip)
const wristView = { jawMm: "—" };
const isWrist = (topicName) => /\bWRIST\b/i.test(roleOf(topicName));

function renderCameras() {
  cameraCleanups.forEach((f) => f());
  cameraCleanups = [];
  const grid = $("cameras");
  grid.innerHTML = "";
  const cams = chosenCameras();
  grid.style.setProperty("--cols", cams.length <= 1 ? 1 : 2);
  if (!cams.length) {
    grid.innerHTML = `<div class="tile"><div class="tile-empty">NO CAMERA<small>Choose cameras in SETTINGS (bottom right)</small></div></div>`;
    return;
  }
  cams.forEach((cam, i) => {
    const tile = document.createElement("div");
    tile.className = "tile";
    tile.innerHTML =
      `<img alt="">` +
      `<div class="tile-empty">NO SIGNAL<small>${escapeHtml(cam.topic)}</small></div>` +
      `<div class="tile-label"><b>CAM ${String(i + 1).padStart(2, "0")}</b>` +
      (roleOf(cam.topic) ? `<span class="role">${escapeHtml(roleOf(cam.topic))}</span>` : "") +
      `<span class="topic">${escapeHtml(cam.topic)}</span></div>` +
      (isSide(cam.topic)
        ? `<div class="tile-height"><span class="what">TOOL Z · FINGERTIPS ABOVE THE TABLE</span>` +
          `<span class="value"><b class="tool-z-value">${toolZmm}</b> mm</span>` +
          `<span class="safe">GOING LOW IS SAFE: THE ARM STOPS AT THE TABLE</span>` +
          `<span class="rule">IF YOU SEE THE OBJECT HERE, CHECK THE FINGERS OVERLAP IT WELL (PAST ITS MIDDLE) BEFORE GRIPPING</span></div>`
        : "") +
      (isWrist(cam.topic)
        ? `<div class="tile-height"><span class="what">JAW OPENING</span>` +
          `<span class="value"><b class="jaw-value">${wristView.jawMm}</b> mm</span>` +
          `<span class="note">BEFORE GRIPPING: CHECK ON THE OTHER CAMERAS THAT THE FINGERS OVERLAP THE OBJECT</span>` +
          `<span class="rule">GRIP FIRMLY: CLOSE IN −2 / −5 MM STEPS UNTIL THE SOFT FINGERTIPS CLEARLY BEND ON THE OBJECT</span></div>`
        : "");
    grid.appendChild(tile);
    const img = tile.querySelector("img");
    if (cam.type.endsWith("CompressedImage")) {
      const off = ros.subscribe(
        cam.topic,
        cam.type,
        (m) => {
          const format = /png/i.test(m.format) ? "png" : "jpeg";
          img.src = `data:image/${format};base64,${m.data}`;
          tile.classList.add("loaded");
        },
        { throttle_rate: 66 },
      );
      cameraCleanups.push(off);
    } else {
      // web_video_server does not URL-decode the topic; ROS names need no escaping
      const url = () =>
        `${settings.video}/stream?topic=${cam.topic}&type=mjpeg&quality=${settings.quality}&t=${Date.now()}`;
      img.src = url();
      img.onerror = () => {
        tile.classList.remove("loaded");
        setTimeout(() => img.isConnected && (img.src = url()), 3000);
      };
      // An MJPEG stream fires no reliable load event: watch for a first frame
      const watch = setInterval(() => tile.classList.toggle("loaded", img.naturalWidth > 0), 500);
      cameraCleanups.push(() => {
        clearInterval(watch);
        img.src = ""; // closes the stream
      });
    }
  });
}

async function listCameras() {
  const found = [];
  for (const type of IMAGE_TYPES) {
    try {
      const { topics } = await ros.call("/rosapi/topics_for_type", { type });
      (topics || []).forEach((t) => found.push({ topic: t, type }));
    } catch (err) {
      /* rosapi missing: nothing listed */
    }
  }
  return found.sort((a, b) => a.topic.localeCompare(b.topic));
}

async function autoPickCameras() {
  const found = await listCameras();
  const raw = found.filter((c) => c.type.endsWith("/Image"));
  autoCameras = (raw.length ? raw : found).slice(0, MAX_CAMERAS);
  if (settings.cameras === null) renderCameras();
}

// ---------- settings ----------

let picked = [];
let pickedRoles = {};
const roleOf = (topicName) => (settings.cameraRoles || {})[topicName] || "";

function renderCameraList(found) {
  const list = $("camera-list");
  const all = [...found];
  for (const c of picked) if (!all.some((f) => f.topic === c.topic)) all.push({ ...c, missing: true });
  if (!all.length) {
    list.innerHTML = `<li class="none">No image topics found (sensor_msgs/Image, CompressedImage). Start a USB camera on the left, or check that the camera node is running, then REFRESH.</li>`;
    return;
  }
  list.innerHTML = "";
  for (const cam of all) {
    const li = document.createElement("li");
    const order = picked.findIndex((c) => c.topic === cam.topic);
    const kind = cam.type.endsWith("CompressedImage") ? "COMPRESSED" : "RAW";
    li.innerHTML =
      `<label><input type="checkbox" ${order >= 0 ? "checked" : ""}>` +
      `<span>${escapeHtml(cam.topic)} <span class="kind">${kind}${cam.missing ? " · NOT FOUND" : ""}</span></span>` +
      `<span class="order">${order >= 0 ? order + 1 : ""}</span></label>` +
      `<input type="text" class="role-input" spellcheck="false" autocomplete="off" list="camera-roles" maxlength="16" placeholder="ROLE (e.g. WRIST)"` +
      ` aria-label="What ${escapeHtml(cam.topic)} shows" title="Shown on its tile: WRIST, SIDE, FRONT, TOP, SCENE or your own">`;
    const role = li.querySelector(".role-input");
    role.value = pickedRoles[cam.topic] || "";
    role.oninput = () => {
      const value = role.value.trim().toUpperCase();
      if (value) pickedRoles[cam.topic] = value;
      else delete pickedRoles[cam.topic];
    };
    const box = li.querySelector("input");
    box.disabled = order < 0 && picked.length >= MAX_CAMERAS;
    box.onchange = () => {
      if (box.checked) picked.push({ topic: cam.topic, type: cam.type });
      else picked = picked.filter((c) => c.topic !== cam.topic);
      renderCameraList(found);
    };
    list.appendChild(li);
  }
}

async function refreshCameraList() {
  $("camera-list").innerHTML = `<li class="none">SEARCHING…</li>`;
  renderCameraList(await listCameras());
}

$("open-settings").onclick = () => {
  $("set-namespace").value = ns;
  $("set-quality").value = String(settings.quality);
  $("set-ws").value = settings.ws;
  $("set-video").value = settings.video;
  picked = chosenCameras().map((c) => ({ topic: c.topic, type: c.type }));
  pickedRoles = { ...(settings.cameraRoles || {}) };
  $("settings").showModal();
  refreshPorts();
  refreshUsb();
  refreshCameraList();
};
$("refresh-cameras").onclick = refreshCameraList;

// USB cameras on the robot's computer (camera_manager): checking one starts it
let usbCameras = [];
async function refreshUsb() {
  const list = $("usb-list");
  try {
    const r = await ros.call("/skydive/list_cameras", {});
    usbCameras = r.devices.map((device, i) => ({ device, label: r.labels[i], topic: r.topics[i], state: r.states[i] }));
  } catch (err) {
    list.innerHTML = `<li class="none">No camera manager (${escapeHtml(err.message)})</li>`;
    return;
  }
  if (!usbCameras.length) {
    list.innerHTML = `<li class="none">No video devices on the robot's computer. Plug a camera in, then REFRESH.</li>`;
    return;
  }
  list.innerHTML = "";
  for (const cam of usbCameras) {
    const li = document.createElement("li");
    const failed = cam.state.startsWith("failed");
    const status = cam.state === "running" ? cam.topic : failed ? cam.state.toUpperCase() : "";
    li.innerHTML =
      `<label><input type="checkbox" ${cam.state ? "checked" : ""}>` +
      `<span>${escapeHtml(cam.label || cam.device)}` +
      `<span class="sub">${escapeHtml(cam.device)}</span>` +
      (status ? `<span class="sub ${failed ? "failed" : ""}">${escapeHtml(status)}</span>` : "") +
      `</span></label>`;
    li.querySelector("input").onchange = applyUsb;
    list.appendChild(li);
  }
}

function applyUsb() {
  const boxes = [...$("usb-list").querySelectorAll("input")];
  const devices = usbCameras.filter((_, i) => boxes[i]?.checked).map((c) => c.device);
  const before = new Set(usbCameras.filter((c) => c.state === "running").map((c) => c.topic));
  boxes.forEach((b) => (b.disabled = true));
  act("USB CAMERAS", "system", async () => {
    const result = await ros.call("/skydive/set_cameras", { devices });
    const after = new Set(result.topics || []);
    // Show what was started, drop what was stopped (on screen right away)
    if (settings.cameras !== null) {
      const type = "sensor_msgs/msg/Image";
      settings.cameras = settings.cameras.filter((c) => !before.has(c.topic) || after.has(c.topic));
      for (const t of after)
        if (!before.has(t) && !settings.cameras.some((c) => c.topic === t) && settings.cameras.length < MAX_CAMERAS)
          settings.cameras.push({ topic: t, type });
      localStorage.setItem(STORE, JSON.stringify(settings));
      picked = settings.cameras.map((c) => ({ ...c }));
    }
    // The new topics take a moment to appear
    setTimeout(async () => {
      await refreshUsb();
      await refreshCameraList();
      if (settings.cameras === null) await autoPickCameras();
      else renderCameras();
    }, 1500);
    return result;
  });
}
$("refresh-usb").onclick = refreshUsb;

$("settings").addEventListener("close", () => {
  if ($("settings").returnValue !== "apply") return;
  const before = { namespace: settings.namespace, ws: settings.ws };
  settings.namespace = $("set-namespace").value.trim() || defaults.namespace;
  settings.quality = Number($("set-quality").value);
  settings.ws = $("set-ws").value.trim() || defaults.ws;
  settings.video = $("set-video").value.trim().replace(/\/+$/, "") || defaults.video;
  settings.cameras = picked;
  settings.cameraRoles = pickedRoles;
  localStorage.setItem(STORE, JSON.stringify(settings));
  if (before.namespace !== settings.namespace || before.ws !== settings.ws) location.reload();
  else renderCameras();
});

// ---------- start ----------

renderCameras();
render();
