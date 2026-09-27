import { RosbridgeClient } from "./rosbridge-client.js";
import { WorkflowDiagram } from "./workflow.js";
import { PhysicsView, GHOST_COLORS } from "./physics-view.js";
import { IK_METHODS, forwardKinematics } from "./ik-methods.js";

const WS_URL = "ws://127.0.0.1:8098/";
const DEG = 180 / Math.PI;
const $ = (id) => document.getElementById(id);

const workflow = new WorkflowDiagram($("workflow"), $("detailPanel"));
const physicsView = new PhysicsView($("canvas"));

/** Which workflow node handles each service, and whether it mutates Arm state. */
const SERVICE_GROUP = {
  "/arm_sim/set_params": { node: "arm_control", mutates: true },
  "/arm_sim/set_integrator": { node: "arm_control", mutates: true },
  "/arm_sim/pause": { node: "arm_control", mutates: true },
  "/arm_sim/reset": { node: "arm_control", mutates: true },
  "/pid_controller/enable": { node: "pid", mutates: true },
  "/pid_controller/set_gains": { node: "pid", mutates: true },
  "/arm_sim/set_effort_limit": { node: "pid", mutates: true },
  "/ik/solve": { node: "ik_solve", mutates: false },
  "/ik_action/send_goal": { node: "ik_action", mutates: true },
  "/ik_action/cancel_goal": { node: "ik_action", mutates: true },
  "/ik_trial/start": { node: "ik_trial", mutates: true },
  "/ik_trial/skip": { node: "ik_trial", mutates: true },
  "/ik_trial/stop": { node: "ik_trial", mutates: true },
  "/arm_sim/apply_force": { node: "apply_force", mutates: true },
};

const PRESETS = {
  hold: () => ({ kp: all(200), ki: all(300), kd: all(40) }),
  soft: () => ({ kp: all(40), ki: all(10), kd: all(8) }),
  pd: () => ({ kp: all(200), ki: all(0), kd: all(40) }),
  pivot: () => ({ kp: first(80), ki: first(5), kd: first(10) }),
};

const state = {
  links: 2,
  lengths: [1, 1],
  position: [0, 0],
  velocity: [0, 0],
  effort: [0, 0],
  setpoint: [0, 0],
  maxEffort: [null, null],
  paused: false,
  clickMode: "target",
  targetMode: "joint",
  activeGoalId: null,
};

function all(value) {
  return new Array(state.links).fill(value);
}
function first(value) {
  return Array.from({ length: state.links }, (_, i) => (i === 0 ? value : 0));
}
function showMsg(id, text, ok = true) {
  const el = $(id);
  el.textContent = text;
  el.className = `msg ${ok ? "ok" : "bad"}`;
}
function fmt(value, digits = 2) {
  return Number.isFinite(value) ? value.toFixed(digits) : String(value);
}

const client = new RosbridgeClient(WS_URL, `visualizer_${Math.random().toString(36).slice(2, 8)}`, () => {});
client.onStatusChange = (status) => {
  $("status").textContent = status;
  $("status").className = `status ${status}`;
};

/** Calls a real service, tracing the request/response through the workflow diagram. */
async function call(service, args = {}) {
  const group = SERVICE_GROUP[service];
  const forwardPath = ["ui", "bridge", "broker", "armsim", group.node, ...(group.mutates ? ["arm_state"] : [])];
  workflow.recordIO(group.node, { input: args });
  workflow.travel(forwardPath);
  const response = await client.callService(service, args);
  workflow.recordIO(group.node, { output: { result: response.result, status: response.status, values: response.values } });
  workflow.travel([...forwardPath].reverse());
  return response;
}

function publishSetpoint(positions) {
  const msg = {
    header: { stamp: { sec: 0, nanosec: 0 }, frame_id: "" },
    joint_names: positions.map((_, i) => `joint${i + 1}`),
    points: [{ positions, velocities: new Array(positions.length).fill(0), accelerations: [], time_from_start: { sec: 0, nanosec: 0 } }],
  };
  workflow.recordIO("joint_traj", { input: msg, output: "(topics have no response; this becomes the held setpoint immediately)" });
  workflow.travel(["ui", "bridge", "broker", "joint_traj", "arm_state"]);
  client.publish("/joint_trajectory", "trajectory_msgs/JointTrajectory", msg);
}

const lastGlowAt = {};
function throttledPulse(nodeId, minMs = 650) {
  const now = performance.now();
  if (!lastGlowAt[nodeId] || now - lastGlowAt[nodeId] > minMs) {
    lastGlowAt[nodeId] = now;
    workflow.travel(["arm_state", nodeId, "bridge", "ui"]);
  } else {
    workflow.glow(nodeId);
  }
}

// --- Building the per-joint UI -------------------------------------------

function buildJointTables() {
  $("gainsBody").innerHTML = Array.from({ length: state.links }, (_, i) => `
    <tr>
      <td>${i + 1}</td>
      <td><input type="number" min="0" step="1" data-gain="kp" data-joint="${i}" /></td>
      <td><input type="number" min="0" step="1" data-gain="ki" data-joint="${i}" /></td>
      <td><input type="number" min="0" step="1" data-gain="kd" data-joint="${i}" /></td>
      <td><input type="number" min="0" step="1" data-gain="limit" data-joint="${i}" placeholder="∞" /></td>
    </tr>`).join("");

  $("readoutBody").innerHTML = Array.from({ length: state.links }, (_, i) => `
    <tr>
      <td>${i + 1}</td>
      <td id="rq${i}"></td><td id="rs${i}"></td><td id="rv${i}"></td><td id="re${i}"></td>
      <td class="bar-col"><div class="bar"><div class="bar-fill" id="rb${i}"></div></div></td>
    </tr>`).join("");

  $("jointSliders").innerHTML = Array.from({ length: state.links }, (_, i) => `
    <div class="row slider-row">
      <label for="js${i}" class="inline-label">Joint ${i + 1}</label>
      <input id="js${i}" type="range" min="-180" max="180" step="1" value="0" />
      <input id="jn${i}" type="number" min="-180" max="180" step="1" value="0" class="deg" />°
    </div>`).join("");

  for (let i = 0; i < state.links; i++) {
    const slider = $(`js${i}`);
    const number = $(`jn${i}`);
    slider.addEventListener("input", () => {
      number.value = slider.value;
      if ($("liveJoint").checked) sendJointTarget();
    });
    number.addEventListener("change", () => {
      slider.value = number.value;
      if ($("liveJoint").checked) sendJointTarget();
    });
  }
  $("phiField").hidden = state.links !== 3;
}

function gainInput(gain, joint) {
  return document.querySelector(`#gainsBody input[data-gain="${gain}"][data-joint="${joint}"]`);
}

function fillGains({ kp, ki, kd }) {
  for (let i = 0; i < state.links; i++) {
    if (kp) gainInput("kp", i).value = kp[i];
    if (ki) gainInput("ki", i).value = ki[i];
    if (kd) gainInput("kd", i).value = kd[i];
  }
}

function fillLimits(maxEffort) {
  state.maxEffort = maxEffort;
  for (let i = 0; i < state.links; i++) gainInput("limit", i).value = maxEffort[i] ?? "";
}

function readGainTable() {
  const read = (gain) => Array.from({ length: state.links }, (_, i) => Number(gainInput(gain, i).value));
  const maxEffort = Array.from({ length: state.links }, (_, i) => {
    const raw = gainInput("limit", i).value.trim();
    return raw === "" ? null : Number(raw);
  });
  return { kp: read("kp"), ki: read("ki"), kd: read("kd"), maxEffort };
}

function setJointSliders(positions) {
  for (let i = 0; i < state.links; i++) {
    const slider = $(`js${i}`);
    if (document.activeElement === slider || document.activeElement === $(`jn${i}`)) continue;
    const deg = Math.round(wrapDeg(positions[i] * DEG));
    slider.value = deg;
    $(`jn${i}`).value = deg;
  }
}

function wrapDeg(deg) {
  return ((((deg + 180) % 360) + 360) % 360) - 180;
}

// --- Live state rendering ------------------------------------------------

function renderReadout() {
  for (let i = 0; i < state.links; i++) {
    $(`rq${i}`).textContent = `${fmt(state.position[i] * DEG, 1)}°`;
    $(`rs${i}`).textContent = `${fmt(state.setpoint[i] * DEG, 1)}°`;
    $(`rv${i}`).textContent = `${fmt(state.velocity[i], 2)}`;
    $(`re${i}`).textContent = `${fmt(state.effort[i], 2)} N·m`;
    const limit = state.maxEffort[i];
    const bar = $(`rb${i}`);
    const scale = limit ?? Math.max(50, ...state.effort.map((e) => Math.abs(e) || 0));
    const fraction = Math.min(1, Math.abs(state.effort[i]) / scale) || 0;
    const saturated = limit !== null && Math.abs(state.effort[i]) >= limit - 1e-9;
    bar.style.width = `${fraction * 50}%`;
    bar.style.left = state.effort[i] >= 0 ? "50%" : `${50 - fraction * 50}%`;
    bar.classList.toggle("saturated", saturated);
    bar.title = limit === null ? "unlimited" : `limit ±${limit} N·m${saturated ? " (saturated)" : ""}`;
  }
}

// --- Backend bootstrap ---------------------------------------------------

async function bootstrap() {
  const params = (await call("/arm_sim/set_params", {})).values;
  state.links = params.lengths.length;
  state.lengths = params.lengths;
  state.position = all(0);
  state.velocity = all(0);
  state.effort = all(0);
  state.setpoint = all(0);
  state.maxEffort = all(null);
  physicsView.setLengths(params.lengths);
  $("linkInfo").textContent = `${state.links}-link arm — lengths [${params.lengths.map((l) => l.toFixed(2)).join(", ")}] m, masses [${params.masses.map((m) => m.toFixed(2)).join(", ")}] kg`;
  $("gravity").value = params.gravity;
  buildJointTables();

  await reloadControllerFromBackend();
  const integrator = (await call("/arm_sim/set_integrator", {})).values;
  $("integrator").value = integrator.method;
  $("timestep").value = integrator.timestep;
  state.paused = (await call("/arm_sim/pause", {})).values.paused;
  $("pauseBtn").textContent = state.paused ? "Resume" : "Pause";

  client.subscribe("/joint_states", "sensor_msgs/JointState", (msg) => {
    state.position = msg.position;
    state.velocity = msg.velocity;
    state.effort = msg.effort;
    const t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
    $("simClock").textContent = `t = ${t.toFixed(2)} s${state.paused ? " (paused)" : ""}`;
    physicsView.setPosition(msg.position);
    renderReadout();
    workflow.recordIO("joint_states_pub", { output: msg });
    throttledPulse("joint_states_pub");
  });

  // Every setpoint change -- ours, /ik_action's, or the trial harness's --
  // arrives here, so the ghost arm always shows what the PID is chasing.
  client.subscribe("/joint_trajectory", "trajectory_msgs/JointTrajectory", (msg) => {
    const point = msg.points?.[msg.points.length - 1];
    if (!point || point.positions.length !== state.links) return;
    showSetpoint(point.positions);
  });

  client.subscribe("/ik_action/feedback", "x", (msg) => {
    workflow.recordIO("ik_action_pub", { output: { __topic: "/ik_action/feedback", ...msg } });
    throttledPulse("ik_action_pub");
    state.activeGoalId = msg.goal_id;
    physicsView.setTarget(msg.target);
    showMsg("targetMsg", `${msg.goal_id}: ${fmt(msg.distance_remaining, 3)} m to go, ${fmt(msg.elapsed, 1)} s elapsed`);
  });

  client.subscribe("/ik_action/result", "x", (msg) => {
    workflow.recordIO("ik_action_pub", { output: { __topic: "/ik_action/result", ...msg } });
    workflow.travel(["arm_state", "ik_action_pub", "bridge", "ui"]);
    if (msg.goal_id === state.activeGoalId) state.activeGoalId = null;
    showMsg("targetMsg", `${msg.goal_id} ${msg.outcome} (final distance ${fmt(msg.final_distance, 3)} m)`, msg.outcome === "reached");
  });

  client.subscribe("/ik_trial/status", "x", (msg) => {
    workflow.recordIO("ik_trial_pub", { output: msg });
    throttledPulse("ik_trial_pub");
    $("trialInfo").textContent = msg.running
      ? `Trial running: ${fmt(msg.elapsed, 1)} / ${fmt(msg.duration, 0)} s, ${msg.targets_reached} reached, error ${msg.error === null ? "–" : fmt(msg.error, 3) + " m"}`
      : `Trial idle (${msg.targets_reached} reached last run)`;
  });
}

function showSetpoint(positions) {
  state.setpoint = positions;
  physicsView.setGhosts([{ label: "setpoint", color: GHOST_COLORS[1], positions }]);
  setJointSliders(positions);
  renderReadout();
}

async function reloadControllerFromBackend() {
  const gains = await call("/pid_controller/set_gains", {});
  fillGains(gains.values);
  const limits = await call("/arm_sim/set_effort_limit", {});
  fillLimits(limits.result ? limits.values.max_effort : all(null));
  $("pidEnabled").checked = (await call("/pid_controller/enable", {})).values.enabled;
}

// --- PID -------------------------------------------------------------------

$("pidEnabled").addEventListener("change", async () => {
  const response = await call("/pid_controller/enable", { data: $("pidEnabled").checked });
  $("pidEnabled").checked = response.values.enabled;
  showMsg("pidMsg", response.values.enabled ? "PID enabled (integral cleared)" : "PID disabled: the arm swings freely", response.result);
});

$("gainPreset").addEventListener("change", () => {
  const preset = PRESETS[$("gainPreset").value];
  if (preset) fillGains(preset());
  $("gainPreset").value = "";
  showMsg("pidMsg", "Preset loaded. Press Apply to send it.");
});

$("limitAll").addEventListener("change", () => {
  const raw = $("limitAll").value.trim();
  for (let i = 0; i < state.links; i++) gainInput("limit", i).value = raw;
  showMsg("pidMsg", raw === "" ? "Limits cleared. Press Apply to send." : `Max τ ${raw} N·m on every joint. Press Apply to send.`);
});

$("applyGainsBtn").addEventListener("click", async () => {
  const { kp, ki, kd, maxEffort } = readGainTable();
  const gains = await call("/pid_controller/set_gains", { kp, ki, kd });
  fillGains(gains.values);
  const limits = await call("/arm_sim/set_effort_limit", { max_effort: maxEffort });
  if (limits.result) fillLimits(limits.values.max_effort);
  const errors = [gains, limits].filter((r) => !r.result).map((r) => r.status);
  showMsg("pidMsg", errors.length ? `Rejected: ${errors.join("; ")}` : "Gains and torque limits applied (integral kept)", errors.length === 0);
});

$("revertGainsBtn").addEventListener("click", async () => {
  await reloadControllerFromBackend();
  showMsg("pidMsg", "Reloaded current values from the backend");
});

// --- Targets ---------------------------------------------------------------

document.querySelectorAll("#targetMode button").forEach((btn) => {
  btn.addEventListener("click", () => {
    state.targetMode = btn.dataset.mode;
    document.querySelectorAll("#targetMode button").forEach((b) => b.classList.toggle("active", b === btn));
    $("jointTargetPanel").hidden = state.targetMode !== "joint";
    $("cartesianPanel").hidden = state.targetMode !== "cartesian";
  });
});

function sendJointTarget() {
  // The sliders show wrapped angles; command the whole-turn equivalent
  // nearest the live pose (as /ik_action does) so the PID never unwinds a lap.
  const positions = Array.from({ length: state.links }, (_, i) => {
    const q = Number($(`jn${i}`).value) / DEG;
    const turns = Math.round((state.position[i] - q) / (2 * Math.PI));
    return Number.isFinite(turns) ? q + turns * 2 * Math.PI : q;
  });
  physicsView.setTarget(null);
  publishSetpoint(positions);
  const tip = forwardKinematics(state.lengths, positions);
  showMsg("targetMsg", `Setpoint sent. Tip will sit at (${fmt(tip.x)}, ${fmt(tip.y)}) m`);
}

$("sendJointBtn").addEventListener("click", sendJointTarget);
$("zeroJointBtn").addEventListener("click", () => {
  for (let i = 0; i < state.links; i++) {
    $(`js${i}`).value = 0;
    $(`jn${i}`).value = 0;
  }
  sendJointTarget();
});

async function sendCartesianGoal() {
  const x = Number($("targetX").value);
  const y = Number($("targetY").value);
  const phiRaw = $("targetPhi").value.trim();
  const phi = state.links === 3 && phiRaw !== "" ? Number(phiRaw) / DEG : undefined;
  const method = $("ikMethod").value;
  physicsView.setTarget({ x, y, phi });

  if (method === "closed_form") {
    const args = { x, y, epsilon: Number($("targetEps").value), success_hold: Number($("targetHold").value) };
    if (phi !== undefined) args.phi = phi;
    const solve = await call("/ik/solve", phi === undefined ? { x, y } : { x, y, phi });
    if (!solve.result) {
      showMsg("targetMsg", `/ik/solve rejected: ${solve.status}`, false);
      return;
    }
    const goal = await call("/ik_action/send_goal", args);
    state.activeGoalId = goal.result ? goal.values.goal_id : state.activeGoalId;
    showMsg("targetMsg", goal.result ? `${goal.values.goal_id} sent` : `send_goal rejected: ${goal.status}`, goal.result);
  } else {
    const solver = IK_METHODS[method];
    const result = solver.solve(state.lengths, state.position, { x, y });
    showMsg("targetMsg", `${solver.label}: ${result.converged ? "converged" : "did not fully converge"} in ${result.iterations} iterations (error ${fmt(result.finalError, 4)} m)`, result.converged);
    publishSetpoint(result.positions);
  }
}

$("sendGoalBtn").addEventListener("click", sendCartesianGoal);
$("cancelGoalBtn").addEventListener("click", async () => {
  const response = await call("/ik_action/cancel_goal", {});
  showMsg("targetMsg", response.result ? "Goal cancelled (arm holds its current setpoint)" : `Cancel rejected: ${response.status}`, response.result);
});

// --- Canvas clicks -----------------------------------------------------------

document.querySelectorAll("#clickMode button").forEach((btn) => {
  btn.addEventListener("click", () => {
    state.clickMode = btn.dataset.mode;
    document.querySelectorAll("#clickMode button").forEach((b) => b.classList.toggle("active", b === btn));
  });
});

physicsView.onClick = async (x, y) => {
  if (state.clickMode === "force") {
    const tip = forwardKinematics(state.lengths, state.position);
    const dx = x - tip.x;
    const dy = y - tip.y;
    const dist = Math.hypot(dx, dy);
    if (dist < 1e-4) return;
    const magnitude = Math.min(dist, 1.5) * 3.0;
    physicsView.flashMarker(x, y, "force");
    await call("/arm_sim/apply_force", { fx: (dx / dist) * magnitude, fy: (dy / dist) * magnitude });
    return;
  }
  $("targetX").value = x.toFixed(3);
  $("targetY").value = y.toFixed(3);
  document.querySelector('#targetMode button[data-mode="cartesian"]').click();
  physicsView.flashMarker(x, y, "target");
  await sendCartesianGoal();
};

// --- Simulation --------------------------------------------------------------

$("applySimBtn").addEventListener("click", async () => {
  const integrator = await call("/arm_sim/set_integrator", { method: $("integrator").value, timestep: Number($("timestep").value) });
  const params = await call("/arm_sim/set_params", { gravity: Number($("gravity").value) });
  $("integrator").value = integrator.values.method;
  $("timestep").value = integrator.values.timestep;
  $("gravity").value = params.values.gravity;
  const errors = [integrator, params].filter((r) => !r.result).map((r) => r.status);
  showMsg("simMsg", errors.length ? `Rejected: ${errors.join("; ")}` : "Simulation settings applied", errors.length === 0);
});

$("pauseBtn").addEventListener("click", async () => {
  const response = await call("/arm_sim/pause", { data: !state.paused });
  state.paused = response.values.paused;
  $("pauseBtn").textContent = state.paused ? "Resume" : "Pause";
});

$("resetBtn").addEventListener("click", async () => {
  const response = await call("/arm_sim/reset", {});
  physicsView.setTarget(null);
  showSetpoint(response.values.position);
  showMsg("simMsg", "Reset: home pose, zero velocity, clock and PID integral cleared");
});

$("trialStartBtn").addEventListener("click", () => call("/ik_trial/start", { duration: 60, epsilon: 0.05, success_hold: 0.2 }));
$("trialStopBtn").addEventListener("click", () => call("/ik_trial/stop", {}));

client
  .connect()
  .then(bootstrap)
  .catch((err) => {
    $("status").textContent = `connect failed: ${err.message}`;
    $("status").className = "status disconnected";
  });
