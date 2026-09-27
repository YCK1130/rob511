import { RosbridgeClient } from "./rosbridge-client.js";
import { WorkflowDiagram } from "./workflow.js";
import { PhysicsView, GHOST_COLORS } from "./physics-view.js";
import { IK_METHODS, forwardKinematics } from "./ik-methods.js";

const WS_URL = "ws://127.0.0.1:8098/";

const statusEl = document.getElementById("status");
const linkInfoEl = document.getElementById("linkInfo");
const canvasEl = document.getElementById("canvas");
const motorSlider = document.getElementById("motorSlider");
const motorValue = document.getElementById("motorValue");
const ikMethodSelect = document.getElementById("ikMethod");
const phiRow = document.getElementById("phiRow");
const phiSlider = document.getElementById("phiSlider");
const phiValue = document.getElementById("phiValue");
const pauseBtn = document.getElementById("pauseBtn");
const resetBtn = document.getElementById("resetBtn");
const trialStartBtn = document.getElementById("trialStartBtn");
const trialStopBtn = document.getElementById("trialStopBtn");
const trialInfo = document.getElementById("trialInfo");
const ikResultInfo = document.getElementById("ikResultInfo");
const workflowSvg = document.getElementById("workflow");
const detailPanel = document.getElementById("detailPanel");

const workflow = new WorkflowDiagram(workflowSvg, detailPanel);
const physicsView = new PhysicsView(canvasEl);

/** Which workflow node handles each service, and whether it mutates Arm state. */
const SERVICE_GROUP = {
  "/arm_sim/set_params": { node: "arm_control", mutates: true },
  "/arm_sim/set_integrator": { node: "arm_control", mutates: true },
  "/arm_sim/pause": { node: "arm_control", mutates: true },
  "/arm_sim/reset": { node: "arm_control", mutates: true },
  "/pid_controller/enable": { node: "pid", mutates: true },
  "/pid_controller/set_gains": { node: "pid", mutates: true },
  "/ik/solve": { node: "ik_solve", mutates: false },
  "/ik_action/send_goal": { node: "ik_action", mutates: true },
  "/ik_action/cancel_goal": { node: "ik_action", mutates: true },
  "/ik_trial/start": { node: "ik_trial", mutates: true },
  "/ik_trial/skip": { node: "ik_trial", mutates: true },
  "/ik_trial/stop": { node: "ik_trial", mutates: true },
  "/arm_sim/apply_force": { node: "apply_force", mutates: true },
};

let linkCount = 2;
let lastPosition = [0, 0];
let lastCommandedPositions = [0, 0];
let mode = "force";
let ikMethod = "closed_form";
let phiTouched = false;
let phiOverrideRad = 0;
let paused = false;

const client = new RosbridgeClient(WS_URL, `visualizer_${Math.random().toString(36).slice(2, 8)}`, () => {});
client.onStatusChange = (status) => {
  statusEl.textContent = status;
  statusEl.className = `status ${status}`;
};

/** Calls a real service, tracing the request/response through the workflow diagram. */
async function callServiceTraced(service, args) {
  const group = SERVICE_GROUP[service];
  const forwardPath = ["ui", "bridge", "broker", "armsim", group.node, ...(group.mutates ? ["arm_state"] : [])];
  workflow.recordIO(group.node, { input: args });
  workflow.travel(forwardPath); // fires independently of the real call's actual latency
  const response = await client.callService(service, args);
  workflow.recordIO(group.node, { output: { result: response.result, status: response.status, values: response.values } });
  workflow.travel([...forwardPath].reverse());
  return response;
}

function publishJointTrajectoryTraced(positions) {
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

async function bootstrap() {
  const paramsResp = await callServiceTraced("/arm_sim/set_params", {});
  const lengths = paramsResp.values.lengths;
  linkCount = lengths.length;
  physicsView.setLengths(lengths);
  lastCommandedPositions = new Array(linkCount).fill(0);
  linkInfoEl.textContent = `${linkCount}-link arm — lengths [${lengths.map((l) => l.toFixed(2)).join(", ")}] m`;
  phiRow.hidden = !(linkCount === 3);

  // "Motorized pivot" setup: only joint 0 gets nonzero PID gains, so the
  // rest of the chain swings passively under gravity, like a motor-driven
  // pendulum base -- no backend change needed, this is entirely legitimate
  // use of the real per-joint /pid_controller/set_gains contract.
  const kp = lengths.map((_, i) => (i === 0 ? 80 : 0));
  const ki = lengths.map((_, i) => (i === 0 ? 5 : 0));
  const kd = lengths.map((_, i) => (i === 0 ? 10 : 0));
  await callServiceTraced("/pid_controller/set_gains", { kp, ki, kd });
  await callServiceTraced("/pid_controller/enable", { data: true });

  client.subscribe("/joint_states", "sensor_msgs/JointState", (msg) => {
    lastPosition = msg.position;
    physicsView.setPosition(msg.position);
    workflow.recordIO("joint_states_pub", { output: msg });
    throttledPulse("joint_states_pub");
  });

  client.subscribe("/ik_action/feedback", "x", (msg) => {
    workflow.recordIO("ik_action_pub", { output: { __topic: "/ik_action/feedback", ...msg } });
    throttledPulse("ik_action_pub");
    ikResultInfo.textContent = `goal ${msg.goal_id}: ${msg.distance_remaining.toFixed(3)} m remaining, ${msg.elapsed.toFixed(1)}s elapsed`;
  });

  client.subscribe("/ik_action/result", "x", (msg) => {
    workflow.recordIO("ik_action_pub", { output: { __topic: "/ik_action/result", ...msg } });
    workflow.travel(["arm_state", "ik_action_pub", "bridge", "ui"]);
    ikResultInfo.textContent = `goal ${msg.goal_id} ${msg.outcome} (final distance ${msg.final_distance.toFixed(3)} m)`;
  });

  client.subscribe("/ik_trial/status", "x", (msg) => {
    workflow.recordIO("ik_trial_pub", { output: msg });
    throttledPulse("ik_trial_pub");
    trialInfo.textContent = msg.running
      ? `running: ${msg.elapsed.toFixed(1)}/${msg.duration.toFixed(1)}s, reached ${msg.targets_reached}`
      : `idle (${msg.targets_reached} reached last run)`;
  });
}

// --- UI wiring -----------------------------------------------------------

motorSlider.addEventListener("input", () => {
  const deg = Number(motorSlider.value);
  motorValue.textContent = `${deg}°`;
  lastCommandedPositions[0] = (deg * Math.PI) / 180;
  publishJointTrajectoryTraced(lastCommandedPositions);
});

document.querySelectorAll("#modeSegmented button").forEach((btn) => {
  btn.addEventListener("click", () => {
    mode = btn.dataset.mode;
    document.querySelectorAll("#modeSegmented button").forEach((b) => b.classList.toggle("active", b === btn));
  });
});

ikMethodSelect.addEventListener("change", () => {
  ikMethod = ikMethodSelect.value;
  phiRow.hidden = !(linkCount === 3 && ikMethod === "closed_form");
});

phiSlider.addEventListener("input", () => {
  phiTouched = true;
  phiOverrideRad = (Number(phiSlider.value) * Math.PI) / 180;
  phiValue.textContent = `${phiSlider.value}°`;
});

pauseBtn.addEventListener("click", async () => {
  const response = await callServiceTraced("/arm_sim/pause", { data: !paused });
  paused = response.values.paused;
  pauseBtn.textContent = paused ? "Resume" : "Pause";
});

resetBtn.addEventListener("click", () => callServiceTraced("/arm_sim/reset", {}));
trialStartBtn.addEventListener("click", () => callServiceTraced("/ik_trial/start", { duration: 60, epsilon: 0.05, success_hold: 0.2 }));
trialStopBtn.addEventListener("click", () => callServiceTraced("/ik_trial/stop", {}));

physicsView.onClick = async (x, y) => {
  if (mode === "force") {
    const tip = forwardKinematics(physicsView.lengths, lastPosition);
    const dx = x - tip.x;
    const dy = y - tip.y;
    const dist = Math.hypot(dx, dy);
    if (dist < 1e-4) return;
    const magnitude = Math.min(dist, 1.5) * 3.0;
    const fx = (dx / dist) * magnitude;
    const fy = (dy / dist) * magnitude;
    physicsView.flashMarker(x, y, "force");
    await callServiceTraced("/arm_sim/apply_force", { fx, fy });
    return;
  }

  physicsView.flashMarker(x, y, "target");
  if (ikMethod === "closed_form") {
    const args = linkCount === 3 ? { x, y, phi: phiTouched ? phiOverrideRad : Math.atan2(y, x) } : { x, y };
    const solveResp = await callServiceTraced("/ik/solve", args);
    if (!solveResp.result) {
      ikResultInfo.textContent = `/ik/solve rejected: ${solveResp.status}`;
      return;
    }
    const goalResp = await callServiceTraced("/ik_action/send_goal", args);
    ikResultInfo.textContent = goalResp.result ? `goal ${goalResp.values.goal_id} sent (closed-form)` : `send_goal rejected: ${goalResp.status}`;
  } else {
    const method = IK_METHODS[ikMethod];
    const result = method.solve(physicsView.lengths, lastPosition, { x, y });
    ikResultInfo.textContent = `${method.label}: ${result.converged ? "converged" : "did not fully converge"} in ${result.iterations} iterations (final error ${result.finalError.toFixed(4)} m)`;
    lastCommandedPositions = result.positions;
    publishJointTrajectoryTraced(result.positions);
  }
};

client
  .connect()
  .then(bootstrap)
  .catch((err) => {
    statusEl.textContent = `connect failed: ${err.message}`;
    statusEl.className = "status disconnected";
  });

void GHOST_COLORS; // reserved for a future "compare all methods at once" overlay
