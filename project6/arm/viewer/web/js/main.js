import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { solvePosition } from "./ik.js";
import { PoseDragger } from "./pose-dragger.js";
import { RobotView } from "./robot-view.js";
import { RosbridgeClient } from "./rosbridge-client.js";

const WS_URL = `ws://${location.hostname || "127.0.0.1"}:8088/`;
const URDF_URL = "/robots/rx200/rx200.urdf";
const MESH_BASE = "/meshes/";
const END_EFFECTOR = "rx200/ee_gripper_link";
const EXTERNAL_ROBOT = "external_robot";
const SAVED_ENDPOINT = "rx200.external_robot";
const ARM_JOINTS = ["waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate"];
const POSES = { home: [0.25,-0.1,-0.21,1.6,0], sleep: [0, -1.88, 1.5, 0.8, 0] };
const FINGERS = { open: 0.037, close: 0.015 };
const SLIDER_PERIOD_MS = 100;
const STATUS_STALE_MS = 2000;
const CONFIRM_MS = 3000;
const REACH_TOLERANCE = 0.005;
const SHOWN_PERIOD_MS = 200;

const ui = Object.fromEntries(
  ["canvas", "status", "hint", "endpointForm", "host", "port", "robotState", "robotDetail", "home", "sleep", "open", "close", "torqueOn", "torqueOff", "armInfo", "joints",
    "speed", "speedValue", "speedInfo", "eeNow", "targetX", "targetY", "targetZ", "useCurrent", "goXyz", "jogStep", "jogStepValue", "xyzInfo"].map((id) => [
    id,
    document.getElementById(id),
  ]),
);

const stage = ui.canvas.parentElement;
const renderer = new THREE.WebGLRenderer({ canvas: ui.canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.toneMapping = THREE.ACESFilmicToneMapping;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xffffff);
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
camera.position.set(0.55, 0.45, 0.55);
const controls = new OrbitControls(camera, ui.canvas);
controls.target.set(0.1, 0.15, 0);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0xd9d2c8, 1.3));
const key = new THREE.DirectionalLight(0xffffff, 2.2);
key.position.set(1.5, 2.5, 1);
key.castShadow = true;
scene.add(key);
const rim = new THREE.DirectionalLight(0xfff4ea, 1.6);
rim.position.set(-1.5, 1.2, -1.2);
scene.add(rim);
const floor = new THREE.Mesh(new THREE.CircleGeometry(1.2, 64), new THREE.MeshStandardMaterial({ color: 0xf7f5f2, roughness: 0.9 }));
floor.rotation.x = -Math.PI / 2;
floor.receiveShadow = true;
scene.add(floor);
scene.add(new THREE.PolarGridHelper(1.2, 16, 6, 64, 0xd6cfc5, 0xe4dfd8));

const robot = new RobotView(scene, MESH_BASE);
const client = new RosbridgeClient(WS_URL, `rx200_viewer_${Math.random().toString(36).slice(2, 8)}`);
const jointStates = new Map();
const sliders = new Map();
let robotStatus = null;
let lastStatusAt = 0;
let ikSeed = null;
let sliderTimer = null;
let sliderTargets = new Map();
let torqueOffArmed = null;
let lastShownAt = 0;

function note(text, isError) {
  ui.armInfo.textContent = text;
  ui.armInfo.classList.toggle("error", Boolean(isError));
}

function setChip(text, kind) {
  ui.robotState.textContent = text;
  ui.robotState.className = `chip ${kind || ""}`;
}

function realRobot() {
  return robotStatus && performance.now() - lastStatusAt < STATUS_STALE_MS;
}

async function guarded(action) {
  try {
    await action();
  } catch (error) {
    note(error.message, true);
  }
}

function publishTargets(names, values) {
  client.publish("/joint_trajectory", "trajectory_msgs/JointTrajectory", {
    joint_names: names,
    points: [{ positions: values, velocities: [], accelerations: [], time_from_start: { sec: 0, nanosec: 0 } }],
  });
}

function readSavedEndpoint() {
  try {
    return JSON.parse(localStorage.getItem(SAVED_ENDPOINT) || "null");
  } catch {
    return null;
  }
}

function showEndpoint(endpoint) {
  if (!endpoint) return;
  ui.host.value = endpoint.host || "";
  ui.port.value = endpoint.port || 9090;
}

async function connectRobot() {
  const endpoint = { host: ui.host.value.trim(), port: Number(ui.port.value) };
  if (!endpoint.host || !Number.isInteger(endpoint.port) || endpoint.port < 1 || endpoint.port > 65535) throw new Error("Enter a host and a port from 1 to 65535.");
  await client.call("/param_server/set_param", { name: EXTERNAL_ROBOT, value: endpoint });
  try {
    localStorage.setItem(SAVED_ENDPOINT, JSON.stringify(endpoint));
  } catch {}
  if (!realRobot()) {
    ui.robotDetail.textContent = "external_robot is set, but rosbridge_robot_client is not running. Start the runtime with make arm.";
    ui.robotDetail.classList.add("error");
  }
}

function showRobotStatus(status) {
  robotStatus = status;
  lastStatusAt = performance.now();
  ui.robotDetail.classList.toggle("error", !status.connected && Boolean(status.url));
  if (!status.url) {
    setChip("not set", "");
    ui.robotDetail.textContent = status.error || "Enter the RX200 rosbridge address.";
  } else if (status.connected) {
    setChip("live", "connected");
    ui.robotDetail.textContent = status.error || `Following /rx200/joint_states from ${status.url} · gripper ${status.gripper}`;
  } else {
    setChip("offline", "disconnected");
    ui.robotDetail.textContent = status.error || `connecting to ${status.url}`;
  }
}

function checkMode() {
  if (!realRobot() && robotStatus) {
    robotStatus = null;
    setChip("simulation", "waiting");
    ui.robotDetail.classList.remove("error");
    ui.robotDetail.textContent = "No rosbridge_robot_client: this is the simulated arm from make demo.";
  }
}

function moveTo(pose) {
  publishTargets(ARM_JOINTS, POSES[pose]);
  note(`Moving to the ${pose} pose${realRobot() ? " on the real arm" : ""}.`);
}

async function gripper(open) {
  const width = open ? FINGERS.open : FINGERS.close;
  publishTargets(["left_finger", "right_finger"], [width, -width]);
  if (realRobot() && robotStatus.connected) await client.call("/arm/gripper", { open });
  note(`${open ? "Opening" : "Closing"} the gripper.`);
}

async function torque(enable) {
  if (!realRobot()) throw new Error("Torque control needs the real arm (make arm).");
  if (!enable && torqueOffArmed === null) {
    ui.torqueOff.textContent = "Confirm torque off";
    ui.torqueOff.classList.add("armed");
    torqueOffArmed = setTimeout(disarmTorqueOff, CONFIRM_MS);
    note("Hold the arm, then press again within 3 s to turn torque off.");
    return;
  }
  disarmTorqueOff();
  await client.call("/arm/torque", { enable });
  note(enable ? "Torque on: the arm holds its pose." : "Torque off: the arm is limp.");
}

function disarmTorqueOff() {
  clearTimeout(torqueOffArmed);
  torqueOffArmed = null;
  ui.torqueOff.textContent = "Torque off";
  ui.torqueOff.classList.remove("armed");
}

async function setSpeed() {
  const speed = Number(ui.speed.value);
  if (!realRobot()) {
    ui.speedInfo.textContent = "The simulated arm ignores the joint speed. Connect the real arm to apply it.";
    return;
  }
  const { acceleration } = await client.call("/arm/speed", { speed });
  ui.speedInfo.classList.remove("error");
  ui.speedInfo.textContent = `Every arm joint now moves at up to ${speed.toFixed(1)} rad/s, accelerating at up to ${acceleration.toFixed(1)} rad/s².`;
}

function gripperPosition() {
  if (!robot.movableJoints().length) return null;
  return robot.forward(robot.chainTo(END_EFFECTOR), (name) => jointStates.get(name) ?? 0);
}

function xyzNote(text, isError) {
  ui.xyzInfo.textContent = text;
  ui.xyzInfo.classList.toggle("error", Boolean(isError));
}

function fillTarget(point) {
  ui.targetX.value = point.x.toFixed(3);
  ui.targetY.value = point.y.toFixed(3);
  ui.targetZ.value = point.z.toFixed(3);
}

function showGripperPosition() {
  const now = performance.now();
  if (now - lastShownAt < SHOWN_PERIOD_MS) return;
  lastShownAt = now;
  const point = gripperPosition();
  ui.eeNow.textContent = point ? `${point.x.toFixed(3)}, ${point.y.toFixed(3)}, ${point.z.toFixed(3)} m` : "—";
  if (point && ui.targetX.value === "") fillTarget(point);
}

function reachTo(target) {
  const chain = robot.chainTo(END_EFFECTOR);
  const { positions, reached } = solvePosition(robot, chain, (name) => jointStates.get(name) ?? 0, target);
  const miss = reached.distanceTo(target);
  if (miss > REACH_TOLERANCE) {
    xyzNote(`(${[target.x, target.y, target.z].map((v) => v.toFixed(3)).join(", ")}) is out of reach: the closest the solver got is ${(miss * 1000).toFixed(0)} mm away. Nothing was sent.`, true);
    return false;
  }
  publishTargets([...positions.keys()], [...positions.values()]);
  fillTarget(target);
  xyzNote(`Moving the gripper to (${[target.x, target.y, target.z].map((v) => v.toFixed(3)).join(", ")}) m${realRobot() ? " on the real arm" : ""}.`);
  return true;
}

function goXyz() {
  const target = typedTarget();
  if (!target) throw new Error("Enter x, y and z in metres.");
  reachTo(target);
}

function typedTarget() {
  const inputs = [ui.targetX, ui.targetY, ui.targetZ];
  if (inputs.some((input) => input.value === "" || !Number.isFinite(Number(input.value)))) return null;
  return new THREE.Vector3(...inputs.map((input) => Number(input.value)));
}

function jog(axis, sign) {
  const start = typedTarget() || gripperPosition();
  if (!start) throw new Error("No joint states yet.");
  const step = Number(ui.jogStep.value) * sign;
  const target = start.clone();
  target[axis] += step;
  reachTo(target);
}

function buildSliders() {
  ui.joints.replaceChildren();
  sliders.clear();
  for (const joint of robot.movableJoints().filter((joint) => ARM_JOINTS.includes(joint.name))) {
    const row = document.createElement("label");
    row.className = "joint";
    const name = document.createElement("span");
    name.textContent = joint.name;
    const input = Object.assign(document.createElement("input"), { type: "range", min: joint.lower, max: joint.upper, step: 0.01, value: 0 });
    const value = document.createElement("output");
    value.textContent = "0.00";
    input.addEventListener("input", () => {
      sliderTargets.set(joint.name, Number(input.value));
      value.textContent = Number(input.value).toFixed(2);
      if (!sliderTimer) sliderTimer = setTimeout(flushSliders, SLIDER_PERIOD_MS);
    });
    row.append(name, input, value);
    ui.joints.append(row);
    sliders.set(joint.name, { input, value });
  }
}

function flushSliders() {
  sliderTimer = null;
  if (sliderTargets.size) publishTargets([...sliderTargets.keys()], [...sliderTargets.values()]);
  sliderTargets = new Map();
}

function showJointStates(message) {
  (message.name || []).forEach((name, index) => jointStates.set(name, message.position[index]));
  showGripperPosition();
  for (const [name, { input, value }] of sliders) {
    if (!jointStates.has(name) || document.activeElement === input) continue;
    input.value = jointStates.get(name);
    value.textContent = jointStates.get(name).toFixed(2);
  }
}

new PoseDragger({
  canvas: ui.canvas,
  camera,
  controls,
  robot,
  positionOf: (name) => jointStates.get(name) ?? 0,
  endEffectors: [END_EFFECTOR],
  onDrag: (joint, value) => {
    publishTargets([joint.name], [value]);
    ui.hint.textContent = `${joint.name} · ${value.toFixed(2)} rad`;
  },
  onReach: (effector, chain, target) => {
    const seed = ikSeed || new Map();
    const { positions, reached } = solvePosition(robot, chain, (name) => seed.get(name) ?? jointStates.get(name) ?? 0, target);
    ikSeed = positions;
    publishTargets([...positions.keys()], [...positions.values()]);
    ui.hint.textContent = `${effector} · ${[reached.x, reached.y, reached.z].map((v) => v.toFixed(3)).join(" ")} m`;
  },
  onEnd: () => {
    ikSeed = null;
  },
  onHover: (target) => {
    if (!target) ui.hint.textContent = "";
    else if (target.effector) ui.hint.textContent = `${target.effector} · drag to move · shift: one joint`;
    else ui.hint.textContent = `${target.joint.name} · ${(jointStates.get(target.joint.name) ?? 0).toFixed(2)} rad`;
  },
});

ui.endpointForm.addEventListener("submit", (event) => {
  event.preventDefault();
  guarded(connectRobot);
});
ui.home.onclick = () => moveTo("home");
ui.sleep.onclick = () => moveTo("sleep");
ui.open.onclick = () => guarded(() => gripper(true));
ui.close.onclick = () => guarded(() => gripper(false));
ui.torqueOn.onclick = () => guarded(() => torque(true));
ui.torqueOff.onclick = () => guarded(() => torque(false));
ui.speed.addEventListener("input", () => (ui.speedValue.textContent = `${Number(ui.speed.value).toFixed(1)} rad/s`));
ui.speed.addEventListener("change", () =>
  setSpeed().catch((error) => {
    ui.speedInfo.textContent = error.message;
    ui.speedInfo.classList.add("error");
  }),
);
ui.jogStep.addEventListener("input", () => (ui.jogStepValue.textContent = `${Number(ui.jogStep.value).toFixed(3)} m`));
const xyzGuarded = (action) => {
  try {
    action();
  } catch (error) {
    xyzNote(error.message, true);
  }
};
ui.useCurrent.onclick = () => xyzGuarded(() => {
  const point = gripperPosition();
  if (!point) throw new Error("No joint states yet.");
  fillTarget(point);
  xyzNote("Filled in the gripper's current position.");
});
ui.goXyz.onclick = () => xyzGuarded(goXyz);
for (const button of document.querySelectorAll(".jog button")) button.onclick = () => xyzGuarded(() => jog(button.dataset.axis, Number(button.dataset.sign)));

client.onStatusChange = (state) => {
  ui.status.textContent = state === "connected" ? "runtime connected" : "waiting for runtime + bridge";
  ui.status.className = `pill ${state}`;
  if (state === "disconnected") setTimeout(start, 1500);
};
client.subscribe("/xform_world", (message) => robot.applyXformWorld(message));
client.subscribe("/joint_states", showJointStates);
client.subscribe("/arm/status", showRobotStatus);

async function loadRobot() {
  const text = await (await fetch(URDF_URL)).text();
  robot.load(text);
  buildSliders();
  await client.call("/param_server/set_param", { name: "robot_description", value: text });
}

async function restoreEndpoint() {
  try {
    const response = await client.callService("/param_server/get_param", { name: EXTERNAL_ROBOT });
    if (response.result && response.values?.value) return showEndpoint(response.values.value);
  } catch {}
  showEndpoint(readSavedEndpoint());
}

async function start() {
  try {
    await client.connect();
    await loadRobot();
    await restoreEndpoint();
  } catch (error) {
    console.error(error);
  }
}

function resize() {
  const { clientWidth: width, clientHeight: height } = stage;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(stage);
resize();

const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  robot.update(Math.min(clock.getDelta(), 0.1));
  controls.update();
  renderer.render(scene, camera);
});

setChip("simulation", "waiting");
showEndpoint(readSavedEndpoint());
setInterval(checkMode, 500);
start();
