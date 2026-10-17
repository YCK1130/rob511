import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RosbridgeClient } from "./rosbridge-client.js";
import { RobotView } from "./robot-view.js";
import { defaultCues } from "./cues.js";
import { ChoreographyEditor } from "./choreography-editor.js";
import { PoseDragger } from "./pose-dragger.js";
import { solvePosition } from "./ik.js";

const WS_URL = `ws://${location.hostname || "127.0.0.1"}:8088/`;
const MESH_BASE = "/meshes/";
const AUDIO_CANDIDATES = ["audio/rickroll_10s.mp3", "audio/rickroll.mp3", "audio/rickroll.m4a", "audio/rickroll.ogg", "audio/rickroll.wav"];
const ROBOTS = {
  aloha: {
    key: "aloha",
    name: "ALOHA",
    endEffectors: ["left/ee_gripper_link", "right/ee_gripper_link"],
    urdf: "/robots/aloha/aloha.urdf",
    free: "rickroll_aloha",
    synced: "rickroll_aloha_sync",
    credit: "ViperX 300 S description and meshes © Trossen Robotics, BSD 3-Clause",
    camera: [1.75, 1.6, 0.75],
    target: [-0.25, 1.08, 0],
  },
  fetch: {
    key: "fetch",
    name: "Fetch",
    endEffectors: ["gripper_link"],
    urdf: "/robots/fetch/fetch.urdf",
    free: "rickroll_fetch",
    synced: "rickroll_fetch_sync",
    credit: "Fetch robot description © Fetch Robotics, Inc., CC BY-NC-SA 4.0",
    camera: [3.2, 1.45, 1.9],
    target: [0, 0.8, 0],
  },
};
const ROBOT = ROBOTS[new URLSearchParams(location.search).get("robot")] || ROBOTS.aloha;
const SYNC_PERIOD_MS = 40;

const canvas = document.getElementById("canvas");
const stage = canvas.parentElement;
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1a1628);
scene.fog = new THREE.Fog(0x1a1628, 6, 14);

const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 50);
camera.position.set(...ROBOT.camera);
const controls = new OrbitControls(camera, canvas);
controls.target.set(...ROBOT.target);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xfff1e0, 0x2a1f3d, 1.1));
const key = new THREE.DirectionalLight(0xffffff, 2.2);
key.position.set(3, 5, 2);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.camera.left = key.shadow.camera.bottom = -2;
key.shadow.camera.right = key.shadow.camera.top = 2;
scene.add(key);
const rim = new THREE.DirectionalLight(0x9db8ff, 2.4);
rim.position.set(-3, 2.5, -2.5);
scene.add(rim);
const disco = [0xff4d6d, 0x4cc9f0, 0xffd166].map((color, index) => {
  const light = new THREE.PointLight(color, 6, 6, 1.5);
  light.userData.phase = (index * Math.PI * 2) / 3;
  scene.add(light);
  return light;
});

const floor = new THREE.Mesh(new THREE.CircleGeometry(4, 64), new THREE.MeshStandardMaterial({ color: 0x1b1728, roughness: 0.9 }));
floor.rotation.x = -Math.PI / 2;
floor.receiveShadow = true;
scene.add(floor);
const grid = new THREE.PolarGridHelper(4, 16, 8, 64, 0x3a3150, 0x2a2340);
grid.position.y = 0.001;
scene.add(grid);

const robot = new RobotView(scene, MESH_BASE);
const client = new RosbridgeClient(WS_URL, `urdf_viewer_${Math.random().toString(36).slice(2, 8)}`);

const ui = Object.fromEntries(
  ["status", "loadRobot", "dance", "pause", "reset", "syncToggle", "audio", "audioSource", "poseHint", "robotName", "credit"].map((id) => [id, document.getElementById(id)]),
);

let fsmRunning = false;
let deployedKey = null;
const jointStates = new Map();
let resolvePresets;
const presetsReady = new Promise((resolve) => (resolvePresets = resolve));
let wantedMove = null;
let firedMove = null;
let firing = false;

function setStatus(text, kind) {
  ui.status.textContent = text;
  ui.status.className = `pill ${kind || ""}`;
}

function showStatus(status) {
  fsmRunning = Boolean(status.running);
  ui.pause.textContent = fsmRunning ? "Pause FSM" : "Resume FSM";
}

async function guarded(action) {
  try {
    await action();
  } catch (error) {
    setStatus(error.message, "disconnected");
    console.error(error);
  }
}

async function loadRobot() {
  const text = await (await fetch(ROBOT.urdf)).text();
  const links = robot.load(text);
  await client.call("/param_server/set_param", { name: "robot_description", value: text });
  setStatus(`${ROBOT.name} loaded · ${links} links`, "connected");
}

async function deployDocument(document, initialState, key) {
  await client.call("/fsm/update_logic", initialState ? { ...document, initial_state: initialState } : document);
  deployedKey = key;
}

async function loadPresets() {
  let presets = new Map();
  try {
    const document = await client.call("/fsm/load_from_file", { identifier: ROBOT.synced });
    presets = new Map(
      document.states.map((state) => [state.name, Object.fromEntries(state.target.joint_names.map((joint, index) => [joint, state.target.positions[index]]))]),
    );
  } catch (error) {
    console.error(error);
  }
  editor.setPresets(presets, defaultCues);
  resolvePresets();
}

let lastJointStates = 0;
let runtimeHealthy = true;

function checkRuntime() {
  if (client.ws?.readyState !== WebSocket.OPEN) return;
  const healthy = performance.now() - lastJointStates < 2000;
  if (healthy === runtimeHealthy) return;
  runtimeHealthy = healthy;
  if (healthy) setStatus(`${ROBOT.name} loaded`, "connected");
  else setStatus("no /joint_states — restart make demo", "disconnected");
}

async function freeDance() {
  ui.syncToggle.checked = false;
  ui.audio.pause();
  await deployDocument(await client.call("/fsm/load_from_file", { identifier: ROBOT.free }), null, "free");
}

async function togglePause() {
  await client.call("/fsm/set_running", { data: !fsmRunning });
}

async function reset() {
  ui.syncToggle.checked = false;
  await client.call("/fsm/set_running", { data: false });
  await client.call("/joint_state_publisher/reset", {});
  deployedKey = null;
}

async function pumpSync() {
  if (firing) return;
  firing = true;
  try {
    while (ui.syncToggle.checked && wantedMove && wantedMove !== firedMove) {
      const move = wantedMove;
      const document = editor.fsmDocument();
      if (!document) break;
      const key = JSON.stringify(document);
      if (key !== deployedKey) {
        await deployDocument(document, move, key);
      } else {
        if (!fsmRunning) await client.call("/fsm/set_running", { data: true });
        await client.call("/fsm/fire_transition", { transition: `to_${move}` });
      }
      firedMove = move;
    }
  } catch (error) {
    setStatus(error.message, "disconnected");
    firedMove = null;
    deployedKey = null;
  } finally {
    firing = false;
  }
}

function currentPose() {
  return Object.fromEntries(
    robot
      .movableJoints()
      .filter((joint) => jointStates.has(joint.name))
      .map((joint) => [joint.name, Math.round(jointStates.get(joint.name) * 1000) / 1000]),
  );
}

function showJoint(joint, value) {
  ui.poseHint.textContent = joint ? `${joint.name} · ${value.toFixed(joint.kind === "prismatic" ? 3 : 2)}${joint.kind === "prismatic" ? " m" : " rad"}` : "";
}

function showEffector(effector, point) {
  const where = point ? ` · ${[point.x, point.y, point.z].map((v) => v.toFixed(3)).join(" ")} m` : " · shift: joint";
  ui.poseHint.textContent = `${effector}${where}`;
}

function publishTargets(names, values) {
  client.publish("/joint_trajectory", "trajectory_msgs/JointTrajectory", {
    joint_names: names,
    points: [{ positions: values, velocities: [], accelerations: [], time_from_start: { sec: 0, nanosec: 0 } }],
  });
}

const marker = new THREE.Mesh(new THREE.SphereGeometry(0.018, 24, 12), new THREE.MeshBasicMaterial({ color: 0xffd166, depthTest: false, transparent: true, opacity: 0.9 }));
marker.renderOrder = 10;
marker.visible = false;
scene.add(marker);
let ikSeed = null;

const editor = new ChoreographyEditor({
  elements: Object.fromEntries(
    ["recordPose", "presetPick", "addPreset", "nowLabel", "cueList", "saveCues", "exportCues", "resetCues", "saveState"].map((id) => [id, document.getElementById(id)]),
  ),
  audio: ui.audio,
  robot: ROBOT.key,
  currentPose,
  onChange: () => {
    firedMove = null;
  },
  onSave: async (identifier, document) => {
    if (document) await client.call("/fsm/save_to_file", { identifier, ...document });
  },
});

new PoseDragger({
  canvas,
  camera,
  controls,
  robot,
  positionOf: (name) => jointStates.get(name) ?? 0,
  endEffectors: ROBOT.endEffectors,
  onDrag: (joint, value) => {
    if (!ui.audio.paused) ui.audio.pause();
    publishTargets([joint.name], [value]);
    showJoint(joint, value);
  },
  onReach: (effector, chain, target, world) => {
    if (!ui.audio.paused) ui.audio.pause();
    const seed = ikSeed || new Map();
    const { positions, reached } = solvePosition(robot, chain, (name) => seed.get(name) ?? jointStates.get(name) ?? 0, target);
    ikSeed = positions;
    publishTargets([...positions.keys()], [...positions.values()]);
    marker.position.copy(world);
    marker.visible = true;
    showEffector(effector, reached);
  },
  onEnd: () => {
    ikSeed = null;
    marker.visible = false;
  },
  onHover: (target) => {
    if (!target) showJoint(null, 0);
    else if (target.effector) showEffector(target.effector, null);
    else showJoint(target.joint, jointStates.get(target.joint.name) ?? 0);
  },
});

function syncTick() {
  checkRuntime();
  const songTime = ui.audio.currentTime || 0;
  editor.highlight(songTime);
  const cue = editor.cueAt(songTime);
  if (!cue || !ui.syncToggle.checked || document.hidden || client.ws?.readyState !== WebSocket.OPEN) return;
  wantedMove = editor.stateName(cue);
  if (wantedMove !== firedMove) pumpSync();
}

function useAudio(blob, url) {
  const name = url.split("/").pop().replace(/\.[^.]+$/, "");
  ui.audio.dataset.file = url.split("/").pop();
  ui.audio.addEventListener("loadedmetadata", () => presetsReady.then(() => editor.load(name)), { once: true });
  ui.audio.src = URL.createObjectURL(blob);
}

async function findBundledAudio() {
  for (const url of AUDIO_CANDIDATES) {
    try {
      const response = await fetch(url);
      if (response.ok) return useAudio(await response.blob(), url);
    } catch {}
  }
  ui.audioSource.innerHTML = "No song found at <code>viewer/web/audio/rickroll_10s.mp3</code>.";
  ui.audioSource.hidden = false;
}

ui.audio.addEventListener("play", () => {
  if (!ui.syncToggle.checked) {
    ui.syncToggle.checked = true;
    firedMove = null;
  }
});
ui.loadRobot.onclick = () => guarded(loadRobot);
ui.dance.onclick = () => guarded(freeDance);
ui.pause.onclick = () => guarded(togglePause);
ui.reset.onclick = () => guarded(reset);
ui.syncToggle.onchange = () => {
  firedMove = null;
};
window.addEventListener("keydown", (event) => {
  if (event.target instanceof HTMLInputElement || event.target instanceof HTMLSelectElement) return;
  if (event.key === "h" || event.key === "H") document.body.classList.toggle("clean");
  if (event.key === " ") {
    event.preventDefault();
    if (ui.audio.paused) ui.audio.play();
    else ui.audio.pause();
  }
});

client.onStatusChange = (state) => {
  setStatus(state === "disconnected" ? "waiting for make demo + bridge" : state, state);
  if (state === "disconnected") {
    deployedKey = null;
    firedMove = null;
    setTimeout(connect, 1500);
  }
};
client.subscribe("/xform_world", (message) => robot.applyXformWorld(message));
client.subscribe("/fsm/status", showStatus);
client.subscribe("/joint_states", (message) => {
  lastJointStates = performance.now();
  (message.name || []).forEach((name, index) => jointStates.set(name, message.position[index]));
});

async function connect() {
  try {
    await client.connect();
    await loadRobot();
    await loadPresets();
    if (new URLSearchParams(location.search).has("free")) await freeDance();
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
document.addEventListener("visibilitychange", () => {
  if (!document.hidden) firedMove = null;
});
resize();

const clock = new THREE.Clock();
renderer.setAnimationLoop(() => {
  const dt = Math.min(clock.getDelta(), 0.1);
  const t = clock.elapsedTime;
  robot.update(dt);
  for (const light of disco) {
    const angle = t * 0.9 + light.userData.phase;
    light.position.set(Math.cos(angle) * 2.2, 2.2 + Math.sin(t * 2 + light.userData.phase) * 0.3, Math.sin(angle) * 2.2);
  }
  controls.update();
  renderer.render(scene, camera);
});

ui.robotName.textContent = ROBOT.name;
ui.credit.textContent = ROBOT.credit;
document.title = `${ROBOT.name} Rick Roll`;
findBundledAudio();
setInterval(syncTick, SYNC_PERIOD_MS);
connect();
