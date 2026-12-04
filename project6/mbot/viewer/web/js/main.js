import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RosbridgeClient } from "./rosbridge-client.js";
import { RobotView } from "./robot-view.js";
import { MapView } from "./map-view.js";

const WS_URL = `ws://${location.hostname || "127.0.0.1"}:8088/`;
const URDF_URL = "/robots/mbot/omni.urdf";
const ROOT_LINK = "base_footprint";
const EXTERNAL_ROBOT = "external_robot";
const SAVED_ENDPOINT = "mbot.external_robot";
const MBOT_CALL_MS = 20000;
const MAP_PERIOD_MS = 5000;
const CLICK_SLOP_PX = 5;

const ui = Object.fromEntries(
  [
    "canvas", "status", "cursor", "endpointForm", "host", "port", "robotState", "robotDetail", "poseX", "poseY", "poseTheta", "odometry", "frameGap", "resetChannel", "resetSlam",
    "follow", "refreshMap", "autoMap", "mapInfo", "goal", "clearance", "tolerance", "mode", "holdHeading", "mission", "plan", "send", "stop", "path", "navInfo",
  ].map((id) => [id, document.getElementById(id)]),
);

const stage = ui.canvas.parentElement;
const renderer = new THREE.WebGLRenderer({ canvas: ui.canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.toneMapping = THREE.ACESFilmicToneMapping;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf7f5f2);
const camera = new THREE.PerspectiveCamera(45, 1, 0.02, 200);
camera.position.set(0, 5, 3.6);
const controls = new OrbitControls(camera, ui.canvas);
controls.enableDamping = true;
controls.maxPolarAngle = Math.PI / 2 - 0.05;

scene.add(new THREE.HemisphereLight(0xffffff, 0xd9d2c8, 1.4));
const sun = new THREE.DirectionalLight(0xffffff, 2);
sun.position.set(2, 5, 3);
sun.castShadow = true;
scene.add(sun);
const grid = new THREE.GridHelper(40, 40, 0xd6cfc5, 0xe4dfd8);
grid.position.y = -0.001;
scene.add(grid);

const mapFrame = new THREE.Group();
mapFrame.rotation.x = -Math.PI / 2;
scene.add(mapFrame);
const mapView = new MapView(mapFrame);
const robot = new RobotView(mapFrame, "/meshes/");
const client = new RosbridgeClient(WS_URL, `mbot_viewer_${Math.random().toString(36).slice(2, 8)}`);
const raycaster = new THREE.Raycaster();

let goal = null;
let plannedPath = null;
let pointerDown = null;
let mapTimer = null;
let followed = false;
let mapRequested = false;

function setPill(element, text, kind) {
  element.textContent = text;
  element.className = `${element.classList.contains("chip") ? "chip" : "pill"} ${kind || ""}`;
}

function note(element, text, isError) {
  element.textContent = text;
  element.classList.toggle("error", Boolean(isError));
}

async function guarded(button, action, target) {
  button.disabled = true;
  try {
    await action();
  } catch (error) {
    note(target, error.message, true);
  } finally {
    button.disabled = false;
    ui.send.disabled = !plannedPath;
  }
}

function readSavedEndpoint() {
  try {
    return JSON.parse(localStorage.getItem(SAVED_ENDPOINT) || "null");
  } catch {
    return null;
  }
}

function saveEndpoint(endpoint) {
  try {
    localStorage.setItem(SAVED_ENDPOINT, JSON.stringify(endpoint));
  } catch {}
}

function showEndpoint(endpoint) {
  if (!endpoint) return;
  ui.host.value = endpoint.host || "";
  ui.port.value = endpoint.port || 5005;
}

async function connectRobot() {
  const endpoint = { host: ui.host.value.trim(), port: Number(ui.port.value) };
  if (!endpoint.host || !Number.isInteger(endpoint.port) || endpoint.port < 1 || endpoint.port > 65535) throw new Error("Enter a host and a port from 1 to 65535.");
  await client.call("/param_server/set_param", { name: EXTERNAL_ROBOT, value: endpoint });
  saveEndpoint(endpoint);
  followed = false;
  mapRequested = false;
  setPill(ui.robotState, "connecting", "waiting");
  note(ui.robotDetail, `Polling SLAM_POSE at ws://${endpoint.host}:${endpoint.port}`);
}

function showStatus(status) {
  if (!status.url) {
    setPill(ui.robotState, "not set", "");
    if (status.error) note(ui.robotDetail, status.error, true);
    return;
  }
  setPill(ui.robotState, status.connected ? "live" : "no pose", status.connected ? "connected" : "disconnected");
  note(ui.robotDetail, status.connected ? `SLAM pose from ${status.url}` : status.error || `waiting for ${status.url}`, !status.connected);
  const pose = status.pose;
  ui.poseX.textContent = pose ? pose.x.toFixed(3) : "—";
  ui.poseY.textContent = pose ? pose.y.toFixed(3) : "—";
  ui.poseTheta.textContent = pose ? Math.atan2(Math.sin(pose.theta), Math.cos(pose.theta)).toFixed(3) : "—";
  showOdometry(pose, status.odometry);
  showMission(status.mission);
  if (status.connected && !mapView.map && !mapRequested) {
    mapRequested = true;
    readMap().catch((error) => {
      mapRequested = false;
      note(ui.mapInfo, error.message, true);
    });
  }
}

function wrap(angle) {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

function showOdometry(pose, odometry) {
  ui.odometry.textContent = odometry ? `${odometry.x.toFixed(3)}, ${odometry.y.toFixed(3)}, ${wrap(odometry.theta).toFixed(3)}` : "—";
  ui.frameGap.textContent = pose && odometry ? `${(pose.x - odometry.x).toFixed(3)}, ${(pose.y - odometry.y).toFixed(3)}, ${wrap(pose.theta - odometry.theta).toFixed(3)} rad` : "—";
}

async function resetSlam() {
  const channel = ui.resetChannel.value.trim();
  await client.call("/mbot/reset_slam", { channel }, MBOT_CALL_MS);
  goal = null;
  mapView.setGoal(null);
  showPath(null);
  ui.goal.textContent = "click the map";
  note(ui.mapInfo, `Published a SLAM reset on ${channel}. Reading the new map…`);
  await new Promise((resolve) => setTimeout(resolve, 1000));
  await readMap();
}

function showMission(mission) {
  ui.mission.hidden = !mission;
  if (!mission) return;
  const words = { driving: `driving to waypoint ${mission.waypoint} of ${mission.total}`, arrived: `arrived · ${mission.total} waypoints`, stopped: `stopped at waypoint ${mission.waypoint} of ${mission.total}`, failed: mission.error };
  note(ui.mission, words[mission.state] || mission.state, mission.state === "failed");
  [...ui.path.children].forEach((item, index) => {
    item.classList.toggle("done", index + 1 < mission.waypoint || mission.state === "arrived");
    item.classList.toggle("current", mission.state === "driving" && index + 1 === mission.waypoint);
  });
}

async function readMap() {
  const map = await client.call("/mbot/get_map", {}, MBOT_CALL_MS);
  mapView.setMap(map);
  note(ui.mapInfo, `${map.width} × ${map.height} cells · ${map.meters_per_cell} m/cell · origin (${map.origin_x.toFixed(2)}, ${map.origin_y.toFixed(2)})`);
  if (!followed && !robot.linkPosition(ROOT_LINK)) aim(mapView.center());
}

function setAutoMap() {
  clearInterval(mapTimer);
  mapTimer = ui.autoMap.checked ? setInterval(() => readMap().catch((error) => note(ui.mapInfo, error.message, true)), MAP_PERIOD_MS) : null;
}

function showPath(path) {
  plannedPath = path;
  mapView.setPath(path);
  ui.path.replaceChildren(
    ...(path || []).map((point) => {
      const item = document.createElement("li");
      item.textContent = `${point.x.toFixed(3)}, ${point.y.toFixed(3)}, ${point.theta.toFixed(2)}`;
      return item;
    }),
  );
  ui.send.disabled = !path;
}

function chooseGoal(point) {
  goal = { x: Math.round(point.x * 1000) / 1000, y: Math.round(point.y * 1000) / 1000 };
  mapView.setGoal(goal);
  showPath(null);
  const value = mapView.cellValue(goal.x, goal.y);
  const where = value === null ? (mapView.map ? "outside the map" : "no map read yet") : value < 0 ? "free" : value === 0 ? "unknown" : "occupied";
  ui.goal.textContent = `${goal.x.toFixed(3)}, ${goal.y.toFixed(3)} · ${where}`;
  note(ui.navInfo, "Plan a path to the goal, check it on the map, then send it.");
}

async function planPath() {
  if (!goal) throw new Error("Click the map to choose a goal first.");
  const clearance = Number(ui.clearance.value);
  const { path } = await client.call("/mbot/plan_path", { goal, clearance }, MBOT_CALL_MS);
  showPath(path);
  note(ui.navInfo, `Planned ${path.length} waypoints with ${clearance.toFixed(2)} m clearance. Send it when it looks right.`);
}

async function sendPath() {
  if (!plannedPath) throw new Error("Plan a path first.");
  const tolerance = Number(ui.tolerance.value);
  const mode = ui.mode.value;
  const hold_heading = ui.holdHeading.checked;
  const mission = await client.call("/mbot/send_path", { path: plannedPath, tolerance, mode, hold_heading }, MBOT_CALL_MS);
  showMission(mission);
  const how = mode === "whole"
    ? `Sent the whole path at once${hold_heading ? ", holding the current heading until the last waypoint" : " with the planned headings"}`
    : `Sending one waypoint at a time; the next goes out once the SLAM pose is within ${tolerance.toFixed(2)} m`;
  note(ui.navInfo, `${how}. Watch the robot.`);
}

async function stopRobot() {
  const { held_at } = await client.call("/mbot/stop", {}, MBOT_CALL_MS);
  showPath(null);
  note(ui.navInfo, held_at ? `Replaced the path with a hold at (${held_at.x.toFixed(2)}, ${held_at.y.toFixed(2)}) and sent zero velocity. Use the E-stop if it keeps moving.` : "No SLAM pose, so only zero velocity was sent. Use the E-stop if it keeps moving.", !held_at);
}

function aim(target) {
  if (!target) return;
  const world = mapFrame.localToWorld(target.clone());
  const offset = camera.position.clone().sub(controls.target);
  controls.target.copy(world);
  camera.position.copy(world).add(offset);
}

function mapPoint(event) {
  const rect = ui.canvas.getBoundingClientRect();
  raycaster.setFromCamera(new THREE.Vector2(((event.clientX - rect.left) / rect.width) * 2 - 1, -((event.clientY - rect.top) / rect.height) * 2 + 1), camera);
  return mapView.pick(raycaster);
}

ui.canvas.addEventListener("pointerdown", (event) => {
  pointerDown = { x: event.clientX, y: event.clientY };
});
ui.canvas.addEventListener("pointerup", (event) => {
  const moved = pointerDown && Math.hypot(event.clientX - pointerDown.x, event.clientY - pointerDown.y) > CLICK_SLOP_PX;
  pointerDown = null;
  if (moved || event.button !== 0) return;
  const point = mapPoint(event);
  if (point) chooseGoal(point);
});
ui.canvas.addEventListener("pointermove", (event) => {
  const point = mapPoint(event);
  ui.cursor.textContent = point ? `x ${point.x.toFixed(3)} · y ${point.y.toFixed(3)}` : "";
});

ui.endpointForm.addEventListener("submit", (event) => {
  event.preventDefault();
  guarded(ui.endpointForm.querySelector("button"), connectRobot, ui.robotDetail);
});
ui.refreshMap.onclick = () => guarded(ui.refreshMap, readMap, ui.mapInfo);
ui.resetSlam.onclick = () => guarded(ui.resetSlam, resetSlam, ui.mapInfo);
ui.autoMap.onchange = setAutoMap;
ui.plan.onclick = () => guarded(ui.plan, planPath, ui.navInfo);
ui.send.onclick = () => guarded(ui.send, sendPath, ui.navInfo);
ui.stop.onclick = () => guarded(ui.stop, stopRobot, ui.navInfo);
ui.follow.onchange = () => {
  followed = false;
};

client.onStatusChange = (state) => {
  setPill(ui.status, state === "connected" ? "runtime connected" : "waiting for runtime + bridge", state);
  if (state === "disconnected") setTimeout(start, 1500);
};
client.subscribe("/xform_world", (message) => robot.applyXformWorld(message));
client.subscribe("/mbot/status", showStatus);

async function loadRobot() {
  const text = await (await fetch(URDF_URL)).text();
  robot.load(text, URDF_URL);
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
  const base = robot.linkPosition(ROOT_LINK);
  if (ui.follow.checked && base) {
    if (!followed) aim(base.clone());
    const offset = camera.position.clone().sub(controls.target);
    controls.target.lerp(mapFrame.localToWorld(base.clone()), 0.08);
    camera.position.copy(controls.target).add(offset);
    followed = true;
  }
  controls.update();
  renderer.render(scene, camera);
});

showEndpoint(readSavedEndpoint());
start();
