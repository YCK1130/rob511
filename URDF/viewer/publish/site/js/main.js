import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RobotView } from "./robot-view.js";

const ROBOT_URL = "robots/aloha.urdf";
const MESH_BASE = "meshes/";
const MOTION_URL = "data/motion.json";
const STRIDE = 7;

const canvas = document.getElementById("canvas");
const stage = canvas.parentElement;
const audio = document.getElementById("audio");
const sound = document.getElementById("sound");

const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xffffff);
scene.fog = new THREE.Fog(0xffffff, 6, 14);

const camera = new THREE.PerspectiveCamera(40, 1, 0.05, 50);
camera.position.set(1.75, 1.6, 0.75);
const controls = new OrbitControls(camera, canvas);
controls.target.set(-0.25, 1.08, 0);
controls.enableDamping = true;
controls.enablePan = false;
controls.minDistance = 0.8;
controls.maxDistance = 6;

scene.add(new THREE.HemisphereLight(0xffffff, 0xd9d2c8, 1.1));
const key = new THREE.DirectionalLight(0xffffff, 2.2);
key.position.set(3, 5, 2);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.camera.left = key.shadow.camera.bottom = -2;
key.shadow.camera.right = key.shadow.camera.top = 2;
scene.add(key);
const rim = new THREE.DirectionalLight(0xfff4ea, 2.4);
rim.position.set(-3, 2.5, -2.5);
scene.add(rim);
const disco = [0xf26b1d, 0xffd8bd, 0xffffff].map((color, index) => {
  const light = new THREE.PointLight(color, 6, 6, 1.5);
  light.userData.phase = (index * Math.PI * 2) / 3;
  scene.add(light);
  return light;
});

const floor = new THREE.Mesh(new THREE.CircleGeometry(4, 64), new THREE.MeshStandardMaterial({ color: 0xf7f5f2, roughness: 0.9 }));
floor.rotation.x = -Math.PI / 2;
floor.receiveShadow = true;
scene.add(floor);
const grid = new THREE.PolarGridHelper(4, 16, 8, 64, 0xd6cfc5, 0xe4dfd8);
grid.position.y = 0.001;
scene.add(grid);

const robot = new RobotView(scene, MESH_BASE);
let motion = null;
let fallbackStart = performance.now();

function frameIndex(t) {
  const frames = motion.frames;
  let low = 0;
  let high = frames.length - 1;
  if (t <= frames[0][0]) return 0;
  while (low < high) {
    const mid = (low + high + 1) >> 1;
    if (frames[mid][0] <= t) low = mid;
    else high = mid - 1;
  }
  return low;
}

const position = new THREE.Vector3();
const quaternion = new THREE.Quaternion();
const nextPosition = new THREE.Vector3();
const nextQuaternion = new THREE.Quaternion();

function pose(t) {
  const frames = motion.frames;
  const index = frameIndex(t);
  const current = frames[index];
  const following = frames[(index + 1) % frames.length];
  const span = index + 1 < frames.length ? following[0] - current[0] : motion.duration - current[0] + following[0];
  const blend = span > 0 ? THREE.MathUtils.clamp((t - current[0]) / span, 0, 1) : 0;
  motion.links.forEach((name, link) => {
    const entry = robot.links.get(name);
    if (!entry) return;
    const offset = 1 + link * STRIDE;
    position.fromArray(current, offset);
    quaternion.fromArray(current, offset + 3);
    nextPosition.fromArray(following, offset);
    nextQuaternion.fromArray(following, offset + 3);
    entry.group.position.copy(position.lerp(nextPosition, blend));
    entry.group.quaternion.copy(quaternion.slerp(nextQuaternion, blend));
    entry.group.visible = true;
  });
}

function songTime() {
  if (!audio.paused && Number.isFinite(audio.currentTime)) return audio.currentTime % motion.duration;
  return (((performance.now() - fallbackStart) / 1000) % motion.duration + motion.duration) % motion.duration;
}

async function startAudio() {
  try {
    audio.muted = false;
    await audio.play();
    sound.hidden = true;
  } catch {
    audio.muted = true;
    try {
      await audio.play();
    } catch {}
    sound.hidden = false;
  }
}

function enableSound() {
  audio.muted = false;
  audio.play().then(() => (sound.hidden = true), () => {});
}

sound.addEventListener("click", enableSound);
window.addEventListener("pointerdown", enableSound, { once: true });
window.addEventListener("keydown", enableSound, { once: true });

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
  const t = clock.getElapsedTime();
  if (motion) pose(songTime());
  for (const light of disco) {
    const angle = t * 0.9 + light.userData.phase;
    light.position.set(Math.cos(angle) * 2.2, 2.2 + Math.sin(t * 2 + light.userData.phase) * 0.3, Math.sin(angle) * 2.2);
  }
  controls.update();
  renderer.render(scene, camera);
});

const [urdf, data] = await Promise.all([fetch(ROBOT_URL).then((response) => response.text()), fetch(MOTION_URL).then((response) => response.json())]);
robot.load(urdf);
motion = data;
fallbackStart = performance.now();
startAudio();
