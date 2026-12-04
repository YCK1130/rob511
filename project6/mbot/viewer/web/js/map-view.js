import * as THREE from "three";

const UNKNOWN = [0, 0, 0, 0];
const FREE = [255, 255, 255, 255];
const OCCUPIED = [28, 26, 23, 255];
const PATH_COLOR = 0xf26b1d;
const GOAL_COLOR = 0xb5470b;

function decodeCells(base64) {
  const text = atob(base64);
  const cells = new Int8Array(text.length);
  for (let index = 0; index < text.length; index++) cells[index] = (text.charCodeAt(index) << 24) >> 24;
  return cells;
}

function cellColor(value) {
  if (value === 0) return UNKNOWN;
  if (value < 0) return FREE;
  const strength = Math.min(1, 0.35 + value / 127);
  return OCCUPIED.map((channel, index) => (index === 3 ? 255 : Math.round(FREE[index] + (channel - FREE[index]) * strength)));
}

export class MapView {
  constructor(frame) {
    this.group = new THREE.Group();
    frame.add(this.group);
    this.picker = new THREE.Mesh(new THREE.PlaneGeometry(400, 400), new THREE.MeshBasicMaterial({ visible: false }));
    this.group.add(this.picker);
    this.surface = null;
    this.path = new THREE.Group();
    this.path.position.z = 0.004;
    this.group.add(this.path);
    this.goal = new THREE.Mesh(new THREE.RingGeometry(0.05, 0.075, 32), new THREE.MeshBasicMaterial({ color: GOAL_COLOR, side: THREE.DoubleSide }));
    this.goal.position.z = 0.005;
    this.goal.visible = false;
    this.group.add(this.goal);
    this.map = null;
  }

  setMap(map) {
    const cells = decodeCells(map.cells);
    if (cells.length !== map.width * map.height) throw new Error("map cells do not match width × height");
    const pixels = new Uint8Array(cells.length * 4);
    cells.forEach((value, index) => pixels.set(cellColor(value), index * 4));
    const texture = new THREE.DataTexture(pixels, map.width, map.height, THREE.RGBAFormat);
    texture.magFilter = THREE.NearestFilter;
    texture.colorSpace = THREE.SRGBColorSpace;
    texture.needsUpdate = true;
    const width = map.width * map.meters_per_cell;
    const height = map.height * map.meters_per_cell;
    if (this.surface) {
      this.surface.geometry.dispose();
      this.surface.material.map.dispose();
      this.surface.material.dispose();
      this.group.remove(this.surface);
    }
    this.surface = new THREE.Mesh(new THREE.PlaneGeometry(width, height), new THREE.MeshBasicMaterial({ map: texture, transparent: true }));
    this.surface.position.set(map.origin_x + width / 2, map.origin_y + height / 2, 0.002);
    this.group.add(this.surface);
    this.map = { ...map, cells };
  }

  center() {
    if (!this.map) return null;
    return new THREE.Vector3(this.map.origin_x + (this.map.width * this.map.meters_per_cell) / 2, this.map.origin_y + (this.map.height * this.map.meters_per_cell) / 2, 0);
  }

  cellValue(x, y) {
    if (!this.map) return null;
    const column = Math.floor((x - this.map.origin_x) / this.map.meters_per_cell);
    const row = Math.floor((y - this.map.origin_y) / this.map.meters_per_cell);
    if (column < 0 || row < 0 || column >= this.map.width || row >= this.map.height) return null;
    return this.map.cells[row * this.map.width + column];
  }

  pick(raycaster) {
    const hit = raycaster.intersectObject(this.picker, false)[0];
    return hit ? this.group.worldToLocal(hit.point.clone()) : null;
  }

  setGoal(point) {
    this.goal.visible = Boolean(point);
    if (point) this.goal.position.set(point.x, point.y, 0.005);
  }

  setPath(points) {
    this.path.clear();
    if (!points || points.length === 0) return;
    const line = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(points.map((point) => new THREE.Vector3(point.x, point.y, 0))),
      new THREE.LineBasicMaterial({ color: PATH_COLOR }),
    );
    this.path.add(line);
    const dot = new THREE.CircleGeometry(0.025, 16);
    const material = new THREE.MeshBasicMaterial({ color: PATH_COLOR });
    for (const point of points) {
      const marker = new THREE.Mesh(dot, material);
      marker.position.set(point.x, point.y, 0);
      this.path.add(marker);
    }
  }
}
