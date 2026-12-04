import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";

const DEFAULT_COLOR = new THREE.Color(0xb5470b);

function numbers(text, fallback) {
  if (!text) return fallback;
  const values = text.trim().split(/\s+/).map(Number);
  return values.length >= 3 && values.every(Number.isFinite) ? values : fallback;
}

function children(node, tag) {
  return Array.from(node.children).filter((child) => child.tagName === tag);
}

function applyOrigin(object, origin) {
  if (!origin) return;
  const [x, y, z] = numbers(origin.getAttribute("xyz"), [0, 0, 0]);
  const [roll, pitch, yaw] = numbers(origin.getAttribute("rpy"), [0, 0, 0]);
  object.position.set(x, y, z);
  object.rotation.set(roll, pitch, yaw, "ZYX");
}

function standardMaterial(rgba) {
  const color = rgba ? new THREE.Color(rgba[0], rgba[1], rgba[2]) : DEFAULT_COLOR;
  return new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.15 });
}

function visualColor(visual) {
  const color = children(children(visual, "material")[0] || visual, "color")[0];
  return color ? numbers(color.getAttribute("rgba"), null) : null;
}

function shadowed(object) {
  object.traverse((child) => {
    if (child.isMesh) {
      child.castShadow = true;
      child.receiveShadow = true;
    }
  });
  return object;
}

export class RobotView {
  constructor(parent, meshBase) {
    this.meshBase = meshBase;
    this.root = new THREE.Group();
    parent.add(this.root);
    this.links = new Map();
    this.gltf = new GLTFLoader();
    this.stl = new STLLoader();
  }

  load(urdfText, urdfUrl) {
    this.root.clear();
    this.links.clear();
    this.baseUrl = new URL(urdfUrl, location.href);
    const robot = new DOMParser().parseFromString(urdfText, "application/xml").documentElement;
    for (const link of children(robot, "link")) {
      const group = new THREE.Group();
      group.visible = false;
      const visual = children(link, "visual")[0];
      if (visual) group.add(this.buildVisual(visual));
      this.root.add(group);
      this.links.set(link.getAttribute("name"), { group, position: new THREE.Vector3(), quaternion: new THREE.Quaternion(), scale: new THREE.Vector3(), seen: false });
    }
    return this.links.size;
  }

  buildVisual(visual) {
    const holder = new THREE.Group();
    applyOrigin(holder, children(visual, "origin")[0]);
    const shape = children(visual, "geometry")[0]?.firstElementChild;
    const material = standardMaterial(visualColor(visual));
    if (!shape) return holder;
    if (shape.tagName === "box") {
      const [x, y, z] = numbers(shape.getAttribute("size"), [0.1, 0.1, 0.1]);
      holder.add(shadowed(new THREE.Mesh(new THREE.BoxGeometry(x, y, z), material)));
    } else if (shape.tagName === "cylinder") {
      const radius = Number(shape.getAttribute("radius")) || 0.05;
      const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, Number(shape.getAttribute("length")) || 0.1, 32), material);
      mesh.rotation.x = Math.PI / 2;
      holder.add(shadowed(mesh));
    } else if (shape.tagName === "sphere") {
      holder.add(shadowed(new THREE.Mesh(new THREE.SphereGeometry(Number(shape.getAttribute("radius")) || 0.05, 32, 16), material)));
    } else if (shape.tagName === "mesh") {
      holder.scale.set(...numbers(shape.getAttribute("scale"), [1, 1, 1]));
      this.loadMesh(shape.getAttribute("filename") || "", material).then((object) => holder.add(shadowed(object)));
    }
    return holder;
  }

  meshUrl(filename) {
    if (filename.startsWith("package://")) return filename.replace(/^package:\/\//, this.meshBase);
    return new URL(filename.replace(/^file:\/\//, ""), this.baseUrl).href;
  }

  loadMesh(filename, material) {
    const url = this.meshUrl(filename);
    const placeholder = () => new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.05), material);
    if (/\.(glb|gltf)$/i.test(url)) return this.gltf.loadAsync(url).then((gltf) => gltf.scene, placeholder);
    if (/\.stl$/i.test(url)) {
      return this.stl.loadAsync(url).then((geometry) => {
        geometry.computeVertexNormals();
        return new THREE.Mesh(geometry, material);
      }, placeholder);
    }
    return Promise.resolve(placeholder());
  }

  linkPosition(name) {
    const link = this.links.get(name);
    return link && link.seen ? link.group.position : null;
  }

  applyXformWorld(message) {
    const matrix = new THREE.Matrix4();
    for (const entry of message.transforms || []) {
      const link = this.links.get(entry.child_frame_id);
      if (!link || !Array.isArray(entry.matrix) || entry.matrix.length !== 16) continue;
      matrix.fromArray(entry.matrix).decompose(link.position, link.quaternion, link.scale);
      if (!link.seen) {
        link.seen = true;
        link.group.position.copy(link.position);
        link.group.quaternion.copy(link.quaternion);
        link.group.visible = true;
      }
    }
  }

  update(dt) {
    const blend = 1 - Math.exp(-dt * 12);
    for (const link of this.links.values()) {
      if (!link.seen) continue;
      link.group.position.lerp(link.position, blend);
      link.group.quaternion.slerp(link.quaternion, blend);
    }
  }
}
