import * as THREE from "three";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";
import { STLLoader } from "three/addons/loaders/STLLoader.js";

const DEFAULT_COLOR = new THREE.Color(0.75, 0.76, 0.78);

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

function originMatrix(origin) {
  const object = new THREE.Object3D();
  applyOrigin(object, origin);
  object.updateMatrix();
  return object.matrix.clone();
}

function namedColors(robot) {
  const colors = new Map();
  for (const material of children(robot, "material")) {
    const color = children(material, "color")[0];
    if (color) colors.set(material.getAttribute("name"), numbers(color.getAttribute("rgba"), [0.75, 0.75, 0.75, 1]));
  }
  return colors;
}

function visualColor(visual, colors) {
  const material = children(visual, "material")[0];
  if (!material) return null;
  const color = children(material, "color")[0];
  if (color) return numbers(color.getAttribute("rgba"), [0.75, 0.75, 0.75, 1]);
  return colors.get(material.getAttribute("name")) || null;
}

function standardMaterial(rgba) {
  const color = rgba ? new THREE.Color(rgba[0], rgba[1], rgba[2]) : DEFAULT_COLOR;
  const opacity = rgba && rgba.length > 3 ? rgba[3] : 1;
  return new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.15, transparent: opacity < 1, opacity });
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
  constructor(scene, meshBase) {
    this.meshBase = meshBase;
    this.root = new THREE.Group();
    this.root.rotation.x = -Math.PI / 2;
    scene.add(this.root);
    this.links = new Map();
    this.joints = new Map();
    this.parentJoint = new Map();
    this.collada = new ColladaLoader();
    this.stl = new STLLoader();
  }

  load(urdfText) {
    this.root.clear();
    this.links.clear();
    this.joints.clear();
    this.parentJoint.clear();
    const robot = new DOMParser().parseFromString(urdfText, "application/xml").documentElement;
    const colors = namedColors(robot);
    for (const joint of children(robot, "joint")) {
      const limit = children(joint, "limit")[0];
      const kind = joint.getAttribute("type");
      const parsed = {
        name: joint.getAttribute("name"),
        kind,
        parent: children(joint, "parent")[0]?.getAttribute("link"),
        child: children(joint, "child")[0]?.getAttribute("link"),
        axis: new THREE.Vector3(...numbers(children(joint, "axis")[0]?.getAttribute("xyz"), [1, 0, 0])).normalize(),
        origin: originMatrix(children(joint, "origin")[0]),
        lower: kind === "continuous" || !limit ? -Infinity : Number(limit.getAttribute("lower") ?? 0),
        upper: kind === "continuous" || !limit ? Infinity : Number(limit.getAttribute("upper") ?? 0),
      };
      this.joints.set(parsed.name, parsed);
      this.parentJoint.set(parsed.child, parsed);
    }
    for (const link of children(robot, "link")) {
      const group = new THREE.Group();
      group.visible = false;
      group.userData.link = link.getAttribute("name");
      const visual = children(link, "visual")[0];
      if (visual) group.add(this.buildVisual(visual, colors));
      this.root.add(group);
      this.links.set(link.getAttribute("name"), { group, position: new THREE.Vector3(), quaternion: new THREE.Quaternion(), scale: new THREE.Vector3(), seen: false });
    }
    return this.links.size;
  }

  buildVisual(visual, colors) {
    const holder = new THREE.Group();
    applyOrigin(holder, children(visual, "origin")[0]);
    const geometry = children(visual, "geometry")[0];
    const shape = geometry && geometry.firstElementChild;
    const material = standardMaterial(visualColor(visual, colors));
    if (!shape) return holder;
    if (shape.tagName === "box") {
      const [x, y, z] = numbers(shape.getAttribute("size"), [0.1, 0.1, 0.1]);
      holder.add(shadowed(new THREE.Mesh(new THREE.BoxGeometry(x, y, z), material)));
    } else if (shape.tagName === "cylinder") {
      const radius = Number(shape.getAttribute("radius")) || 0.05;
      const length = Number(shape.getAttribute("length")) || 0.1;
      const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length, 32), material);
      mesh.rotation.x = Math.PI / 2;
      holder.add(shadowed(mesh));
    } else if (shape.tagName === "sphere") {
      holder.add(shadowed(new THREE.Mesh(new THREE.SphereGeometry(Number(shape.getAttribute("radius")) || 0.05, 32, 16), material)));
    } else if (shape.tagName === "mesh") {
      const scale = numbers(shape.getAttribute("scale"), [1, 1, 1]);
      holder.scale.set(scale[0], scale[1], scale[2]);
      this.loadMesh(shape.getAttribute("filename") || "", material).then((object) => holder.add(shadowed(object)));
    }
    return holder;
  }

  meshUrl(filename) {
    return filename.replace(/^package:\/\//, this.meshBase).replace(/^file:\/\//, "");
  }

  loadMesh(filename, material) {
    const url = this.meshUrl(filename);
    const placeholder = () => new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.05), material);
    if (/\.dae$/i.test(url)) {
      return this.collada.loadAsync(url).then((collada) => {
        collada.scene.rotation.set(0, 0, 0);
        const extras = [];
        collada.scene.traverse((child) => {
          if (child.isLight || child.isCamera) extras.push(child);
        });
        extras.forEach((child) => child.removeFromParent());
        return collada.scene;
      }, placeholder);
    }
    if (/\.stl$/i.test(url)) {
      return this.stl.loadAsync(url).then((geometry) => {
        geometry.computeVertexNormals();
        return new THREE.Mesh(geometry, material);
      }, placeholder);
    }
    return Promise.resolve(placeholder());
  }

  movableJoints() {
    return [...this.joints.values()].filter((joint) => joint.kind !== "fixed");
  }

  drivingJoint(linkName) {
    let joint = this.parentJoint.get(linkName);
    while (joint && joint.kind === "fixed") joint = this.parentJoint.get(joint.parent);
    return joint || null;
  }

  chainTo(linkName) {
    const chain = [];
    let joint = this.parentJoint.get(linkName);
    while (joint) {
      chain.unshift(joint);
      joint = this.parentJoint.get(joint.parent);
    }
    return chain;
  }

  rootPose(chain) {
    const rootName = chain.length ? chain[0].parent : null;
    const root = rootName && this.links.get(rootName);
    return root && root.seen ? new THREE.Matrix4().compose(root.position, root.quaternion, new THREE.Vector3(1, 1, 1)) : new THREE.Matrix4();
  }

  forward(chain, positionOf) {
    const pose = this.rootPose(chain);
    const motion = new THREE.Matrix4();
    for (const joint of chain) {
      pose.multiply(joint.origin);
      const q = joint.kind === "fixed" ? 0 : positionOf(joint.name);
      if (joint.kind === "prismatic") motion.makeTranslation(joint.axis.x * q, joint.axis.y * q, joint.axis.z * q);
      else if (joint.kind === "fixed") motion.identity();
      else motion.makeRotationAxis(joint.axis, q);
      pose.multiply(motion);
    }
    return new THREE.Vector3().setFromMatrixPosition(pose);
  }

  toRobotFrame(worldPoint) {
    this.root.updateWorldMatrix(true, false);
    return this.root.worldToLocal(worldPoint.clone());
  }

  toWorld(robotPoint) {
    this.root.updateWorldMatrix(true, false);
    return this.root.localToWorld(robotPoint.clone());
  }

  ownerOf(linkName, endEffectors) {
    return endEffectors.find((effector) => this.chainTo(effector).some((joint) => joint.child === linkName)) || null;
  }

  pick(raycaster) {
    const hits = raycaster.intersectObjects([...this.links.values()].map((link) => link.group), true);
    for (const hit of hits) {
      let node = hit.object;
      while (node && !node.userData.link) node = node.parent;
      const joint = node && this.drivingJoint(node.userData.link);
      if (joint) return { joint, link: node.userData.link, point: hit.point.clone() };
    }
    return null;
  }

  jointFrame(joint) {
    const child = this.links.get(joint.child).group;
    child.updateWorldMatrix(true, false);
    const pivot = new THREE.Vector3().setFromMatrixPosition(child.matrixWorld);
    const rotation = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().extractRotation(child.matrixWorld));
    return { pivot, axis: joint.axis.clone().applyQuaternion(rotation).normalize() };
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
    const blend = 1 - Math.exp(-dt * 16);
    for (const link of this.links.values()) {
      if (!link.seen) continue;
      link.group.position.lerp(link.position, blend);
      link.group.quaternion.slerp(link.quaternion, blend);
    }
  }
}
