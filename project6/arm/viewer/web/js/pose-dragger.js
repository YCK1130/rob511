import * as THREE from "three";

const RADIANS_PER_PIXEL = 0.01;
const PRISMATIC_PROBE = 0.05;
const TANGENT_PROBE = 0.01;
const MIN_PIXELS_PER_RADIAN = 40;

export class PoseDragger {
  constructor({ canvas, camera, controls, robot, endEffectors, positionOf, onDrag, onReach, onEnd, onHover }) {
    this.canvas = canvas;
    this.camera = camera;
    this.controls = controls;
    this.robot = robot;
    this.positionOf = positionOf;
    this.onDrag = onDrag;
    this.onReach = onReach;
    this.onEnd = onEnd;
    this.onHover = onHover;
    this.endEffectors = endEffectors;
    this.raycaster = new THREE.Raycaster();
    this.drag = null;
    canvas.addEventListener("pointerdown", (event) => this.down(event), { capture: true });
    canvas.addEventListener("pointermove", (event) => this.move(event));
    canvas.addEventListener("pointerup", (event) => this.up(event));
    canvas.addEventListener("pointercancel", (event) => this.up(event));
  }

  ray(event) {
    const rect = this.canvas.getBoundingClientRect();
    const ndc = new THREE.Vector2(((event.clientX - rect.left) / rect.width) * 2 - 1, -((event.clientY - rect.top) / rect.height) * 2 + 1);
    this.raycaster.setFromCamera(ndc, this.camera);
    return this.raycaster.ray;
  }

  screenPoint(world) {
    const rect = this.canvas.getBoundingClientRect();
    const ndc = world.clone().project(this.camera);
    return new THREE.Vector2(((ndc.x + 1) / 2) * rect.width, ((1 - ndc.y) / 2) * rect.height);
  }

  target(event) {
    const ray = this.ray(event);
    const picked = this.robot.pick(this.raycaster);
    if (!picked) return { ray, picked: null, effector: null };
    return { ray, picked, effector: event.shiftKey ? null : this.robot.ownerOf(picked.link, this.endEffectors) };
  }

  down(event) {
    if (event.button !== 0) return;
    const { ray, picked, effector } = this.target(event);
    if (!picked) return;
    if (effector) {
      const chain = this.robot.chainTo(effector);
      const start = this.robot.toWorld(this.robot.forward(chain, this.positionOf));
      const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(this.camera.getWorldDirection(new THREE.Vector3()), start);
      const grabbed = ray.intersectPlane(plane, new THREE.Vector3()) || start.clone();
      this.drag = { mode: "reach", effector, chain, plane, offset: start.clone().sub(grabbed) };
    } else if (event.shiftKey) {
      const { joint } = picked;
      const frame = this.robot.jointFrame(joint);
      this.drag = {
        mode: "joint",
        joint,
        value: this.positionOf(joint.name),
        last: new THREE.Vector2(event.clientX, event.clientY),
        arm: picked.point.clone().sub(frame.pivot),
      };
    } else {
      return;
    }
    this.controls.enabled = false;
    this.canvas.setPointerCapture(event.pointerId);
    this.canvas.style.cursor = "grabbing";
    event.preventDefault();
    event.stopImmediatePropagation();
  }

  reach(event) {
    const hit = this.ray(event).intersectPlane(this.drag.plane, new THREE.Vector3());
    if (!hit) return;
    const world = hit.add(this.drag.offset);
    this.onReach(this.drag.effector, this.drag.chain, this.robot.toRobotFrame(world), world);
  }

  move(event) {
    if (!this.drag) {
      if (event.buttons !== 0) return;
      const { picked, effector } = this.target(event);
      const draggable = picked && (effector || event.shiftKey);
      this.canvas.style.cursor = draggable ? "grab" : "";
      this.onHover(draggable ? (effector ? { effector } : { joint: picked.joint }) : null);
      return;
    }
    if (this.drag.mode === "reach") return this.reach(event);
    const { joint } = this.drag;
    const frame = this.robot.jointFrame(joint);
    const mouse = new THREE.Vector2(event.clientX, event.clientY);
    const delta = mouse.clone().sub(this.drag.last);
    let change = 0;
    if (joint.kind === "prismatic") {
      const along = this.screenPoint(frame.pivot.clone().addScaledVector(frame.axis, PRISMATIC_PROBE)).sub(this.screenPoint(frame.pivot));
      if (along.lengthSq() > 1) change = (delta.dot(along) / along.lengthSq()) * PRISMATIC_PROBE;
    } else {
      const grip = frame.pivot.clone().add(this.drag.arm);
      const tangent = new THREE.Vector3().crossVectors(frame.axis, this.drag.arm);
      const along = this.screenPoint(grip.clone().addScaledVector(tangent, TANGENT_PROBE)).sub(this.screenPoint(grip)).divideScalar(TANGENT_PROBE);
      const axisOnScreen = this.screenPoint(frame.pivot.clone().addScaledVector(frame.axis, PRISMATIC_PROBE)).sub(this.screenPoint(frame.pivot));
      if (along.length() >= MIN_PIXELS_PER_RADIAN) change = delta.dot(along) / along.lengthSq();
      else if (axisOnScreen.length() > 2) {
        axisOnScreen.normalize();
        change = (axisOnScreen.y * delta.x - axisOnScreen.x * delta.y) * RADIANS_PER_PIXEL;
      } else change = delta.x * RADIANS_PER_PIXEL;
      this.drag.arm.applyAxisAngle(frame.axis, change);
    }
    this.drag.last = mouse;
    this.drag.value = THREE.MathUtils.clamp(this.drag.value + change, joint.lower, joint.upper);
    this.onDrag(joint, this.drag.value);
  }

  up(event) {
    if (!this.drag) return;
    this.drag = null;
    this.onEnd();
    this.controls.enabled = true;
    if (this.canvas.hasPointerCapture(event.pointerId)) this.canvas.releasePointerCapture(event.pointerId);
    this.canvas.style.cursor = "";
  }
}
