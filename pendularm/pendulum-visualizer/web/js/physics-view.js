import { jointPositions } from "./ik-methods.js";

const LINK_COLOR = "#7dd3fc";
const JOINT_COLOR = "#e2e8f0";
const BASE_COLOR = "#94a3b8";
const GHOST_COLORS = ["#f472b6", "#facc15"];

/** Renders the arm on a <canvas> and turns clicks into world (x, y) meters. */
export class PhysicsView {
  constructor(canvas, { pixelsPerMeter = 120 } = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.pixelsPerMeter = pixelsPerMeter;
    this.originX = canvas.width / 2;
    this.originY = canvas.height / 2;
    this.lengths = [1, 1];
    this.position = [0, 0];
    this.ghosts = []; // [{label, color, positions}]
    this.marker = null; // {x, y, kind: "target" | "force"}
    this.target = null; // persistent {x, y}: the end-effector goal being pursued
    this.onClick = () => {};

    canvas.addEventListener("click", (event) => {
      const rect = canvas.getBoundingClientRect();
      const px = event.clientX - rect.left;
      const py = event.clientY - rect.top;
      const world = this.toWorld(px, py);
      this.onClick(world.x, world.y, event);
    });
  }

  toWorld(px, py) {
    return { x: (px - this.originX) / this.pixelsPerMeter, y: -(py - this.originY) / this.pixelsPerMeter };
  }

  toPixel(x, y) {
    return { x: this.originX + x * this.pixelsPerMeter, y: this.originY - y * this.pixelsPerMeter };
  }

  /** Also rescales so the full reach circle fits the canvas. */
  setLengths(lengths) {
    this.lengths = lengths;
    const reach = lengths.reduce((a, b) => a + b, 0);
    this.pixelsPerMeter = (Math.min(this.canvas.width, this.canvas.height) * 0.45) / reach;
    this.draw();
  }

  setTarget(target) {
    this.target = target;
    this.draw();
  }

  setPosition(position) {
    this.position = position;
    this.draw();
  }

  setGhosts(ghosts) {
    this.ghosts = ghosts;
    this.draw();
  }

  flashMarker(x, y, kind) {
    this.marker = { x, y, kind, at: performance.now() };
    this.draw();
  }

  draw() {
    const { ctx, canvas } = this;
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    this._drawGround(ctx);
    this._drawReachEnvelope(ctx);

    for (const ghost of this.ghosts) {
      this._drawChain(ctx, jointPositions(this.lengths, ghost.positions), ghost.color, 0.55, true);
    }
    this._drawChain(ctx, jointPositions(this.lengths, this.position), LINK_COLOR, 1, false);

    if (this.target) {
      this._drawTarget(ctx, this.target);
    }
    if (this.marker) {
      this._drawMarker(ctx, this.marker);
    }
  }

  _drawGround(ctx) {
    ctx.strokeStyle = "#334155";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, this.originY);
    ctx.lineTo(this.canvas.width, this.originY);
    ctx.stroke();
  }

  _drawReachEnvelope(ctx) {
    const maxReach = this.lengths.reduce((a, b) => a + b, 0);
    const p = this.toPixel(0, 0);
    ctx.strokeStyle = "rgba(148, 163, 184, 0.25)";
    ctx.setLineDash([4, 6]);
    ctx.beginPath();
    ctx.arc(p.x, p.y, maxReach * this.pixelsPerMeter, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  _drawChain(ctx, points, color, alpha, dashed) {
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = color;
    ctx.lineWidth = 6;
    ctx.lineCap = "round";
    if (dashed) ctx.setLineDash([8, 6]);
    ctx.beginPath();
    for (let i = 0; i < points.length; i++) {
      const p = this.toPixel(points[i].x, points[i].y);
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);

    for (let i = 0; i < points.length; i++) {
      const p = this.toPixel(points[i].x, points[i].y);
      ctx.beginPath();
      ctx.fillStyle = i === 0 ? BASE_COLOR : JOINT_COLOR;
      ctx.arc(p.x, p.y, i === 0 ? 8 : 6, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.globalAlpha = 1;
  }

  _drawTarget(ctx, target) {
    const p = this.toPixel(target.x, target.y);
    ctx.strokeStyle = "#34d399";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(p.x, p.y, 9, 0, Math.PI * 2);
    ctx.moveTo(p.x - 14, p.y);
    ctx.lineTo(p.x + 14, p.y);
    ctx.moveTo(p.x, p.y - 14);
    ctx.lineTo(p.x, p.y + 14);
    ctx.stroke();
    if (target.phi !== undefined && target.phi !== null) {
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.lineTo(p.x + 22 * Math.cos(target.phi), p.y - 22 * Math.sin(target.phi));
      ctx.stroke();
    }
  }

  _drawMarker(ctx, marker) {
    const age = performance.now() - marker.at;
    if (age > 1400) return;
    const p = this.toPixel(marker.x, marker.y);
    const fade = 1 - age / 1400;
    ctx.globalAlpha = Math.max(0, fade);
    ctx.strokeStyle = marker.kind === "force" ? "#fb7185" : "#34d399";
    ctx.lineWidth = 2;
    const r = 10 + (1 - fade) * 14;
    ctx.beginPath();
    ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(p.x - r, p.y);
    ctx.lineTo(p.x + r, p.y);
    ctx.moveTo(p.x, p.y - r);
    ctx.lineTo(p.x, p.y + r);
    ctx.stroke();
    ctx.globalAlpha = 1;
    requestAnimationFrame(() => this.draw());
  }
}

export { GHOST_COLORS };
