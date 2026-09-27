// The service-pipeline diagram: a fixed node graph mirroring the real
// pendularm architecture (see pendularm/src/bin/arm_sim_node.rs and the
// *_service.rs adapters), animated from real WebSocket traffic tagged by
// main.js. Clicking a node shows its documented input/output contract
// plus the most recent *real* payload observed for it.

const GLOW_MS = 480;
const HOP_MS = 190;

/** center x/y, half-width/height, label, longer description, and the
 * documented (static) input/output contract shown in the detail panel. */
export const NODES = {
  ui: { x: 190, y: 28, w: 160, h: 40, label: "Browser UI", desc: "Sliders, canvas clicks, and the IK-method dropdown originate here; joint_states/feedback/status updates redraw here.", input: "User gesture: slider drag, canvas click, or dropdown change.", output: "A rosbridge op: call_service, publish, or subscribe -- sent over the WebSocket." },
  bridge: { x: 190, y: 104, w: 200, h: 40, label: "WS ↔ TCP Bridge", desc: "pendulum-visualizer/bridge: a standalone Rust process forwarding WebSocket text frames to/from a real TCP rosbridge connection, verbatim, line-for-line.", input: "One WS text frame (one JSON line) from the browser.", output: "The identical line, written to the TCP socket to rosbridge_server -- and vice versa for replies." },
  broker: { x: 190, y: 180, w: 200, h: 40, label: "rosbridge Broker", desc: "pendularm/src/broker.rs -- the real Project 1/2 TCP pub/sub + service router. Completely unaware this call came from a browser.", input: "{op, ...} -- register_node, subscribe, advertise, call_service, or publish.", output: "Forwards call_service to whichever node advertised that service; fans out publish to every subscriber." },
  armsim: { x: 190, y: 256, w: 200, h: 40, label: "arm_sim Node", desc: "pendularm/src/bin/arm_sim_node.rs -- the one real Rust process owning the arm. Dispatches each call_service by name to the module below.", input: "{op:\"call_service\", service, args, id}", output: "Routes to the matching *_service.rs handler; on reply, {op:\"service_response\", values, result, status, id}." },

  arm_control: { x: 45, y: 340, w: 90, h: 46, label: "Arm Control", desc: "arm_service.rs: /arm_sim/set_params, set_integrator, pause, reset.", input: "e.g. {\"gravity\":9.81} (all fields independently optional)", output: "{values:{gravity,masses,lengths}, result, status} -- echoes current state even when rejected." },
  pid: { x: 143, y: 340, w: 90, h: 46, label: "PID Controller", desc: "arm_service.rs: /pid_controller/enable, set_gains, plus the visualizer-only /arm_sim/set_effort_limit (per-joint motor torque saturation).", input: "e.g. {\"kp\":[80,0]} or {\"max_effort\":[20,null]} (per-joint arrays)", output: "{values:{enabled} / {kp,ki,kd} / {max_effort}, result, status}" },
  ik_solve: { x: 241, y: 340, w: 90, h: 46, label: "IK Solve", desc: "ik_service.rs -> ik.rs: closed-form 2-link Law-of-Cosines / 3-link wrist-decoupled solve. Pure function, no state mutation.", input: "{x, y, phi?}", output: "{values:{positions:[q1,q2,...]}, result, status}" },
  apply_force: { x: 339, y: 340, w: 90, h: 46, label: "Apply Force", desc: "Visualizer-only extension (not in the Project 2 spec): converts a Cartesian click-force into a joint-velocity kick via M(q)^-1 J(q)^T F.", input: "{fx, fy}", output: "{values:{velocity:[...]}, result, status}" },
  ik_action: { x: 92, y: 424, w: 100, h: 46, label: "IK Action", desc: "ik_action_service.rs -> ik_action.rs: send_goal/cancel_goal state machine. Also ticked every physics step to publish feedback/result.", input: "{x, y, phi?, epsilon?, success_hold?} or {goal_id?}", output: "{values:{goal_id}, result, status}, plus later /ik_action/feedback + /result publishes" },
  ik_trial: { x: 194, y: 424, w: 100, h: 46, label: "IK Trial", desc: "ik_trial_service.rs -> ik_trial.rs: samples reachable targets and drives them exclusively through IK Action's own API.", input: "{duration?, epsilon?, success_hold?} / {} for skip,stop", output: "{values:{}, result, status}, plus periodic /ik_trial/status publishes" },
  joint_traj: { x: 296, y: 424, w: 100, h: 46, label: "/joint_trajectory", desc: "arm_service.rs::apply_joint_trajectory -- a topic, not a service. Client-side IK methods publish here directly to move the arm, bypassing IK Solve/Action entirely.", input: "{points:[{positions:[...], velocities:[...]}]} -- only the final point is used", output: "No response (topics have none); immediately becomes the arm's held setpoint." },

  arm_state: { x: 190, y: 508, w: 200, h: 40, label: "Arm Physics State", desc: "pendularm::pendularm::arm::Arm -- position, velocity, effort, setpoint, PID/integrator state. The single source of truth every handler above reads or mutates.", input: "A mutation from one of the six handlers above.", output: "The next /joint_states tick reflects it within one physics step (default 60 Hz)." },

  joint_states_pub: { x: 92, y: 592, w: 100, h: 46, label: "/joint_states", desc: "Published every physics tick, paused or not, per the Project 2 contract.", input: "(internal: Arm's position/velocity/effort)", output: "{header, name, position, velocity, effort}" },
  ik_action_pub: { x: 194, y: 592, w: 100, h: 46, label: "/ik_action/*", desc: "feedback every tick while a goal is active; result exactly once per conclusion (reached or preempted).", input: "(internal: IkAction::tick output)", output: "feedback: {goal_id, target, positions, distance_remaining, elapsed}\nresult: {goal_id, outcome, target, final_distance}" },
  ik_trial_pub: { x: 296, y: 592, w: 100, h: 46, label: "/ik_trial/status", desc: "Published every physics tick, reflecting the trial harness's current bookkeeping.", input: "(internal: IkTrial::status)", output: "{running, elapsed, duration, targets_reached, target, error, desired_positions, action_status}" },
};

// Only the "forward" structure is drawn as static lines. The return trip
// (publisher -> bridge -> ui) is real and animated by `travel()`, which
// reads node coordinates directly and needs no matching static edge --
// drawing one here would mean a single line spanning nearly the full
// height of the diagram, which visually (and, worse, interactively:
// SVG hit-testing follows paint order) cuts across every node in between.
export const EDGES = [
  ["ui", "bridge"], ["bridge", "broker"], ["broker", "armsim"],
  ["armsim", "arm_control"], ["armsim", "pid"], ["armsim", "ik_solve"], ["armsim", "apply_force"],
  ["armsim", "ik_action"], ["armsim", "ik_trial"], ["broker", "joint_traj"],
  ["arm_control", "arm_state"], ["pid", "arm_state"], ["apply_force", "arm_state"],
  ["ik_action", "arm_state"], ["ik_trial", "arm_state"], ["joint_traj", "arm_state"],
  ["arm_state", "joint_states_pub"], ["arm_state", "ik_action_pub"], ["arm_state", "ik_trial_pub"],
];

const VIEW_W = 380;
const VIEW_H = 656;

export class WorkflowDiagram {
  constructor(svgEl, detailPanelEl) {
    this.svg = svgEl;
    this.panel = detailPanelEl;
    this.lastIO = {}; // nodeId -> {input, output, at, count}
    this.selected = null;
    this.nodeEls = {};
    this._render();
  }

  _render() {
    this.svg.setAttribute("viewBox", `0 0 ${VIEW_W} ${VIEW_H}`);
    this.svg.innerHTML = "";

    const edgeLayer = document.createElementNS("http://www.w3.org/2000/svg", "g");
    edgeLayer.setAttribute("class", "edges");
    for (const [fromId, toId] of EDGES) {
      const a = NODES[fromId];
      const b = NODES[toId];
      const line = document.createElementNS("http://www.w3.org/2000/svg", "line");
      line.setAttribute("x1", a.x);
      line.setAttribute("y1", a.y + a.h / 2);
      line.setAttribute("x2", b.x);
      line.setAttribute("y2", b.y - b.h / 2);
      line.setAttribute("class", "edge");
      edgeLayer.appendChild(line);
    }
    this.svg.appendChild(edgeLayer);

    const nodeLayer = document.createElementNS("http://www.w3.org/2000/svg", "g");
    nodeLayer.setAttribute("class", "nodes");
    for (const [id, node] of Object.entries(NODES)) {
      const g = document.createElementNS("http://www.w3.org/2000/svg", "g");
      g.setAttribute("class", "node");
      g.setAttribute("data-node-id", id);
      g.setAttribute("transform", `translate(${node.x - node.w / 2}, ${node.y - node.h / 2})`);
      g.setAttribute("tabindex", "0");
      g.setAttribute("role", "button");
      g.style.cursor = "pointer";

      const rect = document.createElementNS("http://www.w3.org/2000/svg", "rect");
      rect.setAttribute("width", node.w);
      rect.setAttribute("height", node.h);
      rect.setAttribute("rx", 8);
      rect.setAttribute("class", "node-rect");
      g.appendChild(rect);

      const text = document.createElementNS("http://www.w3.org/2000/svg", "text");
      text.setAttribute("x", node.w / 2);
      text.setAttribute("y", node.h / 2);
      text.setAttribute("class", "node-label");
      text.textContent = node.label;
      g.appendChild(text);

      g.addEventListener("click", () => this.select(id));
      g.addEventListener("keydown", (e) => {
        if (e.key === "Enter" || e.key === " ") this.select(id);
      });

      nodeLayer.appendChild(g);
      this.nodeEls[id] = g;
    }
    this.svg.appendChild(nodeLayer);

    this.dot = document.createElementNS("http://www.w3.org/2000/svg", "circle");
    this.dot.setAttribute("r", 5);
    this.dot.setAttribute("class", "travel-dot");
    this.dot.style.opacity = "0";
    this.svg.appendChild(this.dot);
  }

  select(nodeId) {
    this.selected = nodeId;
    for (const [id, el] of Object.entries(this.nodeEls)) {
      el.classList.toggle("selected", id === nodeId);
    }
    this._renderPanel();
  }

  recordIO(nodeId, { input, output } = {}) {
    const previous = this.lastIO[nodeId];
    this.lastIO[nodeId] = {
      input: input !== undefined ? input : previous?.input,
      output: output !== undefined ? output : previous?.output,
      at: new Date(),
      count: (previous?.count || 0) + 1,
    };
    if (this.selected === nodeId) this._renderPanel();
  }

  _renderPanel() {
    if (!this.selected) {
      this.panel.innerHTML = `<p class="hint">Click any node above to see its documented input/output contract and the most recent real payload it handled.</p>`;
      return;
    }
    const node = NODES[this.selected];
    const io = this.lastIO[this.selected];
    const successors = EDGES.filter(([from]) => from === this.selected).map(([, to]) => NODES[to].label);
    const fmt = (v) => (v === undefined || v === null ? "<em>none observed yet</em>" : `<pre>${escapeHtml(typeof v === "string" ? v : JSON.stringify(v, null, 2))}</pre>`);

    this.panel.innerHTML = `
      <h3>${node.label}</h3>
      <p class="node-desc">${node.desc}</p>
      <p class="sends-to"><strong>Sends to:</strong> ${successors.length ? successors.join(", ") : "(loops back to Browser UI)"}</p>
      <div class="io-block">
        <h4>Documented contract</h4>
        <div class="io-row"><span>Input</span>${fmt(node.input)}</div>
        <div class="io-row"><span>Output</span>${fmt(node.output)}</div>
      </div>
      <div class="io-block">
        <h4>Most recent real traffic ${io ? `<span class="ts">(${io.count}× seen, last ${relativeTime(io.at)})</span>` : ""}</h4>
        <div class="io-row"><span>Input</span>${fmt(io?.input)}</div>
        <div class="io-row"><span>Output</span>${fmt(io?.output)}</div>
      </div>
    `;
  }

  glow(nodeId) {
    const el = this.nodeEls[nodeId];
    if (!el) return;
    el.classList.remove("glow");
    // eslint-disable-next-line no-unused-expressions -- restart the CSS animation
    el.offsetWidth;
    el.classList.add("glow");
    setTimeout(() => el.classList.remove("glow"), GLOW_MS);
  }

  /** Animates a dot traveling from node `fromId` to node `toId`. */
  moveDot(fromId, toId) {
    const a = NODES[fromId];
    const b = NODES[toId];
    if (!a || !b) return Promise.resolve();
    return new Promise((resolve) => {
      const start = performance.now();
      this.dot.style.opacity = "1";
      const step = (now) => {
        const t = Math.min(1, (now - start) / HOP_MS);
        this.dot.setAttribute("cx", a.x + (b.x - a.x) * t);
        this.dot.setAttribute("cy", a.y + (b.y - a.y) * t);
        if (t < 1) {
          requestAnimationFrame(step);
        } else {
          this.dot.style.opacity = "0";
          resolve();
        }
      };
      requestAnimationFrame(step);
    });
  }

  /** Lights up each node in `path` in order, with a dot traveling between hops. */
  async travel(path) {
    if (!path.length) return;
    this.glow(path[0]);
    for (let i = 0; i < path.length - 1; i++) {
      await this.moveDot(path[i], path[i + 1]);
      this.glow(path[i + 1]);
    }
  }
}

function escapeHtml(s) {
  return s.replace(/[&<>]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" }[c]));
}

function relativeTime(date) {
  const seconds = Math.max(0, (Date.now() - date.getTime()) / 1000);
  if (seconds < 1.5) return "just now";
  if (seconds < 60) return `${seconds.toFixed(1)}s ago`;
  return `${Math.floor(seconds / 60)}m ago`;
}
