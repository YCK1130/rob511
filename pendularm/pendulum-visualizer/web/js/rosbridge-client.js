// Browser-side counterpart to pendularm's Rust `NodeClient`
// (pendularm/src/nodes/client.rs). Speaks the identical op-based
// rosbridge JSON-lines protocol, just carried over a WebSocket (via the
// bridge process) instead of raw TCP.
//
// This file has no dependency on the rest of the app: it only knows the
// wire protocol, not the pendulum's domain shapes.

// The backend writes non-finite numbers as Python-style `NaN`/`Infinity`
// tokens (e.g. a simulation diverging at a huge timestep), which plain
// JSON.parse rejects. Retry with those bare tokens swapped for sentinel
// strings, then revive them as real numbers.
const NON_FINITE = { __NaN__: NaN, __Inf__: Infinity, __NegInf__: -Infinity };
function parseWithNonFinite(text) {
  try {
    return JSON.parse(text);
  } catch (error) {
    const quoted = text.replace(/("(?:[^"\\]|\\.)*")|-Infinity|Infinity|NaN/g, (match, str) =>
      str ? str : match === "NaN" ? '"__NaN__"' : match === "Infinity" ? '"__Inf__"' : '"__NegInf__"',
    );
    return JSON.parse(quoted, (_, value) => (typeof value === "string" && value in NON_FINITE ? NON_FINITE[value] : value));
  }
}

export class RosbridgeClient {
  /**
   * @param {string} url - e.g. "ws://127.0.0.1:8098/"
   * @param {string} nodeId
   * @param {(raw: object) => void} [onAnyMessage] - fires for every
   *   inbound message, before any call/subscription routing; used by the
   *   workflow visualizer to trace real traffic.
   */
  constructor(url, nodeId, onAnyMessage) {
    this.url = url;
    this.nodeId = nodeId;
    this.onAnyMessage = onAnyMessage || (() => {});
    this.ws = null;
    this.nextCallId = 1;
    this.pendingCalls = new Map(); // id -> {resolve, reject}
    this.subscriptions = new Map(); // topic -> Set<callback>
    this.advertisedTopics = new Set();
    this.heartbeatTimer = null;
    this.onStatusChange = () => {};
  }

  connect() {
    return new Promise((resolve, reject) => {
      const ws = new WebSocket(this.url);
      this.ws = ws;
      let settled = false;

      ws.onopen = () => {
        this._send({
          op: "register_node",
          node_id: this.nodeId,
          heartbeat_timeout_ms: 30000,
          service_timeout_ms: 5000,
        });
        this.heartbeatTimer = setInterval(() => {
          this._send({ op: "heartbeat", node_id: this.nodeId });
        }, 10000);
        settled = true;
        this.onStatusChange("connected");
        resolve();
      };

      ws.onmessage = (event) => {
        let msg;
        try {
          msg = parseWithNonFinite(event.data);
        } catch {
          return;
        }
        this.onAnyMessage(msg);
        this._route(msg);
      };

      ws.onclose = () => {
        this.onStatusChange("disconnected");
        if (this.heartbeatTimer) clearInterval(this.heartbeatTimer);
        for (const { reject: rej } of this.pendingCalls.values()) {
          rej(new Error("connection closed"));
        }
        this.pendingCalls.clear();
        if (!settled) reject(new Error("WebSocket closed before it opened"));
      };

      ws.onerror = () => {
        if (!settled) reject(new Error("WebSocket error"));
      };
    });
  }

  _route(msg) {
    if (msg.op === "service_response") {
      const pending = this.pendingCalls.get(String(msg.id));
      if (pending) {
        this.pendingCalls.delete(String(msg.id));
        pending.resolve(msg);
      }
      return;
    }
    if (msg.op === "publish") {
      const callbacks = this.subscriptions.get(msg.topic);
      if (callbacks) {
        for (const cb of callbacks) cb(msg.msg, msg);
      }
    }
  }

  _send(obj) {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(obj));
    }
  }

  /** @returns {Promise<{result: boolean, status: string, values: object}>} */
  callService(service, args) {
    const id = String(this.nextCallId++);
    const message = { op: "call_service", service, id, args: args || {} };
    return new Promise((resolve, reject) => {
      this.pendingCalls.set(id, { resolve, reject });
      this._send(message);
      this.onAnyMessage({ ...message, __direction: "outgoing" });
      setTimeout(() => {
        if (this.pendingCalls.has(id)) {
          this.pendingCalls.delete(id);
          reject(new Error(`service call to ${service} timed out`));
        }
      }, 8000);
    });
  }

  subscribe(topic, type, callback) {
    if (!this.subscriptions.has(topic)) {
      this.subscriptions.set(topic, new Set());
      this._send({ op: "subscribe", topic, type: type || "x" });
    }
    this.subscriptions.get(topic).add(callback);
  }

  /** Publishes on a topic, advertising it first if this connection hasn't yet. */
  publish(topic, type, msg) {
    if (!this.advertisedTopics.has(topic)) {
      this.advertisedTopics.add(topic);
      this._send({ op: "advertise", topic, type: type || "x" });
    }
    const message = { op: "publish", topic, msg };
    this._send(message);
    this.onAnyMessage({ ...message, __direction: "outgoing" });
  }
}
