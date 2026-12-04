export class RosbridgeClient {
  constructor(url, nodeId) {
    this.url = url;
    this.nodeId = nodeId;
    this.ws = null;
    this.nextCallId = 1;
    this.pendingCalls = new Map();
    this.subscriptions = new Map();
    this.advertisedTopics = new Set();
    this.heartbeatTimer = null;
    this.onStatusChange = () => {};
  }

  connect() {
    return new Promise((resolve, reject) => {
      const ws = new WebSocket(this.url);
      this.ws = ws;
      let opened = false;
      ws.onopen = () => {
        opened = true;
        this._send({ op: "register_node", node_id: this.nodeId, heartbeat_timeout_ms: 30000, service_timeout_ms: 5000 });
        this.heartbeatTimer = setInterval(() => this._send({ op: "heartbeat", node_id: this.nodeId }), 10000);
        for (const topic of this.subscriptions.keys()) this._send({ op: "subscribe", topic, type: "x" });
        this.advertisedTopics.clear();
        this.onStatusChange("connected");
        resolve();
      };
      ws.onmessage = (event) => {
        let message;
        try {
          message = JSON.parse(event.data);
        } catch {
          return;
        }
        this._route(message);
      };
      ws.onclose = () => {
        clearInterval(this.heartbeatTimer);
        for (const { reject: fail } of this.pendingCalls.values()) fail(new Error("connection closed"));
        this.pendingCalls.clear();
        this.onStatusChange("disconnected");
        if (!opened) reject(new Error("WebSocket closed before it opened"));
      };
    });
  }

  _route(message) {
    if (message.op === "service_response") {
      const pending = this.pendingCalls.get(String(message.id));
      if (pending) {
        this.pendingCalls.delete(String(message.id));
        pending.resolve(message);
      }
    } else if (message.op === "publish") {
      for (const callback of this.subscriptions.get(message.topic) || []) callback(message.msg);
    }
  }

  _send(message) {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify(message));
  }

  callService(service, args, timeoutMs = 8000) {
    const id = `${this.nodeId}:${this.nextCallId++}`;
    return new Promise((resolve, reject) => {
      this.pendingCalls.set(id, { resolve, reject });
      this._send({ op: "call_service", service, id, args: args || {} });
      setTimeout(() => {
        if (this.pendingCalls.delete(id)) reject(new Error(`${service} timed out`));
      }, timeoutMs);
    });
  }

  async call(service, args, timeoutMs) {
    const response = await this.callService(service, args, timeoutMs);
    if (!response.result) throw new Error(`${service}: ${response.status || "rejected"}`);
    return response.values || {};
  }

  publish(topic, type, msg) {
    if (!this.advertisedTopics.has(topic)) {
      this.advertisedTopics.add(topic);
      this._send({ op: "advertise", topic, type });
    }
    this._send({ op: "publish", topic, msg });
  }

  subscribe(topic, callback) {
    if (!this.subscriptions.has(topic)) {
      this.subscriptions.set(topic, new Set());
      this._send({ op: "subscribe", topic, type: "x" });
    }
    this.subscriptions.get(topic).add(callback);
  }
}
