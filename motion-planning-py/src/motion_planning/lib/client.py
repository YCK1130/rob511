import itertools
import queue
import threading
from dataclasses import dataclass

from motion_planning.lib import wire
from motion_planning.lib.errors import Rejected
from motion_planning.lib.transport import LineWriter, connect_with_retry, read_lines

HEARTBEAT_TIMEOUT = 3.0
SERVICE_TIMEOUT = 5.0
CALL_TIMEOUT = 2.0
DEMO_HEARTBEAT_TIMEOUT = 10.0
RECONNECT_DELAY = 1.0
CLOSED = object()


@dataclass
class Call:
    service: str
    call_id: object
    args: object


@dataclass
class Publish:
    topic: str
    msg: object


def inbound(message):
    op = wire.text(message.get("op"))
    service = wire.text(message.get("service"))
    topic = wire.text(message.get("topic"))
    if op == "call_service" and service is not None:
        return Call(service, message.get("id"), message.get("args", {}))
    if op == "publish" and topic is not None and "msg" in message:
        return Publish(topic, message["msg"])
    return None


class NodeClient:
    def __init__(self, server_address, node_id, heartbeat_timeout, service_timeout):
        self.node_id = node_id
        self.sock = connect_with_retry(server_address)
        self.writer = LineWriter(self.sock)
        self.inbox = queue.Queue()
        self.pending_calls = {}
        self.pending_lock = threading.Lock()
        self.call_ids = itertools.count(1)
        self.heartbeat_stop = threading.Event()
        self.send({
            "op": "register_node",
            "node_id": node_id,
            "heartbeat_timeout_ms": int(heartbeat_timeout * 1000),
            "service_timeout_ms": int(service_timeout * 1000),
        })
        threading.Thread(target=self._read_loop, name="{}-reader".format(node_id), daemon=True).start()
        interval = max(heartbeat_timeout * 2.0 / 3.0, 0.001)
        threading.Thread(
            target=self._send_heartbeats, args=(interval,), name="{}-heartbeat".format(node_id), daemon=True
        ).start()

    def _send_heartbeats(self, interval):
        while not self.heartbeat_stop.wait(interval):
            if not self.send({"op": "heartbeat", "node_id": self.node_id}):
                return

    def _read_loop(self):
        for line in read_lines(self.sock):
            try:
                message = wire.decode(line)
            except wire.WireError:
                continue
            if not isinstance(message, dict):
                continue
            if message.get("op") == "service_response" and self._deliver_response(message):
                continue
            self.inbox.put(message)
        with self.pending_lock:
            self.pending_calls.clear()
        self.inbox.put(CLOSED)

    def _deliver_response(self, message):
        call_id = wire.text(message.get("id"))
        with self.pending_lock:
            waiter = self.pending_calls.pop(call_id, None)
        if waiter is None:
            return False
        waiter.put(message)
        return True

    def messages(self):
        while True:
            message = self.inbox.get()
            if message is CLOSED:
                return
            yield message

    def receive(self, timeout):
        try:
            return self.inbox.get(timeout=max(timeout, 0.0))
        except queue.Empty:
            return None

    def send(self, message):
        return self.writer.send_line(wire.encode(message))

    def call_service(self, service, args, timeout=CALL_TIMEOUT):
        call_id = "{}:{}".format(self.node_id, next(self.call_ids))
        waiter = queue.Queue(maxsize=1)
        with self.pending_lock:
            self.pending_calls[call_id] = waiter
        self.send({"op": "call_service", "service": service, "id": call_id, "args": args})
        try:
            response = waiter.get(timeout=timeout)
        except queue.Empty:
            raise Rejected("{} did not respond".format(service)) from None
        finally:
            with self.pending_lock:
                self.pending_calls.pop(call_id, None)
        values = response.get("values", {})
        if response.get("result") is True:
            return values
        raise Rejected(wire.text(response.get("status")) or "service call failed")

    def advertise_service(self, service, service_type):
        self.send({"op": "advertise_service", "service": service, "type": service_type})

    def advertise_topic(self, topic, topic_type):
        self.send({"op": "advertise", "topic": topic, "type": topic_type})

    def subscribe(self, topic, topic_type):
        self.send({"op": "subscribe", "topic": topic, "type": topic_type})

    def publish(self, topic, payload):
        self.send(publish_message(topic, payload))

    def respond(self, service, call_id, outcome):
        for topic, payload in outcome.publishes:
            self.publish(topic, payload)
        self.send({
            "op": "service_response",
            "service": service,
            "id": call_id,
            "values": outcome.values,
            "result": outcome.result,
            "status": outcome.status,
        })

    def close(self):
        self.heartbeat_stop.set()
        self.send({"op": "shutdown_node", "node_id": self.node_id})
        self.sock.close()


def publish_message(topic, payload):
    return {"op": "publish", "topic": topic, "msg": payload}
