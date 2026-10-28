import itertools
import queue
import threading

from astar_project.lib import wire
from astar_project.lib.broker import new_waiter
from astar_project.lib.transport import LineWriter, read_lines, tune

FORWARDED_CALL_TIMEOUT = 0.8
DEFAULT_SERVICE_TIMEOUT_MS = 5000.0
U64_MAX = 2 ** 64 - 1


def serve(listener, broker):
    broker.start_heartbeat_monitor()
    client_ids = itertools.count(1)
    while True:
        try:
            sock, _ = listener.accept()
        except OSError:
            if listener.fileno() < 0:
                return
            continue
        session = ClientSession(next(client_ids), tune(sock), broker)
        threading.Thread(target=session.run, name="client-{}".format(session.client_id), daemon=True).start()


class ClientSession:
    def __init__(self, client_id, sock, broker):
        self.client_id = client_id
        self.sock = sock
        self.broker = broker
        self.writer = LineWriter(sock)
        self.handlers = {
            "register_node": self.on_register_node,
            "heartbeat": self.on_heartbeat,
            "shutdown_node": self.on_shutdown_node,
            "advertise": self.on_advertise,
            "unadvertise": self.on_unadvertise,
            "advertise_service": self.on_advertise_service,
            "unadvertise_service": self.on_unadvertise_service,
            "service_response": self.on_service_response,
            "subscribe": self.on_subscribe,
            "unsubscribe": self.on_unsubscribe,
            "publish": self.on_publish,
            "call_service": self.on_call_service,
        }

    def run(self):
        for line in read_lines(self.sock):
            if wire.is_blank(line):
                continue
            try:
                message = wire.decode(line)
            except wire.WireError as error:
                self.send_status("error", str(error), None)
                continue
            if not isinstance(message, dict):
                message = {}
            if self.dispatch(message) == "closed":
                if not self.broker.references(self.client_id):
                    self.sock.close()
                return
        self.broker.unsubscribe_all(self.client_id)
        self.sock.close()

    def dispatch(self, message):
        op = wire.text(message.get("op")) or ""
        handler = self.handlers.get(op)
        if handler is None:
            self.send_status("error", "unknown op '{}'".format(op), message.get("id"))
            return None
        return handler(message)

    def send_status(self, level, text, status_id):
        self.writer.send_line(wire.encode({"op": "status", "level": level, "msg": text, "id": status_id}))

    def on_register_node(self, message):
        node_id = wire.text(message.get("node_id")) or ""
        timeout_ms = wire.number(message.get("heartbeat_timeout_ms")) or 0.0
        service_timeout_ms = wire.number(message.get("service_timeout_ms"))
        if service_timeout_ms is None:
            service_timeout_ms = DEFAULT_SERVICE_TIMEOUT_MS
        if timeout_ms > 0:
            error = self.broker.register_node(
                self.client_id, node_id, _whole_millis(timeout_ms), _whole_millis(service_timeout_ms), self.writer)
        else:
            error = "heartbeat_timeout_ms must be positive"
        if error is None:
            self.send_status("info", "registered node {}".format(node_id), message.get("id"))
        else:
            self.send_status("error", error, message.get("id"))

    def on_heartbeat(self, message):
        node_id = wire.text(message.get("node_id")) or ""
        if not self.broker.heartbeat(self.client_id, node_id):
            self.send_status("error", "invalid node heartbeat", message.get("id"))

    def on_shutdown_node(self, message):
        node_id = wire.text(message.get("node_id")) or ""
        if self.broker.heartbeat(self.client_id, node_id):
            self.broker.disconnect_client(self.client_id, "node_shutdown")
        return "closed"

    def on_advertise(self, message):
        topic = wire.text(message.get("topic"))
        if topic is not None:
            self.broker.advertise_topic(topic, self.client_id)

    def on_unadvertise(self, message):
        topic = wire.text(message.get("topic"))
        if topic is not None:
            self.broker.unadvertise_topic(topic, self.client_id)

    def on_advertise_service(self, message):
        service = wire.text(message.get("service"))
        if service is not None:
            self.broker.advertise_service(service, self.client_id, self.writer)
            self.send_status("info", "advertising service {}".format(service), message.get("id"))

    def on_unadvertise_service(self, message):
        service = wire.text(message.get("service"))
        if service is not None:
            self.broker.unadvertise_service(service, self.client_id)

    def on_service_response(self, message):
        correlation_id = _correlation_id(message.get("id"))
        if correlation_id is not None:
            self.broker.touch_node(self.client_id)
            self.broker.deliver_service_response(correlation_id, self.client_id, message)

    def on_subscribe(self, message):
        topic = wire.text(message.get("topic"))
        if topic is not None:
            self.broker.subscribe(topic, self.client_id, self.writer)
            self.send_status("info", "subscribed to {}".format(topic), message.get("id"))

    def on_unsubscribe(self, message):
        topic = wire.text(message.get("topic"))
        if topic is not None:
            self.broker.unsubscribe(topic, self.client_id)

    def on_publish(self, message):
        topic = wire.text(message.get("topic"))
        if topic is None or "msg" not in message:
            return
        if not self.broker.is_advertised(topic, self.client_id):
            self.send_status(
                "error",
                "cannot publish to '{}': this connection has not advertised it".format(topic),
                message.get("id"))
            return
        self.broker.publish(topic, message["msg"])

    def on_call_service(self, message):
        service = wire.text(message.get("service")) or ""
        call_id = message.get("id")
        args = message.get("args", {})
        provider = self.broker.find_provider(service)
        if provider is None:
            self.writer.send_line(wire.encode({
                "op": "service_response",
                "service": service,
                "id": call_id,
                "values": {},
                "result": False,
                "status": "unknown service '{}'".format(service),
            }))
            return
        timeout = provider.service_timeout if provider.service_timeout is not None else FORWARDED_CALL_TIMEOUT
        threading.Thread(
            target=forward_service_call,
            args=(self.broker, self.writer, service, call_id, args, provider, timeout),
            name="forward-{}".format(service),
            daemon=True,
        ).start()


def forward_service_call(broker, caller_writer, service, call_id, args, provider, timeout):
    waiter = new_waiter()
    correlation_id = broker.begin_pending_call(provider.client_id, waiter)
    provider.writer.send_line(wire.encode({
        "op": "call_service",
        "service": service,
        "id": str(correlation_id),
        "args": args,
    }))
    try:
        reply = waiter.get(timeout=timeout)
    except queue.Empty:
        broker.cancel_pending_call(correlation_id)
        reply = {"values": {}, "result": False, "status": "service call timed out"}
    caller_writer.send_line(wire.encode({
        "op": "service_response",
        "service": service,
        "id": call_id,
        "values": reply.get("values", {}),
        "result": reply.get("result", False),
        "status": reply.get("status", ""),
    }))


def _whole_millis(milliseconds):
    if milliseconds != milliseconds or milliseconds <= 0:
        return 0.0
    return int(min(milliseconds, 1e15)) / 1000.0


def _correlation_id(value):
    text = wire.text(value)
    if text is None:
        return None
    digits = text[1:] if text.startswith("+") else text
    if not digits or not digits.isascii() or not digits.isdigit():
        return None
    number = int(digits)
    return number if number <= U64_MAX else None
