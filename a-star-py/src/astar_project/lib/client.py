import threading

from astar_project.lib import wire
from astar_project.lib.transport import LineWriter, connect_with_retry, read_lines


class NodeClient:
    def __init__(self, server_address, node_id, heartbeat_timeout, service_timeout):
        self.node_id = node_id
        self.sock = connect_with_retry(server_address)
        self.writer = LineWriter(self.sock)
        self._heartbeat_stop = threading.Event()
        self.send({
            "op": "register_node",
            "node_id": node_id,
            "heartbeat_timeout_ms": int(heartbeat_timeout * 1000),
            "service_timeout_ms": int(service_timeout * 1000),
        })
        interval = max(heartbeat_timeout * 2.0 / 3.0, 0.001)
        threading.Thread(
            target=self._send_heartbeats, args=(interval,), name="{}-heartbeat".format(node_id), daemon=True
        ).start()

    def _send_heartbeats(self, interval):
        while not self._heartbeat_stop.wait(interval):
            if not self.send({"op": "heartbeat", "node_id": self.node_id}):
                return

    def send(self, message):
        return self.writer.send_line(wire.encode(message))

    def messages(self):
        for line in read_lines(self.sock):
            try:
                message = wire.decode(line)
            except wire.WireError:
                continue
            if isinstance(message, dict):
                yield message

    def advertise_service(self, service, service_type):
        self.send({"op": "advertise_service", "service": service, "type": service_type})

    def advertise_topic(self, topic, topic_type):
        self.send({"op": "advertise", "topic": topic, "type": topic_type})

    def subscribe(self, topic, topic_type):
        self.send({"op": "subscribe", "topic": topic, "type": topic_type})

    def publish(self, topic, payload):
        self.send(publish_message(topic, payload))

    def close(self):
        self._heartbeat_stop.set()
        self.send({"op": "shutdown_node", "node_id": self.node_id})
        self.sock.close()


def publish_message(topic, payload):
    return {"op": "publish", "topic": topic, "msg": payload}


def service_response_message(service, call_id, outcome):
    return {
        "op": "service_response",
        "service": service,
        "id": call_id,
        "values": outcome.values,
        "result": outcome.result,
        "status": outcome.status,
    }
