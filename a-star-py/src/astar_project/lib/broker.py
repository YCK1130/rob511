import queue
import threading
import time

from astar_project.lib import wire

HEARTBEAT_CHECK_PERIOD = 0.05


class NodeLease:
    def __init__(self, node_id, heartbeat_timeout, service_timeout, writer):
        self.node_id = node_id
        self.heartbeat_timeout = heartbeat_timeout
        self.service_timeout = service_timeout
        self.last_seen = time.monotonic()
        self.writer = writer

    def __repr__(self):
        return "NodeLease({!r}, heartbeat_timeout={}, service_timeout={})".format(
            self.node_id, self.heartbeat_timeout, self.service_timeout)


class Provider:
    def __init__(self, client_id, writer, service_timeout):
        self.client_id = client_id
        self.writer = writer
        self.service_timeout = service_timeout


class Broker:
    def __init__(self):
        self._lock = threading.Lock()
        self.subscribers = {}
        self.advertised_topics = set()
        self.service_providers = {}
        self.pending_calls = {}
        self.next_call_id = 1
        self.nodes = {}

    def start_heartbeat_monitor(self):
        thread = threading.Thread(target=self._monitor_heartbeats, name="heartbeat-monitor", daemon=True)
        thread.start()

    def _monitor_heartbeats(self):
        while True:
            time.sleep(HEARTBEAT_CHECK_PERIOD)
            self.expire_nodes()

    def register_node(self, client_id, node_id, heartbeat_timeout, service_timeout, writer):
        if not node_id or heartbeat_timeout <= 0 or service_timeout <= 0:
            return "node_id, heartbeat_timeout_ms, and service_timeout_ms are required"
        with self._lock:
            if any(node.node_id == node_id for node in self.nodes.values()):
                return "node '{}' is already connected".format(node_id)
            self.nodes[client_id] = NodeLease(node_id, heartbeat_timeout, service_timeout, writer)
        return None

    def heartbeat(self, client_id, node_id):
        with self._lock:
            node = self.nodes.get(client_id)
            if node is not None and node.node_id == node_id:
                node.last_seen = time.monotonic()
                return True
        return False

    def touch_node(self, client_id):
        with self._lock:
            node = self.nodes.get(client_id)
            if node is not None:
                node.last_seen = time.monotonic()

    def expire_nodes(self):
        with self._lock:
            now = time.monotonic()
            busy = {provider_id for provider_id, _ in self.pending_calls.values()}
            expired = [
                client_id for client_id, node in self.nodes.items()
                if now - node.last_seen >= node.heartbeat_timeout and client_id not in busy
            ]
        for client_id in expired:
            self.disconnect_client(client_id, "heartbeat_timeout")

    def disconnect_client(self, client_id, reason):
        with self._lock:
            node = self.nodes.pop(client_id, None)
            own_topics = {topic for owner, topic in self.advertised_topics if owner == client_id}
            topics = []
            recipients = []
            for topic, subscribers in self.subscribers.items():
                if topic in own_topics:
                    topics.append(topic)
                    recipients.extend(writer for _, writer in subscribers)
                subscribers[:] = [entry for entry in subscribers if entry[0] != client_id]
            self.service_providers = {
                service: provider for service, provider in self.service_providers.items()
                if provider.client_id != client_id
            }
            self.advertised_topics = {entry for entry in self.advertised_topics if entry[0] != client_id}
            failed_waiters = [waiter for provider_id, waiter in self.pending_calls.values() if provider_id == client_id]
            self.pending_calls = {
                call_id: entry for call_id, entry in self.pending_calls.items() if entry[0] != client_id
            }

        failure = {"result": False, "values": {}, "status": "provider node disconnected"}
        for waiter in failed_waiters:
            waiter.put(failure)

        if node is not None:
            notification = wire.encode({
                "op": "node_disconnect",
                "node_id": node.node_id,
                "reason": reason,
                "topics": topics,
            })
            for recipient in recipients:
                recipient.send_line(notification)
            node.writer.shutdown()

    def subscribe(self, topic, client_id, writer):
        with self._lock:
            self.subscribers.setdefault(topic, []).append((client_id, writer))

    def unsubscribe(self, topic, client_id):
        with self._lock:
            subscribers = self.subscribers.get(topic)
            if subscribers is not None:
                subscribers[:] = [entry for entry in subscribers if entry[0] != client_id]

    def unsubscribe_all(self, client_id):
        self.disconnect_client(client_id, "connection_closed")

    def references(self, client_id):
        with self._lock:
            return (
                client_id in self.nodes
                or any(provider.client_id == client_id for provider in self.service_providers.values())
                or any(entry[0] == client_id for subscribers in self.subscribers.values() for entry in subscribers)
            )

    def advertise_topic(self, topic, client_id):
        with self._lock:
            self.advertised_topics.add((client_id, topic))

    def unadvertise_topic(self, topic, client_id):
        with self._lock:
            self.advertised_topics.discard((client_id, topic))

    def is_advertised(self, topic, client_id):
        with self._lock:
            return (client_id, topic) in self.advertised_topics

    def advertise_service(self, service, client_id, writer):
        with self._lock:
            self.service_providers[service] = Provider(client_id, writer, None)

    def unadvertise_service(self, service, client_id):
        with self._lock:
            provider = self.service_providers.get(service)
            if provider is None or provider.client_id != client_id:
                return
            del self.service_providers[service]
            node = self.nodes.get(client_id)
            if node is None:
                return
            own_topics = {topic for owner, topic in self.advertised_topics if owner == client_id}
            recipients = [
                writer
                for topic, subscribers in self.subscribers.items() if topic in own_topics
                for _, writer in subscribers
            ]
            notification = wire.encode({"op": "service_shutdown", "node_id": node.node_id, "service": service})
        for recipient in recipients:
            recipient.send_line(notification)

    def find_provider(self, service):
        with self._lock:
            provider = self.service_providers.get(service)
            if provider is None:
                return None
            node = self.nodes.get(provider.client_id)
            timeout = node.service_timeout if node is not None else None
            return Provider(provider.client_id, provider.writer, timeout)

    def begin_pending_call(self, provider_id, waiter):
        with self._lock:
            call_id = self.next_call_id
            self.next_call_id += 1
            self.pending_calls[call_id] = (provider_id, waiter)
            return call_id

    def deliver_service_response(self, correlation_id, from_client, message):
        with self._lock:
            entry = self.pending_calls.get(correlation_id)
            if entry is None or entry[0] != from_client:
                return
            del self.pending_calls[correlation_id]
        entry[1].put(message)

    def cancel_pending_call(self, correlation_id):
        with self._lock:
            self.pending_calls.pop(correlation_id, None)

    def publish(self, topic, payload):
        with self._lock:
            writers = [writer for _, writer in self.subscribers.get(topic, [])]
        if not writers:
            return
        line = wire.encode({"op": "publish", "topic": topic, "msg": payload})
        for writer in writers:
            writer.send_line(line)


def new_waiter():
    return queue.Queue(maxsize=1)
