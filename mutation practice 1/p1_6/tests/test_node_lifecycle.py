import os

import support
from rosbridge_client import Rosbridge


def is_op(op):
    return lambda message: message.get("op") == op


def register(node, node_id, timeout_ms):
    node.send({"op": "register_node", "node_id": node_id, "heartbeat_timeout_ms": timeout_ms, "id": "register"})
    return node.wait_for(lambda message: message.get("id") == "register")


def test_node_disconnect_and_service_shutdown_notifications():
    topic = support.unique("watched")
    suffix = os.getpid()
    with Rosbridge() as watcher:
        watcher.subscribe(topic, "std_msgs/String")

        with Rosbridge() as node:
            registered = register(node, "temporary_{}".format(suffix), 100)
            node.advertise(topic, "std_msgs/String")
            expired = watcher.wait_for(is_op("node_disconnect"))
            with Rosbridge() as duplicate:
                first = register(duplicate, "twin_{}".format(suffix), 1000)
                with Rosbridge() as twin:
                    second = register(twin, "twin_{}".format(suffix), 1000)

        with Rosbridge() as node:
            register(node, "service_{}".format(suffix), 1000)
            node.advertise(topic, "std_msgs/String")
            node.send({"op": "advertise_service", "service": topic + "_service", "type": "x"})
            node.send({"op": "unadvertise_service", "service": topic + "_service"})
            shutdown_service = watcher.wait_for(is_op("service_shutdown"))
            node.send({"op": "shutdown_node", "node_id": "service_{}".format(suffix)})
            stopped = watcher.wait_for(is_op("node_disconnect"))

    assert registered["level"] == "info", registered
    assert expired["node_id"] == "temporary_{}".format(suffix), expired
    assert expired["reason"] == "heartbeat_timeout" and expired["topics"] == [topic], expired
    assert first["level"] == "info" and second["level"] == "error", (first, second)
    assert shutdown_service["node_id"] == "service_{}".format(suffix), shutdown_service
    assert shutdown_service["service"] == topic + "_service", shutdown_service
    assert stopped["reason"] == "node_shutdown" and stopped["node_id"] == "service_{}".format(suffix), stopped
