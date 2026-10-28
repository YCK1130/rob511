import threading
import time

from urdf_fk.lib.errors import Rejected
from urdf_fk.nodes.param_server_node.node import get_param

ROBOT_DESCRIPTION = "robot_description"
DESCRIPTION_POLL_PERIOD = 0.1


def spawn_description_watcher(client, alive, on_change):
    thread = threading.Thread(
        target=watch_description, args=(client, alive, on_change), name="description-watcher", daemon=True)
    thread.start()
    return thread


def watch_description(client, alive, on_change):
    processed_version = 0
    while alive.is_set():
        try:
            value, version = get_param(client, ROBOT_DESCRIPTION)
        except Rejected:
            version = processed_version
        if version != processed_version:
            processed_version = version
            on_change(client, value, version)
        time.sleep(DESCRIPTION_POLL_PERIOD)
