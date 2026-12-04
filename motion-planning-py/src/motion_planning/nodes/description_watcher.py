import threading
import time

from motion_planning.lib.errors import Rejected
from motion_planning.nodes.param_server_node.node import get_param, get_param_version

ROBOT_DESCRIPTION = "robot_description"
DESCRIPTION_POLL_PERIOD = 0.05


def spawn_description_watcher(client, on_change):
    thread = threading.Thread(target=watch_description, args=(client, on_change), name="description-watcher", daemon=True)
    thread.start()
    return thread


def watch_description(client, on_change):
    processed_version = 0
    while True:
        newer = newer_description(client, processed_version)
        if newer is not None:
            value, processed_version = newer
            on_change(value, processed_version)
        time.sleep(DESCRIPTION_POLL_PERIOD)


def newer_description(client, processed_version):
    try:
        if get_param_version(client, ROBOT_DESCRIPTION) == processed_version:
            return None
        value, version = get_param(client, ROBOT_DESCRIPTION)
    except Rejected:
        return None
    if version == processed_version:
        return None
    return value, version
