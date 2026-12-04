import threading

from motion_planning.lib.client import HEARTBEAT_TIMEOUT, Call, NodeClient, inbound
from motion_planning.nodes.description_watcher import spawn_description_watcher
from motion_planning.nodes.motion_planner_node.services import CHECK_STATE_VALIDITY, PLAN_MOTION, LoadedDescription

PLAN_TIMEOUT = 60.0


class DescriptionSlot:
    def __init__(self):
        self.lock = threading.Lock()
        self.current = LoadedDescription()

    def replace(self, value, version):
        loaded = LoadedDescription.parse(value, version)
        with self.lock:
            self.current = loaded

    def get(self):
        with self.lock:
            return self.current


def run(server_address):
    client = NodeClient(server_address, "motion_planner", HEARTBEAT_TIMEOUT, PLAN_TIMEOUT)
    try:
        client.advertise_service(PLAN_MOTION, "planning/PlanMotion")
        client.advertise_service(CHECK_STATE_VALIDITY, "planning/CheckStateValidity")
        slot = DescriptionSlot()
        spawn_description_watcher(client, slot.replace)
        for message in client.messages():
            event = inbound(message)
            if isinstance(event, Call):
                threading.Thread(target=answer, args=(client, slot.get(), event), daemon=True).start()
    finally:
        client.close()


def answer(client, description, event):
    outcome = description.handle(event.service, event.args)
    if outcome is not None:
        client.respond(event.service, event.call_id, outcome)
