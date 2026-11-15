import threading

from robot_ik.lib.client import HEARTBEAT_TIMEOUT, Call, NodeClient, inbound
from robot_ik.nodes.description_watcher import spawn_description_watcher
from robot_ik.nodes.inverse_kinematics_node.services import ROBOT_JACOBIAN, SOLVE_ROBOT, SOLVE_ROBOT_STEP, LoadedDescription

SOLVE_TIMEOUT = 60.0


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
    client = NodeClient(server_address, "inverse_kinematics", HEARTBEAT_TIMEOUT, SOLVE_TIMEOUT)
    try:
        client.advertise_service(ROBOT_JACOBIAN, "ik/RobotJacobian")
        client.advertise_service(SOLVE_ROBOT_STEP, "ik/SolveRobotStep")
        client.advertise_service(SOLVE_ROBOT, "ik/SolveRobot")
        slot = DescriptionSlot()
        spawn_description_watcher(client, slot.replace)
        for message in client.messages():
            event = inbound(message)
            if not isinstance(event, Call):
                continue
            outcome = slot.get().handle(event.service, event.args)
            if outcome is not None:
                client.respond(event.service, event.call_id, outcome)
    finally:
        client.close()
