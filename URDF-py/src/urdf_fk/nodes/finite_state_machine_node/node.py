import threading
import time

from urdf_fk.nodes.client import (
    DEMO_HEARTBEAT_TIMEOUT, RECONNECT_DELAY, SERVICE_TIMEOUT, Call, NodeClient, Publish, inbound,
)
from urdf_fk.nodes.finite_state_machine_node.services import (
    FSM_SERVICES, FSM_STATUS, JOINT_STATES, JOINT_TRAJECTORY, FsmNode,
)

STATUS_PERIOD = 0.1
FSM_DIRECTORY = "fsm"


def run(server_address):
    started = time.monotonic()
    state = FsmNode(FSM_DIRECTORY)
    lock = threading.Lock()
    while True:
        serve(server_address, state, lock, started)
        print("finite_state_machine lost its connection; reconnecting", flush=True)
        time.sleep(RECONNECT_DELAY)


def serve(server_address, state, lock, started):
    client = NodeClient(server_address, "finite_state_machine", DEMO_HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    alive = threading.Event()
    alive.set()
    try:
        client.advertise_topic(JOINT_TRAJECTORY, "trajectory_msgs/JointTrajectory")
        client.advertise_topic(FSM_STATUS, "fsm/Status")
        client.subscribe(JOINT_STATES, "sensor_msgs/JointState")
        for service, service_type in FSM_SERVICES:
            client.advertise_service(service, service_type)
        threading.Thread(
            target=publish_status, args=(client, state, lock, started, alive), name="fsm-status", daemon=True
        ).start()
        for message in client.messages():
            now = time.monotonic() - started
            event = inbound(message)
            if isinstance(event, Publish) and event.topic == JOINT_STATES:
                with lock:
                    trajectory = state.on_joint_states(event.msg, now)
                if trajectory is not None:
                    client.publish(JOINT_TRAJECTORY, trajectory)
            elif isinstance(event, Call):
                with lock:
                    outcome = state.handle(event.service, event.args, now)
                if outcome is not None:
                    client.respond(event.service, event.call_id, outcome)
    finally:
        alive.clear()
        client.close()


def publish_status(client, state, lock, started, alive):
    while alive.is_set():
        with lock:
            status = state.status(time.monotonic() - started)
        client.publish(FSM_STATUS, status)
        time.sleep(STATUS_PERIOD)
