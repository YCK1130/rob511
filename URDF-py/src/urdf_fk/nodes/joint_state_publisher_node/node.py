import threading
import time

from urdf_fk.nodes.client import (
    DEMO_HEARTBEAT_TIMEOUT, RECONNECT_DELAY, SERVICE_TIMEOUT, Call, NodeClient, Publish, inbound,
)
from urdf_fk.nodes.description_watcher import spawn_description_watcher
from urdf_fk.nodes.joint_state_publisher_node.services import JOINT_STATES, JOINT_TRAJECTORY, RESET, JointStatePublisher

JOINT_STATES_PERIOD = 0.033


def run(server_address):
    state = JointStatePublisher()
    lock = threading.Lock()
    while True:
        serve(server_address, state, lock)
        print("joint_state_publisher lost its connection; reconnecting", flush=True)
        time.sleep(RECONNECT_DELAY)


def serve(server_address, state, lock):
    client = NodeClient(server_address, "joint_state_publisher", DEMO_HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    alive = threading.Event()
    alive.set()
    try:
        client.advertise_topic(JOINT_STATES, "sensor_msgs/JointState")
        client.subscribe(JOINT_TRAJECTORY, "trajectory_msgs/JointTrajectory")
        client.advertise_service(RESET, "std_srvs/Empty")

        def load(watcher, value, version):
            with lock:
                state.load_description(value)

        spawn_description_watcher(client, alive, load)
        threading.Thread(
            target=publish_joint_states, args=(client, state, lock, alive), name="joint-states-publisher", daemon=True
        ).start()
        for message in client.messages():
            event = inbound(message)
            if isinstance(event, Publish) and event.topic == JOINT_TRAJECTORY:
                with lock:
                    state.apply_trajectory(event.msg)
            elif isinstance(event, Call):
                with lock:
                    outcome = state.handle(event.service, event.args)
                if outcome is not None:
                    client.respond(event.service, event.call_id, outcome)
    finally:
        alive.clear()
        client.close()


def publish_joint_states(client, state, lock, alive):
    last_tick = time.monotonic()
    while alive.is_set():
        time.sleep(JOINT_STATES_PERIOD)
        now = time.monotonic()
        dt = now - last_tick
        last_tick = now
        with lock:
            message = state.tick(dt, time.time())
        if message is not None:
            client.publish(JOINT_STATES, message)
