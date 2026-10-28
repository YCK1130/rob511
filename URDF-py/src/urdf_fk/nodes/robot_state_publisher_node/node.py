import threading
import time

from urdf_fk.lib.client import HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, NodeClient, Publish, inbound
from urdf_fk.lib.errors import Rejected
from urdf_fk.nodes.description_watcher import spawn_description_watcher
from urdf_fk.nodes.param_server_node.node import set_param
from urdf_fk.nodes.robot_state_publisher_node.services import DESCRIPTION_STATUS, RobotState, parse_description

TF_PERIOD = 0.1
TF = "/tf"
JOINT_STATES = "/joint_states"


def run(server_address):
    client = NodeClient(server_address, "robot_state_publisher", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_topic(TF, "tf/tfMessage")
        client.subscribe(JOINT_STATES, "sensor_msgs/JointState")
        state = RobotState()
        lock = threading.Lock()
        alive = threading.Event()
        alive.set()
        spawn_description_watcher(
            client, alive, lambda watcher, value, version: process_description(watcher, state, lock, value, version))
        threading.Thread(target=publish_tf_forever, args=(client, state, lock), name="tf-publisher", daemon=True).start()
        for message in client.messages():
            event = inbound(message)
            if isinstance(event, Publish) and event.topic == JOINT_STATES:
                with lock:
                    state.apply_joint_states(event.msg)
        alive.clear()
    finally:
        client.close()


def publish_tf(client, state):
    message = state.tf_message()
    if message is not None:
        client.publish(TF, message)


def publish_tf_forever(client, state, lock):
    while True:
        with lock:
            publish_tf(client, state)
        time.sleep(TF_PERIOD)


def process_description(client, state, lock, value, version):
    with lock:
        try:
            state.load(version, parse_description(value))
            publish_tf(client, state)
            status = state.status(version)
        except Rejected as error:
            status = state.status(version, str(error))
    try:
        set_param(client, DESCRIPTION_STATUS, status.to_message())
    except Rejected:
        pass
