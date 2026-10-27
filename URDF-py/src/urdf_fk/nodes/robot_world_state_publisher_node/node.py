import threading
import time

from urdf_fk.nodes.client import HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, NodeClient, Publish, inbound
from urdf_fk.nodes.robot_world_state_publisher_node.services import WorldState

XFORM_WORLD_PERIOD = 0.1
XFORM_WORLD = "/xform_world"
TF = "/tf"
GLOBAL_POSE = "/global_pose"


def run(server_address):
    client = NodeClient(server_address, "robot_world_state_publisher", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_topic(XFORM_WORLD, "xform_world/MatrixTransformArray")
        client.subscribe(TF, "tf/tfMessage")
        client.subscribe(GLOBAL_POSE, "geometry_msgs/Pose")
        state = WorldState()
        lock = threading.Lock()
        threading.Thread(
            target=publish_forever, args=(client, state, lock), name="xform-world-publisher", daemon=True).start()
        for message in client.messages():
            event = inbound(message)
            if not isinstance(event, Publish):
                continue
            with lock:
                if event.topic == TF:
                    state.apply_tf(event.msg)
                elif event.topic == GLOBAL_POSE:
                    state.apply_global_pose(event.msg)
    finally:
        client.close()


def publish_forever(client, state, lock):
    while True:
        with lock:
            message = state.xform_world_message()
        if message is not None:
            client.publish(XFORM_WORLD, message)
        time.sleep(XFORM_WORLD_PERIOD)
