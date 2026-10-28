import threading
import time

from pendularm.arm import Arm
from pendularm.lib.client import (
    CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, Call, NodeClient, Publish, inbound,
)
from pendularm.lib.errors import Rejected
from pendularm.nodes.arm_sim_node import integration_step, services

CONTROL_HZ = 60.0
INTEGRATION_STEP = "/arm_sim/integration_step"
JOINT_STATES = "/joint_states"
JOINT_TRAJECTORY = "/joint_trajectory"


def run(server_address, links):
    client = NodeClient(server_address, "arm_sim", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_topic(JOINT_STATES, "sensor_msgs/JointState")
        client.subscribe(JOINT_TRAJECTORY, "trajectory_msgs/JointTrajectory")
        client.advertise_service(INTEGRATION_STEP, "pendularm/IntegrationStep")
        for service in services.ARM_CONTROL_SERVICES:
            client.advertise_service(service, "pendularm/ArmControl")
        for service in services.VISUALIZER_ONLY_SERVICES:
            client.advertise_service(service, "pendularm/ArmControl")

        arm = Arm(links)
        arm_lock = threading.Lock()
        threading.Thread(
            target=control_loop, args=(client, arm, arm_lock), name="arm-control-loop", daemon=True
        ).start()
        for message in client.messages():
            event = inbound(message)
            if isinstance(event, Call):
                if event.service == INTEGRATION_STEP:
                    outcome = integration_step.handle(event.args)
                else:
                    with arm_lock:
                        outcome = services.handle(arm, event.service, event.args)
                if outcome is not None:
                    client.respond(event.service, event.call_id, outcome)
            elif isinstance(event, Publish) and event.topic == JOINT_TRAJECTORY:
                with arm_lock:
                    services.apply_joint_trajectory(arm, event.msg)
    finally:
        client.close()


def fetch_link_lengths(client):
    try:
        values = client.call_service("/arm_sim/set_params", {}, CALL_TIMEOUT)
    except Rejected as error:
        raise Rejected("could not read link lengths: {}".format(error)) from None
    lengths = services.parse_lengths(values)
    if lengths is None:
        raise Rejected("/arm_sim/set_params returned no link lengths")
    return lengths


def control_loop(client, arm, arm_lock):
    period = 1.0 / CONTROL_HZ
    next_tick = time.monotonic()
    last_tick = next_tick
    while True:
        with arm_lock:
            now = time.monotonic()
            arm.run_for(now - last_tick)
            last_tick = now
            payload = services.joint_states_message(arm)
        if not client.send({"op": "publish", "topic": JOINT_STATES, "msg": payload}):
            return
        next_tick += period
        delay = next_tick - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        else:
            next_tick = time.monotonic()
