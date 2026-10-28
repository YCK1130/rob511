from dataclasses import dataclass, field
from typing import List, Optional, Tuple

from pendularm.ik_action import IkAction
from pendularm.lib.client import (
    CALL_TIMEOUT, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT, Call, NodeClient, Publish, inbound,
)
from pendularm.lib.errors import Rejected
from pendularm.lib.services import err
from pendularm.nodes.arm_sim_node.node import fetch_link_lengths
from pendularm.nodes.arm_sim_node.services import parse_joint_state
from pendularm.nodes.ik_action_node import services
from pendularm.nodes.ik_node.node import solve as solve_ik

JOINT_STATES = "/joint_states"


@dataclass
class ActionState:
    action: IkAction = field(default_factory=IkAction)
    joints: Optional[Tuple[List[float], float]] = None
    lengths: List[float] = field(default_factory=list)


def run(server_address):
    client = NodeClient(server_address, "ik_action", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT)
    try:
        client.advertise_topic(services.JOINT_TRAJECTORY, "trajectory_msgs/JointTrajectory")
        client.advertise_topic(services.FEEDBACK, "pendularm/IkActionFeedback")
        client.advertise_topic(services.RESULT, "pendularm/IkActionResult")
        client.subscribe(JOINT_STATES, "sensor_msgs/JointState")
        client.advertise_service(services.SEND_GOAL, "pendularm/IkActionSendGoal")
        client.advertise_service(services.CANCEL_GOAL, "pendularm/IkActionCancelGoal")

        state = ActionState()
        for message in client.messages():
            event = inbound(message)
            if isinstance(event, Call) and event.service == services.SEND_GOAL:
                client.respond(event.service, event.call_id, handle_send_goal(client, state, event.args))
            elif isinstance(event, Call) and event.service == services.CANCEL_GOAL:
                client.respond(event.service, event.call_id, handle_cancel_goal(state, event.args))
            elif isinstance(event, Publish) and event.topic == JOINT_STATES:
                tick(client, state, event.msg)
    finally:
        client.close()


def send_goal(client, target, epsilon, success_hold):
    values = client.call_service(
        services.SEND_GOAL, services.send_goal_request(target, epsilon, success_hold), CALL_TIMEOUT * 3)
    goal_id = services.parse_goal_id(values)
    if goal_id is None:
        raise Rejected("/ik_action/send_goal returned no goal_id")
    return goal_id


def cancel_goal(client, goal_id):
    client.call_service(services.CANCEL_GOAL, {"goal_id": goal_id}, CALL_TIMEOUT)


def handle_send_goal(client, state, args):
    try:
        request = services.parse_send_goal(args)
        lengths = fetch_link_lengths(client)
        target = request.target
        solution = solve_ik(client, target.x, target.y, target.phi)
    except Rejected as error:
        return err(error)
    if state.joints is None:
        return err("no /joint_states received yet")
    positions, sim_time = state.joints
    outcome = state.action.send_goal(lengths, positions, sim_time, target, solution, request.options)
    state.lengths = lengths
    return services.goal_accepted(outcome)


def handle_cancel_goal(state, args):
    if state.joints is None:
        return err("no active goal")
    return services.cancel_goal(state.action, state.lengths, state.joints[0], args)


def tick(client, state, joint_states):
    parsed = parse_joint_state(joint_states)
    if parsed is None:
        return
    positions, sim_time = parsed
    update = state.action.tick(state.lengths, positions, sim_time)
    if update is not None:
        feedback, result = update
        client.publish(services.FEEDBACK, services.feedback_message(feedback))
        if result is not None:
            client.publish(services.RESULT, services.result_message(result))
    state.joints = (positions, sim_time)
