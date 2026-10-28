from dataclasses import dataclass
from typing import Tuple

from pendularm import ik_action
from pendularm.ik_action import PREEMPTED, REACHED, Target
from pendularm.lib import wire
from pendularm.lib.errors import Rejected
from pendularm.lib.services import err, number, ok, optional_number, parse_numbers
from pendularm.nodes.arm_sim_node.services import joint_trajectory_message

SEND_GOAL = "/ik_action/send_goal"
CANCEL_GOAL = "/ik_action/cancel_goal"
FEEDBACK = "/ik_action/feedback"
RESULT = "/ik_action/result"
JOINT_TRAJECTORY = "/joint_trajectory"


@dataclass
class GoalRequest:
    target: Target
    options: Tuple[float, float]


def parse_send_goal(args):
    x = number(args, "x")
    y = number(args, "y")
    phi = optional_number(args, "phi")
    options = ik_action.goal_options(optional_number(args, "epsilon"), optional_number(args, "success_hold"))
    return GoalRequest(Target(x, y, phi), options)


def goal_accepted(outcome):
    accepted = ok({"goal_id": outcome.goal_id})
    if outcome.preempted is not None:
        accepted.publishing(RESULT, result_message(outcome.preempted))
    return accepted.publishing(JOINT_TRAJECTORY, joint_trajectory_message(outcome.positions))


def cancel_goal(action, lengths, positions, args):
    goal_id = wire.field(args, "goal_id")
    if goal_id is not None and not isinstance(goal_id, str):
        return err("'goal_id' must be a string")
    try:
        result = action.cancel_goal(goal_id, lengths, positions)
    except Rejected as error:
        return err(error)
    return ok({}).publishing(RESULT, result_message(result))


def target_message(target):
    message = {"x": target.x, "y": target.y}
    if target.phi is not None:
        message["phi"] = target.phi
    return message


def result_message(result):
    return {
        "goal_id": result.goal_id,
        "outcome": result.outcome,
        "target": target_message(result.target),
        "final_distance": result.final_distance,
    }


def feedback_message(feedback):
    return {
        "goal_id": feedback.goal_id,
        "target": target_message(feedback.target),
        "positions": list(feedback.positions),
        "distance_remaining": feedback.distance_remaining,
        "elapsed": feedback.elapsed,
    }


def send_goal_request(target, epsilon, success_hold):
    request = target_message(target)
    request["epsilon"] = epsilon
    request["success_hold"] = success_hold
    return request


def parse_goal_id(values):
    return wire.text(wire.field(values, "goal_id"))


def parse_feedback(message):
    goal_id = wire.text(wire.field(message, "goal_id"))
    positions = parse_numbers(wire.field(message, "positions"))
    distance = wire.number(wire.field(message, "distance_remaining"))
    if goal_id is None or positions is None or distance is None:
        return None
    return goal_id, positions, distance


def parse_result(message):
    outcome = wire.text(wire.field(message, "outcome"))
    goal_id = wire.text(wire.field(message, "goal_id"))
    distance = wire.number(wire.field(message, "final_distance"))
    if outcome not in (REACHED, PREEMPTED) or goal_id is None or distance is None:
        return None
    return goal_id, outcome, distance
