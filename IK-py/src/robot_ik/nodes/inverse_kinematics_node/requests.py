import math
from dataclasses import dataclass

from robot_ik.chain import Chain
from robot_ik.ik import JACOBIAN_TRANSPOSE, METHODS, StepSettings, Target, Tolerances
from robot_ik.lib import wire
from robot_ik.lib.errors import Rejected
from robot_ik.lib.services import has_field, number, optional_number
from robot_ik.rotation import quaternion_matrix
from robot_ik.transform import Vec3

DEFAULT_METHOD = JACOBIAN_TRANSPOSE
DEFAULT_STEP_LENGTH = 0.1
DEFAULT_DAMPING = 0.0
DEFAULT_POSITION_ONLY = True
IDENTITY = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
MALFORMED_JOINT_STATE = "'joint_state' must be an object with 'name' and 'position' arrays"


@dataclass
class ChainRequest:
    chain: Chain
    q: list


def chain_request(robot, args):
    name = wire.text(wire.field(args, "endeffector_frame"))
    if name is None:
        raise Rejected("'endeffector_frame' must be a link name")
    link = robot.link_id(name)
    if link is None:
        raise Rejected("'{}' is not a link of the robot".format(name))
    chain = Chain.to_link(robot, link)
    return ChainRequest(chain, configuration(chain, wire.field(args, "joint_state")))


def configuration(chain, joint_state):
    names = wire.array(wire.field(joint_state, "name"))
    positions = wire.array(wire.field(joint_state, "position"))
    if names is None or positions is None:
        raise Rejected(MALFORMED_JOINT_STATE)
    if len(names) != len(positions):
        raise Rejected("joint_state has {} names but {} positions".format(len(names), len(positions)))
    chain_names = chain.joint_names()
    q = [0.0] * chain.dof()
    for name, position in zip(names, positions):
        if not isinstance(name, str) or name not in chain_names:
            continue
        value = wire.number(position)
        if value is None or not math.isfinite(value):
            raise Rejected("position of '{}' is not a number".format(name))
        q[chain_names.index(name)] = value
    return q


def step_settings(args):
    method = DEFAULT_METHOD
    if has_field(args, "method"):
        method = wire.text(args["method"])
        if method not in METHODS:
            raise Rejected("'method' must be \"JacobianTranspose\" or \"JacobianPseudoinverse\"")
    position_only = DEFAULT_POSITION_ONLY
    if has_field(args, "ik_position_only"):
        position_only = args["ik_position_only"]
        if not isinstance(position_only, bool):
            raise Rejected("'ik_position_only' must be a boolean")
    step_length = optional_number(args, "step_length")
    damping = optional_number(args, "damping")
    return StepSettings(
        method,
        DEFAULT_STEP_LENGTH if step_length is None else step_length,
        DEFAULT_DAMPING if damping is None else damping,
        position_only,
    )


def target(args, position_only):
    pose = wire.field(args, "endeffector_pose")
    if not isinstance(pose, dict):
        raise Rejected("'endeffector_pose' is required")
    position = pose.get("position")
    if position is None:
        raise Rejected("'endeffector_pose.position' is required")
    point = Vec3(*(part(position, field, "position") for field in ("x", "y", "z")))
    if position_only:
        return Target(point, IDENTITY)
    orientation = pose.get("orientation")
    if orientation is None:
        raise Rejected("'endeffector_pose.orientation' is required")
    return Target(point, quaternion_matrix(*(part(orientation, field, "orientation") for field in ("x", "y", "z", "w"))))


def part(message, field, where):
    try:
        return number(message, field)
    except Rejected as error:
        raise Rejected("endeffector_pose.{}: {}".format(where, error)) from None


def tolerances(args, position_only):
    if position_only:
        orientation = optional_number(args, "orientation_tolerance")
        orientation = 0.0 if orientation is None else orientation
    else:
        orientation = number(args, "orientation_tolerance")
    max_iterations = number(args, "max_iterations")
    if max_iterations < 0.0 or max_iterations != math.floor(max_iterations):
        raise Rejected("'max_iterations' must be a non-negative integer")
    return Tolerances(number(args, "position_tolerance"), orientation, int(max_iterations))
