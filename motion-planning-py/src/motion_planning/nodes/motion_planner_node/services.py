import time

from motion_planning.configuration_space import ConfigurationSpace
from motion_planning.lib import wire
from motion_planning.lib.errors import Rejected
from motion_planning.lib.services import ServiceResult, is_object, iteration_limit, ok, positive_number, rejected, seed
from motion_planning.nodes.motion_planner_node.requests import configuration, names_base, scene
from motion_planning.random import DEFAULT_SEED, Xorshift
from motion_planning.robot_model import VALID, RobotModel
from motion_planning.rrt_connect import Budget, Found, rrt_connect
from motion_planning.urdf import parse_robot

PLAN_MOTION = "/plan_motion"
CHECK_STATE_VALIDITY = "/check_state_validity"
TIME_LIMIT = 15.0
DEFAULT_STEP_SIZE = 0.2
DEFAULT_MAX_ITERATIONS = 2000


class LoadedDescription:
    def __init__(self, version=0, model=None, error="robot_description has never been set"):
        self.version = version
        self.model = model
        self.error = error

    @classmethod
    def parse(cls, value, version):
        text = wire.text(value)
        if text is None:
            return cls(version, None, "robot_description is not a JSON string")
        try:
            return cls(version, RobotModel(parse_robot(text)), None)
        except Rejected as error:
            return cls(version, None, str(error))

    def handle(self, service, args):
        handler = HANDLERS.get(service)
        if handler is None:
            return None
        if self.model is None:
            outcome = rejected("no valid robot loaded: {}".format(self.error), {})
        else:
            try:
                outcome = handler(self.model, args if is_object(args) else {})
            except Rejected as error:
                outcome = rejected(str(error), {})
        outcome.values["description_version"] = self.version
        return outcome


def check_state_validity(model, args):
    world = scene(args.get("scene"))
    space = ConfigurationSpace(model, world, names_base(args.get("configuration")))
    state = configuration(space, args.get("configuration"), "'configuration'")
    reason = space.validity(state)
    return ok({"valid": reason == VALID, "reason": reason})


def plan_motion(model, args):
    world = scene(args.get("scene"))
    base_dofs = args.get("base_dofs", False)
    if not isinstance(base_dofs, bool):
        raise Rejected("'base_dofs' must be a boolean")
    space = ConfigurationSpace(model, world, base_dofs)
    start = configuration(space, args.get("start"), "'start'")
    goal = configuration(space, args.get("goal"), "'goal'")
    budget = Budget(iteration_limit(args, DEFAULT_MAX_ITERATIONS), positive_number(args, "step_size", DEFAULT_STEP_SIZE),
                    time.monotonic() + TIME_LIMIT)
    for label, state in (("start", start), ("goal", goal)):
        reason = space.validity(state)
        if reason != VALID:
            return not_found("{} configuration is invalid: {}".format(label, reason))
    search = rrt_connect(space, start, goal, budget, Xorshift(seed(args, DEFAULT_SEED)))
    if isinstance(search.outcome, Found):
        return ok({"found": True, "trajectory": trajectory_message(space.names(), space.densify(search.outcome.path))})
    return not_found(search.outcome.reason)


def trajectory_message(names, points):
    return {"joint_names": list(names), "points": [{"positions": list(point)} for point in points]}


def not_found(reason):
    return ServiceResult(True, reason, {"found": False})


HANDLERS = {
    PLAN_MOTION: plan_motion,
    CHECK_STATE_VALIDITY: check_state_validity,
}
