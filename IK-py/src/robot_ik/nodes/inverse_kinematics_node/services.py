from robot_ik.ik import solve, step
from robot_ik.lib import wire
from robot_ik.lib.errors import Rejected
from robot_ik.lib.services import ServiceResult, ok, rejected
from robot_ik.nodes.inverse_kinematics_node.requests import chain_request, step_settings, target, tolerances
from robot_ik.urdf import parse_robot

ROBOT_JACOBIAN = "/ik/robot_jacobian"
SOLVE_ROBOT_STEP = "/ik/solve_robot_step"
SOLVE_ROBOT = "/ik/solve_robot"


class LoadedDescription:
    def __init__(self, version=0, robot=None, error="robot_description has never been set"):
        self.version = version
        self.robot = robot
        self.error = error

    def __repr__(self):
        return "LoadedDescription(version={}, robot={!r}, error={!r})".format(
            self.version, None if self.robot is None else self.robot.name, self.error)

    @classmethod
    def parse(cls, value, version):
        text = wire.text(value)
        if text is None:
            return cls(version, None, "robot_description is not a JSON string")
        try:
            return cls(version, parse_robot(text), None)
        except Rejected as error:
            return cls(version, None, str(error))

    def handle(self, service, args):
        handler = HANDLERS.get(service)
        if handler is None:
            return None
        if self.robot is None:
            outcome = rejected("no valid robot loaded: {}".format(self.error), {})
        else:
            try:
                outcome = handler(self.robot, args)
            except Rejected as error:
                outcome = rejected(str(error), {})
        outcome.values["description_version"] = self.version
        return outcome


def robot_jacobian(robot, args):
    request = chain_request(robot, args)
    chain = request.chain
    return ok({
        "joint_names": chain.joint_names(),
        "jacobian": chain.jacobian(request.q),
        "endeffector_frame": chain.endeffector,
    })


def solve_robot_step(robot, args):
    request = chain_request(robot, args)
    settings = step_settings(args)
    goal = target(args, settings.position_only)
    following = step(request.chain, request.q, goal, settings)
    return ok({
        "configuration_solution": configuration_message(request.chain, following),
        "endeffector_frame": request.chain.endeffector,
    })


def solve_robot(robot, args):
    request = chain_request(robot, args)
    settings = step_settings(args)
    goal = target(args, settings.position_only)
    limits = tolerances(args, settings.position_only)
    return solution_result(request.chain, solve(request.chain, request.q, goal, settings, limits))


def solution_result(chain, solution):
    if solution.converged:
        status = "converged"
    else:
        status = "did not converge after {} iterations".format(solution.iterations)
    values = {
        "configuration_solution": configuration_message(chain, solution.configuration),
        "converged": solution.converged,
        "final_error": {"position": solution.error.position, "orientation": solution.error.orientation},
        "iterations": solution.iterations,
        "endeffector_frame": chain.endeffector,
    }
    return ServiceResult(solution.converged, status, values)


def configuration_message(chain, q):
    return {"name": chain.joint_names(), "position": list(q)}


HANDLERS = {
    ROBOT_JACOBIAN: robot_jacobian,
    SOLVE_ROBOT_STEP: solve_robot_step,
    SOLVE_ROBOT: solve_robot,
}
