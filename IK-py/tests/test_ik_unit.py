import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import support
from robot_ik.chain import Chain
from robot_ik.ik import JACOBIAN_PSEUDOINVERSE, StepSettings, Target, Tolerances, solve
from robot_ik.lib.errors import Rejected
from robot_ik.linalg import pseudo_solve, symmetric_eigen
from robot_ik.nodes.inverse_kinematics_node.requests import step_settings, tolerances
from robot_ik.nodes.param_server_node.services import GET_PARAM_VERSION, SET_PARAM, ParamStore
from robot_ik.rotation import rotation_vector
from robot_ik.transform import Quat, Vec3
from robot_ik.urdf import parse_robot


def chain_to(urdf, link):
    robot = parse_robot(urdf)
    return Chain.to_link(robot, robot.link_id(link))


def test_pseudo_solve_inverts_regular_systems_and_drops_singular_directions():
    matrix = [[4.0, 1.0, 0.5], [1.0, 3.0, -0.2], [0.5, -0.2, 2.0]]
    expected = [0.3, -1.2, 2.5]
    rhs = [sum(a * b for a, b in zip(row, expected)) for row in matrix]
    assert support.close(pseudo_solve(matrix, rhs), expected, 1e-10)
    assert support.close(pseudo_solve([[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 0.0]], [3.0, 3.0, 7.0]), [1.0, 1.0, 0.0], 1e-10)
    values, vectors = symmetric_eigen([[2.0, 1.0], [1.0, 2.0]])
    assert support.close(sorted(values), [1.0, 3.0], 1e-12), values
    assert abs(abs(vectors[0][0]) - math.sqrt(0.5)) < 1e-12, vectors


def test_rotation_vector_recovers_axis_angle_up_to_a_half_turn():
    axis = Vec3(0.3, -0.5, 0.8).normalized()
    for theta in (0.0, 1e-9, 0.7, 2.5, math.pi - 1e-4):
        vector = rotation_vector(Quat.from_axis_angle(axis, theta).to_matrix())
        assert (vector - axis * theta).norm() < 1e-8, (theta, vector)
    half_turn = rotation_vector(Quat.from_axis_angle(axis, math.pi).to_matrix())
    assert abs(half_turn.norm() - math.pi) < 1e-9 and abs(abs(half_turn.dot(axis)) - math.pi) < 1e-6, half_turn


def test_chain_jacobian_matches_finite_differences_of_the_chain_pose():
    chain = chain_to(support.TWIN_ARMS, "left_hand")
    assert chain.joint_names() == ["lift", "left_shoulder", "left_elbow"]
    q = [0.3, -0.8, 2.1]
    columns = chain.jacobian(q)
    h = 1e-7
    for index in range(3):
        moved = list(q)
        moved[index] += h
        delta = (chain.pose(moved).end.translation - chain.pose(q).end.translation) * (1.0 / h)
        assert support.close(delta.to_list(), columns[index][:3], 1e-5), (index, delta, columns[index])


def test_solve_stops_without_claiming_success_when_pinned_at_a_limit():
    chain = chain_to(support.serial_arm(["0 1 0"], "pinned", lower=-0.5, upper=0.5, offset="1 0 0", rpy="0 0 0"), "tool")
    reach = chain.pose([1.4]).end.translation
    settings = StepSettings(JACOBIAN_PSEUDOINVERSE, 1.0, 0.0, True)
    solution = solve(chain, [0.0], Target(reach, None), settings, Tolerances(1e-6, 1e-3, 1000))
    assert solution.converged is False and solution.configuration == [0.5], solution
    assert solution.iterations < 1000, solution
    assert abs(solution.error.position - (reach - chain.pose([0.5]).end.translation).norm()) < 1e-12, solution


def test_request_defaults_and_rejections():
    defaults = step_settings({})
    assert (defaults.method, defaults.step_length, defaults.damping, defaults.position_only) == ("JacobianTranspose", 0.1, 0.0, True)
    for args in ({"method": "CCD"}, {"ik_position_only": 1}, {"step_length": "0.1"}, {"damping": True}):
        try:
            step_settings(args)
        except Rejected:
            continue
        raise AssertionError("accepted {}".format(args))
    for args in ({"position_tolerance": 1e-3, "max_iterations": 2.5}, {"position_tolerance": 1e-3, "max_iterations": -1}, {"max_iterations": 10}):
        try:
            tolerances(args, True)
        except Rejected:
            continue
        raise AssertionError("accepted {}".format(args))
    assert tolerances({"position_tolerance": 1e-3, "max_iterations": 40.0}, True).max_iterations == 40


def test_param_store_answers_version_queries_without_the_value():
    store = ParamStore()
    assert store.handle(GET_PARAM_VERSION, {"name": "robot_description"}).values == {"version": 0}
    store.handle(SET_PARAM, {"name": "robot_description", "value": "<robot/>"})
    store.handle(SET_PARAM, {"name": "robot_description", "value": "<robot/>"})
    assert store.handle(GET_PARAM_VERSION, {"name": "robot_description"}).values == {"version": 2}
    assert store.handle(GET_PARAM_VERSION, {"name": 7}).result is False
