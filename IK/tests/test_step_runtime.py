import math

import support

TARGET = (1.2, 0.8, 0.0)


def planar(q1, q2):
    s1, c1, s12, c12 = math.sin(q1), math.cos(q1), math.sin(q1 + q2), math.cos(q1 + q2)
    return (c1 + c12, s1 + s12), [(-s1 - s12, c1 + c12), (-s12, c12)]


def step(ros, positions, method, step_length, damping, target=TARGET, endeffector="tip", **extra):
    args = support.step_args(positions, endeffector, support.pose(target), method, step_length, damping)
    args.update(extra)
    reply = ros.call_service(support.STEP, args)
    assert reply["result"] is True, reply
    return support.solution_positions(reply)


def test_transpose_steps_match_the_hand_calculation():
    q1, q2 = 0.3, 0.9
    (px, py), columns = planar(q1, q2)
    error = (TARGET[0] - px, TARGET[1] - py)
    with support.connect() as ros:
        support.load(ros, support.TWO_LINK, "tip")
        for step_length in (0.05, 0.4):
            got = step(ros, {"shoulder": q1, "elbow": q2}, "JacobianTranspose", step_length, 0.7)
            want = [q + step_length * (column[0] * error[0] + column[1] * error[1]) for q, column in zip((q1, q2), columns)]
            assert support.close([got["shoulder"], got["elbow"]], want, 1e-9), (step_length, got, want)


def test_damped_least_squares_steps_match_the_closed_form():
    q1, q2 = -0.4, 1.3
    (px, py), columns = planar(q1, q2)
    error = (TARGET[0] - px, TARGET[1] - py, 0.0)
    padded = [(a, b, 0.0) for a, b in columns]
    with support.connect() as ros:
        support.load(ros, support.TWO_LINK, "tip")
        for step_length, damping in ((0.5, 0.2), (1.0, 0.05), (0.3, 1.5)):
            got = step(ros, {"shoulder": q1, "elbow": q2}, "JacobianPseudoinverse", step_length, damping)
            delta = support.pseudoinverse_delta(padded, error, damping)
            want = [q1 + step_length * delta[0], q2 + step_length * delta[1]]
            assert support.close([got["shoulder"], got["elbow"]], want, 1e-9), (damping, got, want)


def test_plain_pseudoinverse_step_on_a_spatial_chain():
    positions = {"joint{}".format(index): 0.2 * index - 0.5 for index in range(7)}
    target = (0.3, 0.4, 1.2)
    reference = support.ReferenceRobot(support.SEVEN_DOF)
    with support.connect() as ros:
        support.load(ros, support.SEVEN_DOF, "tool")
        rows = ros.call_service(support.JACOBIAN, {"joint_state": support.joint_state(positions), "endeffector_frame": "tool"})["values"]["jacobian"]
        got = step(ros, positions, "JacobianPseudoinverse", 0.25, 0.0, target=target, endeffector="tool")
    point = reference.point("tool", positions)
    delta = support.pseudoinverse_delta([row[:3] for row in rows], [t - p for t, p in zip(target, point)], 0.0)
    want = [positions["joint{}".format(index)] + 0.25 * delta[index] for index in range(7)]
    assert support.close([got["joint{}".format(index)] for index in range(7)], want, 1e-7), (got, want)


def test_steps_are_stateless_and_ignore_orientation_when_position_only():
    positions = {"shoulder": 0.3, "elbow": 0.9}
    with support.connect() as ros:
        support.load(ros, support.TWO_LINK, "tip")
        first = step(ros, positions, "JacobianPseudoinverse", 0.5, 0.3)
        step(ros, {"shoulder": 2.0, "elbow": -1.0}, "JacobianTranspose", 0.9, 0.0)
        again = step(ros, positions, "JacobianPseudoinverse", 0.5, 0.3)
        rotated = step(ros, positions, "JacobianPseudoinverse", 0.5, 0.3, endeffector_pose=support.pose(TARGET, (0.0, 0.0, 1.0, 0.0)))
    assert first == again == rotated, (first, again, rotated)
