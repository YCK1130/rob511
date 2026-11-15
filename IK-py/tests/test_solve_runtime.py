import time

import support

LIMITED = support.serial_arm(["0 0 1", "0 0 1"], "limited", lower=-0.5, upper=0.5, offset="1 0 0", rpy="0 0 0")


def solve(ros, args):
    reply = ros.call_service(support.SOLVE, args, timeout=30.0)
    assert "configuration_solution" in reply["values"], reply
    assert reply["result"] is reply["values"]["converged"], reply
    return reply


def assert_honest(reference, endeffector, reply, target, quaternion=None):
    positions = support.solution_positions(reply)
    error = reply["values"]["final_error"]
    assert abs(error["position"] - reference.position_error(endeffector, positions, target)) < 1e-6, reply
    if quaternion is None:
        assert error["orientation"] is None, reply
    else:
        assert abs(error["orientation"] - reference.orientation_error(endeffector, positions, quaternion)) < 1e-6, reply
    for name, (lower, upper) in reference.limits(endeffector).items():
        assert lower - 1e-9 <= positions[name] <= upper + 1e-9, (name, positions[name], reply)
    return positions


def test_reachable_targets_converge_with_both_methods():
    reference = support.ReferenceRobot(support.SEVEN_DOF)
    goal = {"joint{}".format(index): 0.3 - 0.1 * index for index in range(7)}
    target = reference.point("tool", goal)
    start = {name: value + 0.25 for name, value in goal.items()}
    with support.connect() as ros:
        support.load(ros, support.SEVEN_DOF, "tool")
        for method, step_length, damping in (("JacobianTranspose", 0.5, 0.0), ("JacobianPseudoinverse", 0.5, 0.0), ("JacobianPseudoinverse", 1.0, 0.1)):
            reply = solve(ros, support.solve_args(start, "tool", support.pose(target), method, step_length, damping))
            assert reply["values"]["converged"] is True, (method, reply)
            assert_honest(reference, "tool", reply, target)
            assert reply["values"]["final_error"]["position"] < 1e-4, reply


def test_unreachable_target_is_reported_honestly_within_limits():
    reference = support.ReferenceRobot(support.TWO_LINK)
    target = (3.0, 1.0, 0.5)
    with support.connect() as ros:
        support.load(ros, support.TWO_LINK, "tip")
        reply = solve(ros, support.solve_args({"shoulder": 0.2, "elbow": 0.4}, "tip", support.pose(target), "JacobianPseudoinverse", 0.5, 0.1, max_iterations=300))
    assert reply["result"] is False and reply["values"]["converged"] is False, reply
    assert reply["values"]["final_error"]["position"] > 1.0, reply
    assert_honest(reference, "tip", reply, target)


def test_targets_beyond_a_joint_limit_return_clamped_joints():
    reference = support.ReferenceRobot(LIMITED)
    target = reference.point("tool", {"joint0": 1.2, "joint1": 0.2})
    with support.connect() as ros:
        support.load(ros, LIMITED, "tool")
        for method in ("JacobianTranspose", "JacobianPseudoinverse"):
            reply = solve(ros, support.solve_args({"joint0": 0.1, "joint1": 0.1}, "tool", support.pose(target), method, 0.5, 0.05, max_iterations=500))
            assert reply["values"]["converged"] is False, reply
            positions = assert_honest(reference, "tool", reply, target)
            assert abs(positions["joint0"] - 0.5) < 1e-9, reply


def test_full_pose_solve_on_a_seven_joint_arm():
    reference = support.ReferenceRobot(support.SEVEN_DOF)
    goal = {"joint{}".format(index): 0.6 - 0.2 * index for index in range(7)}
    target = reference.point("tool", goal)
    quaternion = support.matrix_quaternion(reference.rotation("tool", goal))
    start = {name: value - 0.3 for name, value in goal.items()}
    with support.connect() as ros:
        support.load(ros, support.SEVEN_DOF, "tool")
        reply = solve(ros, support.solve_args(start, "tool", support.pose(target, quaternion), "JacobianPseudoinverse", 1.0, 0.05, position_only=False))
    assert reply["values"]["converged"] is True, reply
    assert_honest(reference, "tool", reply, target, quaternion)
    assert reply["values"]["final_error"]["orientation"] < 1e-3, reply


def test_full_pose_solve_on_fetch_respects_its_limits():
    urdf = support.fetch_urdf()
    reference = support.ReferenceRobot(urdf)
    goal = {"torso_lift_joint": 0.15, "shoulder_pan_joint": 0.4, "shoulder_lift_joint": -0.3, "upperarm_roll_joint": 0.8,
            "elbow_flex_joint": 1.0, "forearm_roll_joint": -0.5, "wrist_flex_joint": 0.7, "wrist_roll_joint": 0.2}
    target = reference.point("gripper_link", goal)
    quaternion = support.matrix_quaternion(reference.rotation("gripper_link", goal))
    start = {name: value * 0.6 for name, value in goal.items()}
    with support.connect() as ros:
        support.load(ros, urdf, "gripper_link")
        reply = solve(ros, support.solve_args(start, "gripper_link", support.pose(target, quaternion), "JacobianPseudoinverse", 0.8, 0.05, position_only=False))
    assert reply["values"]["converged"] is True, reply
    assert_honest(reference, "gripper_link", reply, target, quaternion)


def test_a_reloaded_robot_is_the_one_solved_for():
    longer = support.TWO_LINK.replace('<origin xyz="1 0 0"/></joint>\n</robot>', '<origin xyz="2 0 0"/></joint>\n</robot>')
    reference = support.ReferenceRobot(longer)
    target = (2.5, 1.0, 0.0)
    with support.connect() as ros:
        support.load(ros, support.TWO_LINK, "tip")
        version = support.set_description(ros, longer)
        time.sleep(2.0)
        reply = solve(ros, support.solve_args({"shoulder": 0.1, "elbow": 0.5}, "tip", support.pose(target), "JacobianPseudoinverse", 0.5, 0.01))
    assert reply["values"]["description_version"] == version, reply
    assert reply["values"]["converged"] is True, reply
    assert_honest(reference, "tip", reply, target)
