import math

import support


def jacobian(ros, positions, endeffector):
    reply = ros.call_service(support.JACOBIAN, {"joint_state": support.joint_state(positions), "endeffector_frame": endeffector})
    assert reply["result"] is True, reply
    return reply["values"]


def assert_matches_reference(urdf, endeffector, positions, tolerance=1e-5):
    reference = support.ReferenceRobot(urdf)
    with support.connect() as ros:
        support.load(ros, urdf, endeffector)
        values = jacobian(ros, positions, endeffector)
    assert values["joint_names"] == reference.movable(endeffector), values
    expected = reference.numeric_jacobian(endeffector, positions)
    assert len(values["jacobian"]) == len(expected), values
    for name, got, want in zip(values["joint_names"], values["jacobian"], expected):
        assert support.close(got, want, tolerance), (name, got, want)


def test_worked_two_link_example():
    with support.connect() as ros:
        version = support.load(ros, support.TWO_LINK, "tip")
        values = jacobian(ros, {"shoulder": 0.0, "elbow": math.pi / 2}, "tip")
    assert values["description_version"] >= version, values
    assert values["joint_names"] == ["shoulder", "elbow"], values
    for got, want in zip(values["jacobian"], [[-1, 1, 0, 0, 0, 1], [-1, 0, 0, 0, 0, 1]]):
        assert support.close(got, want, 1e-9), values


def test_chains_skip_other_branches_and_fixed_joints():
    with support.connect() as ros:
        support.load(ros, support.TWIN_ARMS, "left_hand")
        left = jacobian(ros, {}, "left_hand")
        right = jacobian(ros, {}, "right_hand")
        torso = jacobian(ros, {}, "torso")
    assert left["joint_names"] == ["lift", "left_shoulder", "left_elbow"], left
    assert right["joint_names"] == ["lift", "right_shoulder"], right
    assert torso["joint_names"] == ["lift"], torso
    assert support.close(torso["jacobian"][0], [0, 2, 0, 0, 0, 0], 1e-9), torso


def test_spatial_rows_with_prismatic_and_non_unit_axes_use_positions_exactly():
    positions = {"lift": 0.9, "left_shoulder": -2.7, "left_elbow": 7.5, "right_shoulder": 1.0, "ghost": 3.0}
    assert_matches_reference(support.TWIN_ARMS, "left_hand", positions)


def test_long_chain_with_partial_joint_state_matches_finite_differences():
    positions = {"joint0": 0.4, "joint2": -1.1, "joint3": 0.8, "joint5": 2.2, "joint7": -0.6}
    assert_matches_reference(support.EIGHT_DOF, "tool", positions)


def test_fetch_gripper_rows_match_finite_differences():
    positions = {"torso_lift_joint": 0.2, "shoulder_pan_joint": 0.5, "shoulder_lift_joint": -0.4, "upperarm_roll_joint": 1.2,
                 "elbow_flex_joint": 1.1, "forearm_roll_joint": -0.7, "wrist_flex_joint": 0.9, "wrist_roll_joint": 0.3,
                 "head_pan_joint": 1.0}
    assert_matches_reference(support.fetch_urdf(), "gripper_link", positions)


def test_description_near_one_mebibyte_is_answered():
    urdf = support.bulky_robot(1000 * 1024)
    request = {"joint_state": support.joint_state({"hinge": 0.5}), "endeffector_frame": "tip"}
    with support.connect() as ros:
        version = support.set_description(ros, urdf)
        reply = support.call_for_version(ros, support.JACOBIAN, request, version)
    assert reply["result"] is True and reply["values"]["description_version"] == version, reply
    assert reply["values"]["joint_names"] == ["hinge"], reply
    assert support.close(reply["values"]["jacobian"][0], [0, 0, 0, 0, 0, 1], 1e-9), reply
