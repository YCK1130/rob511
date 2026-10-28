import math

import support
from rosbridge_client import Rosbridge

from urdf_fk.kinematics import link_poses
from urdf_fk.lib import wire
from urdf_fk.msgs import parse_tf
from urdf_fk.urdf import parse_robot


def assert_world_matches_fk(urdf, message, positions):
    robot = parse_robot(urdf)
    expected = link_poses(robot, positions)
    world = support.world_matrices(message)
    assert len(world) == len(robot.links), sorted(world)
    for name, matrix in world.items():
        wanted = expected[robot.link_id(name)].to_column_major()
        assert support.close_lists(matrix, wanted), (name, matrix, wanted)


def subscribed():
    ros = Rosbridge()
    ros.subscribe("/tf", "tf/tfMessage")
    ros.subscribe("/xform_world", "xform_world/MatrixTransformArray")
    return ros


def test_moving_joints_match_fk_with_verbatim_stamps():
    with subscribed() as ros:
        support.load_robot(ros, support.MIXED)
        joints = [("lift", 0.7), ("swing", -1.3), ("spin", 6.2)]
        support.publish_joint_states(ros, 1001, joints)
        tf = support.next_with_stamp(ros, "/tf", 1001)
        world = support.next_with_stamp(ros, "/xform_world", 1001)
    assert (
        wire.encode(tf["transforms"][0]["header"]["stamp"])
        == '{"sec":1001,"nanosec":42}'
    ), tf["transforms"][0]
    lift = [edge for edge in parse_tf(tf)[1] if edge.child == "slide"][0]
    assert (
        abs(lift.transform.translation.y - 1.4) < 1e-9
        and abs(lift.transform.translation.z - 0.3) < 1e-9
    ), lift
    assert world["transforms"][0]["header"]["stamp"] == {"sec": 1001, "nanosec": 42}
    assert_world_matches_fk(support.MIXED, world, dict(joints))


def test_each_joint_state_replaces_the_last_and_unknown_names_are_ignored():
    with subscribed() as ros:
        support.load_robot(ros, support.MIXED)
        support.publish_joint_states(
            ros, 1, [("lift", 0.5), ("swing", 1.0), ("spin", 2.0)]
        )
        support.next_with_stamp(ros, "/xform_world", 1)
        partial = [("swing", -0.4), ("ghost", 9.0), ("tool_mount", 3.0)]
        support.publish_joint_states(ros, 2, partial)
        support.publish_joint_states(ros, 2, partial)
        world = support.next_with_stamp(ros, "/xform_world", 2)
    assert_world_matches_fk(support.MIXED, world, {"swing": -0.4})


def test_fetch_world_transforms_match_fk_at_configurations_within_limits():
    urdf = support.fetch_urdf()
    robot = parse_robot(urdf)
    seed = 0x5EED
    mask = (1 << 64) - 1

    def unit():
        nonlocal seed
        seed = (seed * 6364136223846793005 + 1442695040888963407) & mask
        return (seed >> 11) / float(1 << 53)

    with subscribed() as ros:
        status = support.load_robot(ros, urdf)
        assert status["accepted"] is True, status
        assert len(parse_tf(support.fresh(ros, "/tf"))[1]) == 25
        for trial in range(5):
            joints = []
            for joint in robot.movable_joints():
                if joint.kind == "continuous":
                    q = (unit() * 2.0 - 1.0) * 2.0 * math.pi
                else:
                    q = joint.limit.lower + unit() * (
                        joint.limit.upper - joint.limit.lower
                    )
                joints.append((joint.name, q))
            sec = 500 + trial
            support.publish_joint_states(ros, sec, joints)
            assert_world_matches_fk(
                urdf, support.next_with_stamp(ros, "/xform_world", sec), dict(joints)
            )


if __name__ == "__main__":
    test_moving_joints_match_fk_with_verbatim_stamps()
    test_fetch_world_transforms_match_fk_at_configurations_within_limits()
