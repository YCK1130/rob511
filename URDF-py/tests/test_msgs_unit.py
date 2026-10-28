import support
from urdf_fk.kinematics import Edge
from urdf_fk.lib import wire
from urdf_fk.msgs import (
    GLOBAL_FRAME, ZERO_STAMP, JointState, Stamp, joint_state_message, joint_trajectory_message, parse_joint_state,
    parse_joint_trajectory, parse_pose, parse_tf, pose_message, tf_message, xform_world_message,
)
from urdf_fk.transform import IDENTITY, Transform, Vec3


def round_trip(message):
    return wire.decode(wire.encode(message))


def test_message_shapes_and_round_trips():
    edges = [Edge("base", 'a"&<', Transform.from_xyz_rpy(Vec3(1.0, 2.0, 3.0), Vec3(0.1, 0.2, 0.3))), Edge('a"&<', "tip", IDENTITY)]
    assert wire.encode(tf_message(Stamp(12.0, 345.0), edges[1:])) == (
        '{"transforms":[{"header":{"stamp":{"sec":12,"nanosec":345},"frame_id":"a\\"&<"},"child_frame_id":"tip",'
        '"transform":{"translation":{"x":0,"y":0,"z":0},"rotation":{"x":0,"y":0,"z":0,"w":1}}}]}')
    stamp, parsed = parse_tf(round_trip(tf_message(Stamp(1700000000.0, 999999999.0), edges)))
    assert stamp == Stamp(1700000000.0, 999999999.0) and [edge.child for edge in parsed] == ['a"&<', "tip"]
    assert support.close_vectors(parsed[0].transform.translation, Vec3(1.0, 2.0, 3.0), 1e-12)
    assert parse_tf({"transforms": []}) == (ZERO_STAMP, [])
    assert parse_tf({"transforms": [{"header": {"frame_id": "a"}}]}) is None

    entry = xform_world_message(ZERO_STAMP, [("root", Transform(Vec3(4.0, 5.0, 6.0)))])["transforms"][0]
    assert entry["header"]["frame_id"] == GLOBAL_FRAME and entry["child_frame_id"] == "root"
    assert entry["matrix"] == [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 4.0, 5.0, 6.0, 1.0]

    pose = parse_pose(support.args('{"seq":3,"position":{"x":1,"y":2,"z":3},"orientation":{"x":0,"y":0,"z":0.7071067811865476,"w":0.7071067811865476}}'))
    assert support.close_vectors(pose.apply(Vec3(1.0, 0.0, 0.0)), Vec3(1.0, 3.0, 3.0), 1e-12)
    assert parse_pose(round_trip(pose_message(pose))).translation == pose.translation
    assert parse_pose(support.args('{"position":{"x":1}}')) is None

    state = parse_joint_state(support.args('{"header":{"stamp":{"sec":5,"nanosec":7},"frame_id":""},"name":["a","b","c"],"position":[0.5,-1,"x"]}'))
    assert state == JointState(Stamp(5.0, 7.0), [("a", 0.5), ("b", -1.0)]), state
    assert parse_joint_state(round_trip(joint_state_message(state))) == state
    assert parse_joint_state(support.args('{"name":["a"],"position":[1]}')).stamp == ZERO_STAMP

    targets = [("a", 0.5), ("b", -1.0)]
    assert parse_joint_trajectory(round_trip(joint_trajectory_message(targets))) == targets
    assert parse_joint_trajectory(support.args('{"joint_names":["a","b"],"points":[{"positions":[1,2]},{"positions":[3,"x"]}]}')) == [("a", 3.0)]
    assert parse_joint_trajectory(support.args('{"joint_names":["a"],"points":[]}')) is None
