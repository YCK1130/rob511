import math

import support
from rosbridge_client import Rosbridge
from urdf_fk.lib import wire
from urdf_fk.msgs import parse_tf
from urdf_fk.transform import IDENTITY, Quat, Transform, Vec3

OTHER_ROBOT = '''<robot><link name="chassis"/><link name="mast"/>
  <joint name="mast_mount" type="fixed"><parent link="chassis"/><child link="mast"/><origin xyz="0 0 2"/></joint></robot>'''


def subscribed():
    ros = Rosbridge()
    ros.subscribe("/tf", "tf/tfMessage")
    ros.subscribe("/xform_world", "xform_world/MatrixTransformArray")
    return ros


def test_param_server_versions_and_bad_names():
    with Rosbridge() as ros:
        first = ros.call_service("/param_server/set_param", {"name": "alpha", "value": {"k": [1, 2]}})
        second = ros.call_service("/param_server/set_param", {"name": "alpha", "value": "x"})
        got = ros.call_service("/param_server/get_param", {"name": "alpha"})
        missing = ros.call_service("/param_server/get_param", {"name": "never_set_anywhere"})
        bad = ros.call_service("/param_server/set_param", {"name": 7, "value": 1})
    assert second["values"]["version"] == first["values"]["version"] + 1, (first, second)
    assert got["result"] is True and got["values"] == {"value": "x", "version": second["values"]["version"]}, got
    assert missing["result"] is False and missing["values"] == {"value": None, "version": 0}, missing
    assert bad["result"] is False and bad["status"], bad


def test_zero_configuration_fk_and_description_status():
    with subscribed() as ros:
        status = support.load_robot(ros, support.TWO_LINK_ARM)
        support.publish_joint_states(ros, 0, [])
        tf = support.fresh(ros, "/tf")
        world = support.world_matrices(support.fresh(ros, "/xform_world"))
    assert status["accepted"] is True and status["root_link"] == "base_link" and status["error"] == "", status
    assert status["loaded_version"] == status["version"], status
    edges = parse_tf(tf)[1]
    assert sorted((edge.parent, edge.child) for edge in edges) == [("base_link", "upper_arm"), ("upper_arm", "forearm")]
    elbow = [edge for edge in edges if edge.child == "forearm"][0]
    expected_elbow = Transform(Vec3(0.5, 0.0, 0.0), Quat.from_rpy(0.0, math.pi / 2, 0.0))
    assert support.close_lists(elbow.transform.to_column_major(), expected_elbow.to_column_major()), elbow
    assert sorted(world) == ["base_link", "forearm", "upper_arm"], world
    assert support.close_lists(world["base_link"], IDENTITY.to_column_major())
    expected_forearm = Transform(Vec3(0.5, 0.0, 0.1), Quat.from_rpy(0.0, math.pi / 2, 0.0))
    assert support.close_lists(world["forearm"], expected_forearm.to_column_major()), world["forearm"]


def test_rejected_description_keeps_previous_robot_and_accepted_reload_replaces_it():
    with subscribed() as ros:
        accepted = support.load_robot(ros, support.TWO_LINK_ARM)
        for bad in ["<robot><link/></robot>", "not xml", 3]:
            status = support.wait_for_status(ros, support.set_description(ros, bad))
            assert status["accepted"] is False and status["error"], status
            assert status["loaded_version"] == accepted["version"] and status["root_link"] == "base_link", status
        assert len(parse_tf(support.fresh(ros, "/tf"))[1]) == 2
        reloaded = support.load_robot(ros, OTHER_ROBOT)
        assert reloaded["root_link"] == "chassis" and reloaded["accepted"] is True, reloaded
        support.take(ros, "/tf")
        support.listen(ros, 0.3)
        tfs = support.take(ros, "/tf")
        assert tfs and all([edge.child for edge in parse_tf(tf)[1]] == ["mast"] for tf in tfs), tfs
        assert sorted(support.world_matrices(support.fresh(ros, "/xform_world"))) == ["chassis", "mast"]
