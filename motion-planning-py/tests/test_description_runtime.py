import support


def test_param_server_stores_values_exactly_and_counts_versions_per_name():
    with support.connect() as ros:
        first = ros.call_service(support.SET_PARAM, {"name": "mp_test_value", "value": {"nested": [1, None, "<robot>"]}})
        second = ros.call_service(support.SET_PARAM, {"name": "mp_test_value", "value": [2.5]})
        got = ros.call_service(support.GET_PARAM, {"name": "mp_test_value"})
        missing = ros.call_service(support.GET_PARAM, {"name": "mp_test_never_set"})
        nameless = ros.call_service(support.SET_PARAM, {"value": 1})
    assert second["values"]["version"] == first["values"]["version"] + 1, (first, second)
    assert got["result"] is True and got["values"] == {"value": [2.5], "version": second["values"]["version"]}, got
    assert missing["result"] is False and missing["status"] and missing["values"] == {"value": None, "version": 0}, missing
    assert nameless["result"] is False and nameless["status"], nameless


def test_invalid_descriptions_are_rejected_until_a_valid_one_arrives():
    probe = {"configuration": support.configuration({}), "scene": support.scene()}
    broken_robots = [
        "<robot><link name='a'/>", 42, "  ", "<robot><link name='a'/><link name='b'/></robot>",
        "<robot><link name='a'/><link name='b'/><joint name='j' type='revolute'><parent link='a'/><child link='b'/></joint></robot>",
        "<robot><link name='a'><collision><geometry><cylinder radius='1_000' length='1'/></geometry></collision></link></robot>",
        "<robot><link name='a'><collision><geometry><sphere radius='two'/></geometry></collision></link></robot>",
        "<robot><link name='a'><visual><geometry><capsule radius='1'/></geometry></visual></link></robot>",
    ]
    with support.connect() as ros:
        never = ros.call_service(support.GET_PARAM, {"name": "robot_description"})
        if never["result"] is False:
            reply = ros.call_service(support.PLAN_MOTION, {"start": probe["configuration"], "goal": probe["configuration"], "scene": probe["scene"]})
            assert reply["result"] is False and reply["values"]["description_version"] == 0, reply
        support.load(ros, support.ONE_JOINT)
        for broken in broken_robots:
            version = support.set_description(ros, broken)
            reply = support.call_for_version(ros, support.CHECK, probe, version)
            assert reply["result"] is False and reply["status"], (broken, reply)
        accepted = """<?xml version="1.0"?><!-- c --><robot xmlns:xacro="x"><joint name="j" type="fixed"><parent link="a"/><child link="b"/>
            <axis xyz="0 0 0"/></joint><link name="b"><visual><geometry><mesh filename="m.stl"/></geometry></visual></link><link name='a'/></robot>"""
        version = support.set_description(ros, accepted)
        reply = support.call_for_version(ros, support.CHECK, probe, version)
    assert reply["result"] is True and reply["values"]["valid"] is True, reply


def test_reloading_a_robot_with_the_same_joint_names_plans_for_the_new_one():
    world = support.scene([((1.5, 0.0, 0.0), 0.2)])
    start, goal = {"shoulder": 0.0, "elbow": 0.0}, {"shoulder": 0.5, "elbow": 0.0}
    args = {"start": support.configuration(start), "goal": support.configuration(goal), "scene": world, "base_dofs": False, "max_iterations": 2000}
    with support.connect() as ros:
        version = support.set_description(ros, support.PLANAR_ARM)
        long_arm = support.call_for_version(ros, support.PLAN_MOTION, args, version)
        assert long_arm["values"]["found"] is False, long_arm
        short = support.planar_arm(upper=0.6, fore=0.5)
        version = support.set_description(ros, short)
        short_arm = support.call_for_version(ros, support.PLAN_MOTION, args, version)
    support.check_trajectory(support.ReferenceModel(short), short_arm, start, goal, world)


def test_large_descriptions_and_long_trajectories_cross_the_gateway():
    bulky = support.bulky_robot(200 * 1024)
    assert len(bulky) > 64 * 1024
    world = support.scene()
    with support.connect() as ros:
        support.load(ros, bulky)
        echoed = ros.call_service(support.GET_PARAM, {"name": "robot_description"})
        assert echoed["values"]["value"] == bulky
        reply = support.plan(ros, {"hinge": -2.9}, {"hinge": 2.9}, world)
    names, points = support.check_trajectory(support.ReferenceModel(bulky), reply, {"hinge": -2.9}, {"hinge": 2.9}, world)
    assert len(points) >= 100, len(points)
