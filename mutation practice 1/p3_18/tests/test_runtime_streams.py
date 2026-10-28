import math
import threading
import time

import support
from rosbridge_client import Rosbridge
from urdf_fk.msgs import pose_message
from urdf_fk.transform import IDENTITY, Quat, Transform, Vec3

BIG_TEXT = '<link name="a&amp;b"/>\n\t\U0001F916' * (1200000 // 30)


def test_periodic_publication_and_late_subscribers():
    with Rosbridge() as loader:
        support.load_robot(loader, support.SPIN_ARM)
    time.sleep(0.3)
    for topic, entries in (("/tf", 1), ("/xform_world", 2)):
        with Rosbridge() as late:
            late.subscribe(topic, "x")
            started = time.monotonic()
            first = late.next_message(topic)
            waited = time.monotonic() - started
            support.listen(late, 2.0)
            stream = support.take(late, topic)
        assert waited < 0.25, (topic, waited)
        assert len(first["transforms"]) == entries, first
        assert len(stream) >= 10, (topic, len(stream))
        assert all(len(message["transforms"]) == entries for message in stream), topic


def test_global_pose_is_composed_into_every_link():
    global_pose = Transform(Vec3(3.0, -1.0, 0.5), Quat.from_rpy(0.1, 0.2, 0.9))
    with Rosbridge() as ros:
        ros.subscribe("/xform_world", "x")
        support.load_robot(ros, support.SPIN_ARM)
        support.publish_joint_states(ros, 77, [("spin", 0.5)])
        support.next_with_stamp(ros, "/xform_world", 77)
        ros.advertise("/global_pose", "geometry_msgs/Pose")
        try:
            ros.publish("/global_pose", pose_message(global_pose))
            world = support.world_matrices(support.fresh(ros, "/xform_world", settle=0.3))
            ros.publish("/global_pose", {"position": "bad"})
            unchanged = support.world_matrices(support.fresh(ros, "/xform_world", settle=0.3))
        finally:
            ros.publish("/global_pose", pose_message(IDENTITY))
            support.listen(ros, 0.2)
    tip_local = Transform(Vec3(1.0, 0.0, 0.0), Quat.from_axis_angle(Vec3(0.0, 0.0, 1.0), 0.5))
    for name, expected in (("base", global_pose), ("tip", global_pose.compose(tip_local))):
        assert support.close_lists(world[name], expected.to_column_major()), (name, world[name])
        assert support.close_lists(unchanged[name], expected.to_column_major()), name


def test_lines_over_one_mebibyte_round_trip():
    with Rosbridge(timeout=10) as listener, Rosbridge(timeout=10) as talker, Rosbridge(timeout=10) as provider:
        listener.subscribe("/big_text", "std_msgs/String")
        talker.advertise("/big_text", "std_msgs/String")
        talker.publish("/big_text", {"data": BIG_TEXT})
        assert listener.next_message("/big_text", timeout=10) == {"data": BIG_TEXT}

        provider.send({"op": "advertise_service", "service": "/big_echo", "type": "x", "id": "adv"})
        provider.wait_for(lambda message: message.get("id") == "adv")

        def echo():
            call = provider.wait_for(lambda message: message.get("op") == "call_service", 10)
            provider.send({"op": "service_response", "service": "/big_echo", "id": call["id"],
                           "values": call["args"], "result": True, "status": ""})

        responder = threading.Thread(target=echo)
        responder.start()
        reply = talker.call_service("/big_echo", {"value": BIG_TEXT}, timeout=10)
        responder.join(10)
        assert reply["result"] is True and reply["values"]["value"] == BIG_TEXT

    body = '<robot name="big"><link name="l0"/>'
    for index in range(1, 401):
        body += ('<link name="l{0}"><visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual></link>'
                 '<joint name="j{0}" type="continuous"><parent link="l{1}"/><child link="l{0}"/>'
                 '<origin xyz="0.01 0 0" rpy="0 0 0.001"/><axis xyz="0 0 1"/></joint>').format(index, index - 1)
    padding = 1000000 - len(body) - 200
    body += "<gazebo><![CDATA[{}]]></gazebo></robot>".format("<x/>&amp;" * (padding // 9))
    assert len(body) > 990000
    with Rosbridge(timeout=10) as ros:
        ros.subscribe("/xform_world", "x")
        status = support.load_robot(ros, body)
        world = support.world_matrices(support.fresh(ros, "/xform_world"))
    assert status["accepted"] is True, status
    expected = IDENTITY
    for _ in range(400):
        expected = expected.compose(Transform.from_xyz_rpy(Vec3(0.01, 0.0, 0.0), Vec3(0.0, 0.0, 0.001)))
    assert len(world) == 401 and support.close_lists(world["l400"], expected.to_column_major()), world.get("l400")
