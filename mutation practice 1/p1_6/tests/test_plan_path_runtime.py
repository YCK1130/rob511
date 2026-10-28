import support
from rosbridge_client import Rosbridge


def test_plan_path_publishes_four_connected_path_on_corridor_map():
    with Rosbridge() as mapper:
        support.publish_map(mapper, support.corridor_map())
    with Rosbridge() as ros:
        ros.subscribe("/path", "nav_msgs/Path")
        reply = ros.call_service("/plan_path", support.plan_request((0.5, 0.5), (3.5, 3.5)))
        published = ros.next_message("/path")
    assert reply["result"] is True, reply
    plan = reply["values"]["plan"]
    path = support.poses_xy(plan)
    assert path[0] == (0.5, 0.5) and path[-1] == (3.5, 3.5) and len(path) == 7, path
    for a, b in zip(path, path[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1.0, path
    assert (2.5, 1.5) not in path and (2.5, 3.5) not in path, path
    assert published == plan, (published, plan)


def test_failed_plan_does_not_publish_path():
    with Rosbridge() as mapper:
        support.publish_map(mapper, support.corridor_map())
    with Rosbridge() as ros:
        ros.subscribe("/path", "nav_msgs/Path")
        blocked = ros.call_service("/plan_path", support.plan_request((0.5, 0.5), (2.5, 1.5)))
        outside = ros.call_service("/plan_path", support.plan_request((0.5, 0.5), (-500.0, -500.0)))
        no_goal = ros.call_service("/plan_path", {"start": support.pose(0.5, 0.5), "tolerance": 0.0})
        assert support.nothing_arrives(ros, lambda m: m.get("op") == "publish" and m.get("topic") == "/path")
    for failure in (blocked, outside, no_goal):
        assert failure["result"] is False and failure["status"], failure
    assert blocked["status"] == "goal is blocked", blocked


def test_newer_map_replaces_older_map_and_invalid_map_clears_it():
    with Rosbridge() as mapper:
        support.publish_map(mapper, support.corridor_map())
        with Rosbridge() as ros:
            before = ros.call_service("/plan_path", support.plan_request((0.5, 0.5), (20.0, 20.0)))
            support.publish_map(mapper, support.map_message(1.0, 30, 30, 0.0, 0.0, [0] * 900))
            after = ros.call_service("/plan_path", support.plan_request((0.5, 0.5), (20.0, 20.0)))
            support.publish_map(mapper, support.map_message(0.5, 4, 3, -1.0, 2.0, [0, 0, 100, 0] + [0] * 8))
            shifted = ros.call_service("/plan_path", support.plan_request((-0.75, 2.25), (0.75, 2.25)))
            support.publish_map(mapper, support.map_message(1.0, 3, 3, 0.0, 0.0, [0] * 8))
            cleared = ros.call_service("/plan_path", support.plan_request((0.5, 0.5), (0.5, 0.5)))
    assert before["result"] is False and before["status"] == "goal is outside the map", before
    assert after["result"] is True and len(after["values"]["plan"]["poses"]) == 41, after["status"]
    assert shifted["result"] is True, shifted
    path = support.poses_xy(shifted["values"]["plan"])
    assert path[0] == (-0.75, 2.25) and path[-1] == (0.75, 2.25) and (0.25, 2.25) not in path, path
    assert cleared["result"] is False and cleared["status"] == "no map received yet", cleared
