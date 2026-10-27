import time

import support
from rosbridge_client import Rosbridge


def stamp_seconds(message):
    stamp = message["header"]["stamp"]
    return stamp["sec"] + stamp["nanosec"] * 1e-9


def test_integration_step_over_rosbridge():
    with Rosbridge() as ros:
        reply = ros.call_service("/arm_sim/integration_step", {
            "function": "t", "x0": 1.0, "xdot0": 2.0, "dt": 0.5, "steps": 2, "integrator": "euler"})
        bad = ros.call_service("/arm_sim/integration_step", {"function": "t +", "dt": 0.5, "steps": 1, "integrator": "euler"})
    assert reply["result"] is True, reply
    values = reply["values"]
    assert values["times"] == [0, 0.5, 1.0] and values["positions"] == [1, 2.0, 3.0], values
    assert values["velocities"] == [2, 2.0, 2.25], values
    assert bad["result"] is False and bad["status"], bad


def test_joint_states_follow_simulation_time_pause_and_reset():
    with Rosbridge() as ros:
        links = support.runtime_links(ros)
        ros.call_service("/arm_sim/pause", {"data": False})
        ros.subscribe("/joint_states", "sensor_msgs/JointState")
        first = ros.next_message("/joint_states")
        started = time.monotonic()
        support.drain(ros, 1.0)
        streamed = support.take(ros, "/joint_states")
        elapsed = time.monotonic() - started
        latest = streamed[-1]
        count = len(streamed)
        assert first["name"] == ["joint{}".format(i + 1) for i in range(links)], first
        assert all(len(first[field]) == links for field in ("position", "velocity", "effort")), first
        assert count >= 20, count
        advanced = stamp_seconds(latest) - stamp_seconds(first)
        assert abs(advanced - elapsed) < 0.3, (advanced, elapsed)

        assert ros.call_service("/arm_sim/pause", {"data": True})["values"] == {"paused": True}
        support.latest(ros, "/joint_states")
        support.drain(ros, 0.3)
        frozen = support.take(ros, "/joint_states")
        assert len(frozen) >= 5 and all(message == frozen[0] for message in frozen), frozen[:2]
        reset = ros.call_service("/arm_sim/reset", {})
        assert reset["values"] == {"position": [0.0] * links, "velocity": [0.0] * links}, reset
        after = support.latest(ros, "/joint_states", settle=0.05)
        assert stamp_seconds(after) == 0.0 and after["position"] == [0.0] * links, after
        assert ros.call_service("/arm_sim/pause", {"data": "no"})["result"] is False
        assert ros.call_service("/arm_sim/pause", {"data": False})["values"] == {"paused": False}


def test_joint_trajectory_drives_arm_to_setpoint_under_pid():
    with Rosbridge() as ros:
        links = support.runtime_links(ros)
        target = [0.6, -0.4, 0.3][:links]
        ros.call_service("/arm_sim/pause", {"data": False})
        ros.call_service("/arm_sim/reset", {})
        assert ros.call_service("/pid_controller/enable", {"data": True})["values"] == {"enabled": True}
        ros.advertise("/joint_trajectory", "trajectory_msgs/JointTrajectory")
        ros.publish("/joint_trajectory", {
            "joint_names": ["joint{}".format(i + 1) for i in range(links)],
            "points": [{"positions": [9.0] * links}, {"positions": target, "velocities": [0.0] * links}],
        })
        ros.subscribe("/joint_states", "sensor_msgs/JointState")
        support.drain(ros, 4.0)
        settled = support.latest(ros, "/joint_states")
        ros.call_service("/arm_sim/reset", {})
    assert all(abs(q - t) < 0.03 for q, t in zip(settled["position"], target)), settled
    assert all(abs(v) < 0.05 for v in settled["velocity"]), settled
    assert any(abs(e) > 1.0 for e in settled["effort"]), settled
