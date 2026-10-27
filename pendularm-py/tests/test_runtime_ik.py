import support
from pendularm.ik import forward_kinematics
from rosbridge_client import Rosbridge


def is_publish(topic):
    return lambda message: message.get("op") == "publish" and message.get("topic") == topic


def test_ik_solve_reads_fresh_link_lengths():
    with Rosbridge() as ros:
        links = support.runtime_links(ros)
        request = {"x": 1.2, "y": 1.4, "phi": 0.5}
        solved = ros.call_service("/ik/solve", request)
        try:
            shrunk_lengths = [0.5] * links
            assert ros.call_service("/arm_sim/set_params", {"lengths": shrunk_lengths})["result"] is True
            shrunk = ros.call_service("/ik/solve", request)
        finally:
            ros.call_service("/arm_sim/set_params", {"lengths": [1.0] * links})
        bad = [ros.call_service("/ik/solve", args) for args in ({"y": 1}, {"x": "1", "y": 0}, {"x": 9, "y": 0})]
    assert solved["result"] is True, solved
    x, y = forward_kinematics([1.0] * links, solved["values"]["positions"])
    assert abs(x - 1.2) < 1e-9 and abs(y - 1.4) < 1e-9, (x, y)
    if links == 3:
        assert abs(sum(solved["values"]["positions"]) - 0.5) < 1e-9, solved
    assert shrunk["result"] is False and shrunk["status"], "the shrunk arm can no longer reach"
    for reply in bad:
        assert reply["result"] is False and reply["status"], reply


def test_ik_action_goal_is_commanded_preempted_reached_and_cancelled():
    with Rosbridge() as ros:
        ros.call_service("/arm_sim/pause", {"data": False})
        for topic in ("/ik_action/feedback", "/ik_action/result", "/joint_trajectory"):
            ros.subscribe(topic, "x")
        assert ros.call_service("/pid_controller/enable", {"data": True})["result"] is True
        first = ros.call_service("/ik_action/send_goal", {"x": 1.5, "y": 0.5, "epsilon": 0.05})
        assert first["result"] is True, first
        assert support.take(ros, "/joint_trajectory"), "the target is commanded before the call returns"
        unreachable = ros.call_service("/ik_action/send_goal", {"x": 50, "y": 0})
        assert unreachable["result"] is False and unreachable["status"], unreachable
        ros.pending.clear()
        second = ros.call_service("/ik_action/send_goal", {"x": 0.5, "y": 1.0, "epsilon": 0.05})
        preempted = support.take(ros, "/ik_action/result")
        assert len(preempted) == 1, preempted
        assert preempted[0]["goal_id"] == first["values"]["goal_id"] and preempted[0]["outcome"] == "preempted", preempted
        second_id = second["values"]["goal_id"]
        feedback = ros.next_message("/ik_action/feedback", timeout=2, match=lambda msg: msg["goal_id"] == second_id)
        assert feedback["target"] == {"x": 0.5, "y": 1.0} and "distance_remaining" in feedback, feedback
        reached = ros.next_message("/ik_action/result", timeout=6, match=lambda msg: msg["goal_id"] == second_id)
        assert reached["outcome"] == "reached", reached
        assert reached["final_distance"] <= 0.05, reached
        assert ros.call_service("/ik_action/cancel_goal", {})["result"] is False, "nothing left to cancel"
        third = ros.call_service("/ik_action/send_goal", {"x": 1.0, "y": 1.0})
        assert ros.call_service("/ik_action/cancel_goal", {"goal_id": "goal-999"})["result"] is False
        cancelled = ros.call_service("/ik_action/cancel_goal", {"goal_id": third["values"]["goal_id"]})
        assert cancelled["result"] is True, cancelled
        last = ros.next_message("/ik_action/result", match=lambda msg: msg["goal_id"] == third["values"]["goal_id"])
        assert last["outcome"] == "preempted", last


def last_status(ros):
    statuses = support.take(ros, "/ik_trial/status")
    assert statuses, "no /ik_trial/status was published"
    return statuses[-1]


def test_ik_trial_runs_through_ik_action_and_ends_on_time():
    with Rosbridge() as ros:
        links = support.runtime_links(ros)
        ros.call_service("/arm_sim/pause", {"data": False})
        ros.subscribe("/ik_trial/status", "x")
        ros.call_service("/ik_trial/stop", {})
        assert ros.call_service("/ik_trial/skip", {})["result"] is False, "no trial yet"
        assert ros.call_service("/ik_trial/start", {"duration": 0})["result"] is False
        assert ros.call_service("/pid_controller/enable", {"data": True})["result"] is True
        assert ros.call_service("/ik_trial/start", {"duration": 3, "epsilon": 0.05, "success_hold": 0.1})["result"] is True
        support.drain(ros, 0.5)
        running = last_status(ros)
        assert running["running"] is True and running["action_status"] == "active", running
        assert len(running["desired_positions"]) == links and ("phi" in running["target"]) == (links == 3), running
        assert ros.call_service("/ik_trial/skip", {})["result"] is True
        support.drain(ros, 3.0)
        ended = last_status(ros)
        assert ended["running"] is False and ended["action_status"] == "idle", ended
        assert (ended["target"], ended["error"], ended["desired_positions"]) == (None, None, None), ended
        assert ros.call_service("/ik_trial/stop", {})["result"] is False, "nothing left to stop"
        assert ros.call_service("/ik_action/cancel_goal", {})["result"] is False, "the last goal was cancelled"


def test_ik_trial_stop_abandons_goal_in_flight():
    with Rosbridge() as ros:
        ros.subscribe("/ik_trial/status", "x")
        assert ros.call_service("/ik_trial/start", {})["result"] is True
        assert ros.call_service("/ik_trial/stop", {})["result"] is True
        assert ros.call_service("/ik_action/cancel_goal", {})["result"] is False, "stop cancelled the goal"
        ros.pending.clear()
        support.drain(ros, 0.3)
        stopped = last_status(ros)
    assert stopped["running"] is False and stopped["target"] is None, stopped
