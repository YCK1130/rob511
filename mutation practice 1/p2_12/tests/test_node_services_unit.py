import support
from pendularm import ik
from pendularm.arm import Arm
from pendularm.ik_action import IkAction
from pendularm.ik_trial import IkTrial
from pendularm.nodes.arm_sim_node import services as arm_services
from pendularm.nodes.ik_action_node import services as action_services
from pendularm.nodes.ik_node import services as ik_services
from pendularm.nodes.ik_trial_node import services as trial_services
from pendularm.rng import Rng


def call(arm, service, text):
    return arm_services.handle(arm, service, support.args(text))


def test_set_params_integrator_gains_and_effort_limit_apply_valid_fields_independently():
    arm = Arm(3)
    query = call(arm, "/arm_sim/set_params", "{}")
    assert query.result and query.values["gravity"] == 9.81 and len(query.values["masses"]) == 3, query
    mixed = call(arm, "/arm_sim/set_params", '{"gravity":"heavy","masses":[2,3,4],"lengths":[1,1]}')
    assert not mixed.result and mixed.status, mixed
    assert mixed.values == {"gravity": 9.81, "masses": [2.0, 3.0, 4.0], "lengths": [1.0, 1.0, 1.0]}, mixed.values
    for bad in ['{"gravity":-1}', '{"masses":[1,0,1]}', '{"lengths":[1,-2,1]}', '{"masses":"x"}']:
        assert not call(arm, "/arm_sim/set_params", bad).result, bad
    assert call(arm, "/arm_sim/set_params", '{"gravity":0,"lengths":[0.5,0.4,0.3]}').result
    assert (arm.params.gravity, arm.params.lengths, arm.params.masses) == (0.0, [0.5, 0.4, 0.3], [2.0, 3.0, 4.0])

    arm = Arm(2)
    assert call(arm, "/arm_sim/set_integrator", '{"method":"verlet","timestep":0.002}').result
    for bad in ['{"method":"leapfrog"}', '{"method":3}', '{"timestep":0}', '{"timestep":-0.1}']:
        reply = call(arm, "/arm_sim/set_integrator", bad)
        assert not reply.result and reply.values == {"method": "verlet", "timestep": 0.002}, (bad, reply)
    assert not call(arm, "/arm_sim/set_integrator", '{"method":"bogus","timestep":0.01}').result
    assert (arm.integrator, arm.timestep) == ("verlet", 0.01)
    assert call(arm, "/pid_controller/set_gains", '{"kp":[1,2],"ki":[3,4],"kd":[5,6]}').result
    partial = call(arm, "/pid_controller/set_gains", '{"kp":[7],"ki":[-1,1],"kd":[8,9]}')
    assert not partial.result and partial.status, partial
    assert partial.values == {"kp": [1.0, 2.0], "ki": [3.0, 4.0], "kd": [8.0, 9.0]}, partial.values
    assert call(arm, "/pid_controller/set_gains", "{}").result

    assert call(arm, "/arm_sim/set_effort_limit", "{}").values == {"max_effort": [None, None]}
    for bad in ['{"max_effort":[5]}', '{"max_effort":[5,0]}', '{"max_effort":"x"}']:
        assert not call(arm, "/arm_sim/set_effort_limit", bad).result, bad
    assert call(arm, "/arm_sim/set_effort_limit", '{"max_effort":[2.5,null]}').result
    arm.set_setpoint([3.0, 3.0])
    arm.pid.set_enabled(True)
    arm.advance()
    assert arm.effort[0] == 2.5 and abs(arm.effort[1]) > 2.5, arm.effort
    assert call(arm, "/arm_sim/set_effort_limit", '{"max_effort":null}').result and arm.effort_limit == [None, None]
    assert arm_services.handle(arm, "/not_mine", {}) is None


def test_enable_pause_reset_and_topic_messages():
    arm = Arm(3)
    fresh = arm_services.joint_states_message(arm)
    assert fresh["effort"] == [0.0] * 3 and fresh["name"] == ["joint1", "joint2", "joint3"], fresh
    assert call(arm, "/pid_controller/enable", '{"data":true}').values == {"enabled": True}
    assert not call(arm, "/pid_controller/enable", '{"data":"yes"}').result and arm.pid.enabled
    arm.run_for(1.25)
    stamp = arm_services.joint_states_message(arm)["header"]["stamp"]
    assert stamp["sec"] == 1 and abs(stamp["nanosec"] - 2.5e8) < 1e7, stamp
    assert call(arm, "/arm_sim/pause", '{"data":true}').values == {"paused": True}
    frozen = arm_services.joint_states_message(arm)
    arm.run_for(1.0)
    assert arm_services.joint_states_message(arm) == frozen, "a paused arm publishes a frozen snapshot"
    assert call(arm, "/arm_sim/pause", "{}").values == {"paused": True}
    reset = call(arm, "/arm_sim/reset", "{}")
    assert reset.values == {"position": [0.0] * 3, "velocity": [0.0] * 3}, reset
    assert arm_services.joint_states_message(arm)["header"]["stamp"]["sec"] == 0

    arm = Arm(2)
    arm.time = 2.5
    assert arm_services.parse_joint_state(arm_services.joint_states_message(arm)) == (arm.position, 2.5)
    arm_services.apply_joint_trajectory(arm, arm_services.joint_trajectory_message([0.3, -0.4]))
    assert (arm.setpoint, arm.setpoint_velocity) == ([0.3, -0.4], [0.0, 0.0])
    arm_services.apply_joint_trajectory(arm, support.args(
        '{"points":[{"positions":[9,9],"velocities":[9,9]},{"positions":[0.3,-0.5],"velocities":[0.1,0.2]}]}'))
    assert (arm.setpoint, arm.setpoint_velocity) == ([0.3, -0.5], [0.1, 0.2])
    arm_services.apply_joint_trajectory(arm, support.args('{"points":[{"positions":[1,2],"velocities":[1]}]}'))
    assert arm.setpoint_velocity == [0.0, 0.0]
    for message in ["{}", '{"points":[]}', '{"points":[{"positions":[5]}]}', '{"points":[{"positions":["a","b"]}]}']:
        arm_services.apply_joint_trajectory(arm, support.args(message))
        assert arm.setpoint == [1.0, 2.0], message


def test_ik_action_and_trial_service_contracts():
    lengths = [1.0, 1.0, 1.0]
    solved = ik_services.handle(lengths, support.args('{"x":1.2,"y":1.4,"phi":0.5}'))
    assert solved.result and solved.status == "", solved
    x, y = ik.forward_kinematics(lengths, solved.values["positions"])
    assert abs(x - 1.2) < 1e-9 and abs(y - 1.4) < 1e-9
    assert not ik_services.handle([0.5] * 3, support.args('{"x":1.2,"y":1.4,"phi":0.5}')).result
    for request in ['{"y":1}', '{"x":1}', '{"x":"1","y":0}', '{"x":1,"y":0,"phi":"up"}', '{"x":9,"y":0}']:
        reply = ik_services.handle(lengths, support.args(request))
        assert not reply.result and reply.status, request

    action = IkAction()
    positions = [0.0, 0.0, 0.0]
    request = action_services.parse_send_goal(support.args('{"x":1.5,"y":1.0,"phi":0.3,"epsilon":0.02,"success_hold":0.5}'))
    solution = ik.solve(lengths, request.target.x, request.target.y, request.target.phi)
    first = action_services.goal_accepted(action.send_goal(lengths, positions, 0.0, request.target, solution, request.options))
    assert [topic for topic, _ in first.publishes] == ["/joint_trajectory"], first.publishes
    commanded = first.publishes[0][1]["points"][0]["positions"]
    x, y = ik.forward_kinematics(lengths, commanded)
    assert abs(x - 1.5) < 1e-9 and abs(y - 1.0) < 1e-9
    feedback = action_services.feedback_message(action.tick(lengths, positions, 0.0)[0])
    assert feedback["target"]["phi"] == 0.3 and action_services.parse_feedback(feedback)[0] == first.values["goal_id"]
    request = action_services.parse_send_goal(support.args('{"x":0.5,"y":1.0}'))
    solution = ik.solve(lengths, request.target.x, request.target.y)
    second = action_services.goal_accepted(action.send_goal(lengths, positions, 0.0, request.target, solution, request.options))
    assert [topic for topic, _ in second.publishes] == ["/ik_action/result", "/joint_trajectory"], second.publishes
    assert action_services.parse_result(second.publishes[0][1]) == (first.values["goal_id"], "preempted", second.publishes[0][1]["final_distance"])
    for bad in ['{"goal_id":"goal-999"}', '{"goal_id":7}']:
        reply = action_services.cancel_goal(action, lengths, positions, support.args(bad))
        assert not reply.result and not reply.publishes, bad
    cancelled = action_services.cancel_goal(action, lengths, positions, {"goal_id": second.values["goal_id"]})
    assert cancelled.result and "phi" not in cancelled.publishes[0][1]["target"], cancelled
    assert not action_services.cancel_goal(action, lengths, positions, {}).result

    trial = IkTrial()
    idle = trial_services.status_message(trial)
    assert idle["running"] is False and idle["action_status"] == "idle", idle
    start = trial_services.parse_start(support.args('{"duration":30,"epsilon":0.02,"success_hold":0.1}'))
    trial.start(0.0, start.duration, start.epsilon, start.success_hold)
    trial.next_goal(lengths, Rng.seeded(3))
    trial.goal_accepted("goal-4")
    trial.on_feedback("goal-4", [0.1, 0.2, 0.3], 0.5)
    running = trial_services.status_message(trial)
    assert running["duration"] == 30 and "phi" in running["target"] and running["error"] == 0.5, running
    trial.on_result("goal-4", "reached", 0.01)
    trial.stop()
    after = trial_services.status_message(trial)
    assert after["targets_reached"] == 1 and after["target"] is None and after["desired_positions"] is None, after
