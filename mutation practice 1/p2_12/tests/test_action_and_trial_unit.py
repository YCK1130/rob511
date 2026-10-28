import math

import support
from pendularm import ik
from pendularm.ik_action import DEFAULT_EPSILON, DEFAULT_SUCCESS_HOLD, PREEMPTED, REACHED, IkAction, Target, goal_options
from pendularm.ik_trial import IkTrial, sample_reachable_target
from pendularm.lib.errors import Rejected
from pendularm.rng import Rng

LENGTHS = [1.0, 1.0]


def send(action, current, sim_time, x, y, epsilon=None, success_hold=None):
    options = goal_options(epsilon, success_hold)
    solution = ik.solve(LENGTHS, x, y)
    return action.send_goal(LENGTHS, current, sim_time, Target(x, y), solution, options)


def test_ik_action_short_way_round_and_success_hold_dwell():
    action = IkAction()
    current = [1.84, 2.0]
    sent = send(action, current, 0.0, -1.2, -0.8)
    assert all(abs(q - c) <= math.pi for q, c in zip(sent.positions, current)), sent.positions
    fx, fy = ik.forward_kinematics(LENGTHS, sent.positions)
    assert abs(fx + 1.2) < 1e-9 and abs(fy + 0.8) < 1e-9

    action = IkAction()
    far = [0.0, 0.0]
    sent = send(action, far, 10.0, 1.0, 0.5, 0.05, 1.0)
    on_target = sent.positions
    feedback, result = action.tick(LENGTHS, far, 10.5)
    assert result is None and feedback.goal_id == sent.goal_id and feedback.elapsed == 0.5, feedback
    assert feedback.positions == on_target and abs(feedback.distance_remaining - math.sqrt(1.25)) < 1e-12, feedback
    for time, position, concluded in [(11.0, on_target, False), (11.8, on_target, False), (11.9, far, False),
                                      (12.0, on_target, False), (12.9, on_target, False), (13.0, on_target, True)]:
        _, result = action.tick(LENGTHS, position, time)
        assert (result is not None) == concluded, (time, result)
        if result is not None:
            assert result.outcome == REACHED and result.goal_id == sent.goal_id and result.final_distance < 1e-9, result
    assert action.tick(LENGTHS, on_target, 14.0) is None
    sent = send(action, far, 20.0, 0.0, 1.5, None, 0.0)
    assert action.tick(LENGTHS, sent.positions, 20.0)[1].outcome == REACHED
    first = send(action, far, 30.0, 1.0, 0.5)
    second = send(action, far, 31.0, 0.5, 1.0)
    assert second.preempted.goal_id == first.goal_id and second.preempted.outcome == PREEMPTED, second
    assert second.goal_id != first.goal_id
    for bad_id in ("goal-999", first.goal_id):
        try:
            action.cancel_goal(bad_id, LENGTHS, far)
            raise AssertionError("cancelled with {}".format(bad_id))
        except Rejected:
            pass
    assert action.cancel_goal(None, LENGTHS, far).outcome == PREEMPTED
    assert goal_options() == (DEFAULT_EPSILON, DEFAULT_SUCCESS_HOLD)
    for epsilon, hold in [(0.0, None), (-1.0, None), (None, -0.1), (math.nan, None)]:
        try:
            goal_options(epsilon, hold)
            raise AssertionError((epsilon, hold))
        except Rejected:
            pass


def test_ik_trial_samples_reachable_targets_and_counts_only_its_goals():
    for lengths in ([1.0, 0.6], [1.0, 0.6, 0.4]):
        rng = Rng.seeded(7)
        for _ in range(300):
            x, y, phi = sample_reachable_target(lengths, rng)
            ik.solve(lengths, x, y, phi)
    trial = IkTrial()
    rng = Rng.seeded(5)
    for call in (trial.skip, trial.stop):
        try:
            call()
            raise AssertionError(call)
        except Rejected:
            pass
    for duration, epsilon, hold in [(0.0, None, None), (None, -1.0, None), (None, None, -0.1)]:
        try:
            trial.start(0.0, duration, epsilon, hold)
            raise AssertionError((duration, epsilon, hold))
        except Rejected:
            pass
    trial.start(0.0, 2.0, 0.05, 0.0)
    first = trial.next_goal([1.0, 0.6], rng)
    assert (first.epsilon, first.success_hold) == (0.05, 0.0)
    trial.goal_accepted("goal-1")
    trial.on_feedback("goal-9", [9.0, 9.0], 9.0)
    assert not trial.on_result("goal-9", REACHED, 0.0)
    assert (trial.status().error, trial.status().targets_reached) == (None, 0)
    trial.on_feedback("goal-1", [0.3, 0.4], 0.2)
    assert (trial.status().error, trial.status().desired_positions) == (0.2, [0.3, 0.4])
    trial.tick(0.5)
    assert trial.on_result("goal-1", REACHED, 0.01), "reached with time left resubmits"
    assert (trial.status().targets_reached, trial.status().action_status) == (1, "reached")
    second = trial.next_goal([1.0, 0.6], rng)
    assert second.target != first.target
    trial.goal_accepted("goal-2")
    assert not trial.on_result("goal-2", PREEMPTED, 0.3)
    assert trial.status().action_status == "preempted"
    trial.next_goal([1.0, 0.6], rng)
    trial.goal_accepted("goal-3")
    assert trial.tick(2.5) == "goal-3", "timeout hands back the goal to cancel"
    status = trial.status()
    assert not status.running and status.target is None and status.error is None and status.desired_positions is None
    assert (status.action_status, status.targets_reached) == ("idle", 1)
    assert Rng.seeded(42).next_u64() == Rng.seeded(42).next_u64()
    assert 0.0 <= Rng.seeded(1).next_f64() < 1.0
