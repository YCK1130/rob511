import math
from dataclasses import dataclass
from typing import List, Optional

from pendularm import arm, ik_action
from pendularm.ik_action import REACHED, Target
from pendularm.lib.errors import Rejected

DEFAULT_DURATION = 60.0
IDLE = "idle"
ACTIVE = "active"


@dataclass
class Status:
    running: bool
    elapsed: float
    duration: float
    targets_reached: int
    target: Optional[Target]
    error: Optional[float]
    desired_positions: Optional[List[float]]
    action_status: str


@dataclass(frozen=True)
class GoalSubmission:
    target: Target
    epsilon: float
    success_hold: float


class IkTrial:
    def __init__(self):
        self.running = False
        self.duration = 0.0
        self.epsilon = 0.0
        self.success_hold = 0.0
        self.start_time = 0.0
        self.elapsed = 0.0
        self.targets_reached = 0
        self.target = None
        self.goal_id = None
        self.desired_positions = None
        self.error = None
        self.action_status = IDLE

    def __repr__(self):
        return "IkTrial(running={}, elapsed={:.2f}/{}, reached={}, goal_id={!r}, action_status={})".format(
            self.running, self.elapsed, self.duration, self.targets_reached, self.goal_id, self.action_status)

    def is_running(self):
        return self.running

    def start(self, now, duration=None, epsilon=None, success_hold=None):
        duration = DEFAULT_DURATION if duration is None else duration
        if not (math.isfinite(duration) and duration > 0.0):
            raise Rejected("'duration' must be positive")
        epsilon, success_hold = ik_action.goal_options(epsilon, success_hold)
        self.duration = duration
        self.epsilon = epsilon
        self.success_hold = success_hold
        self.targets_reached = 0
        self.start_time = now
        self.elapsed = 0.0
        self.running = True
        self.clear_target_status()

    def skip(self):
        if not self.running:
            raise Rejected("no trial is running")

    def stop(self):
        if not self.running:
            raise Rejected("no trial is running")
        return self.halt()

    def next_goal(self, lengths, rng):
        x, y, phi = sample_reachable_target(lengths, rng)
        self.target = Target(x, y, phi)
        self.goal_id = None
        self.desired_positions = None
        self.error = None
        self.action_status = ACTIVE
        return GoalSubmission(self.target, self.epsilon, self.success_hold)

    def goal_accepted(self, goal_id):
        self.goal_id = goal_id

    def goal_rejected(self):
        self.running = False
        self.clear_target_status()

    def on_feedback(self, goal_id, positions, distance_remaining):
        if self.goal_id != goal_id:
            return
        self.desired_positions = list(positions)
        self.error = distance_remaining
        self.action_status = ACTIVE

    def on_result(self, goal_id, outcome, final_distance):
        if not self.running or self.goal_id != goal_id:
            return False
        self.goal_id = None
        self.error = final_distance
        self.action_status = outcome
        if outcome == REACHED:
            self.targets_reached += 1
            return self.elapsed < self.duration
        return False

    def tick(self, now):
        if not self.running:
            return None
        self.elapsed = now - self.start_time
        if self.elapsed >= self.duration:
            return self.halt()
        return None

    def status(self):
        return Status(self.running, self.elapsed, self.duration, self.targets_reached, self.target,
                      self.error, self.desired_positions, self.action_status)

    def halt(self):
        self.running = False
        in_flight = self.goal_id
        self.goal_id = None
        self.clear_target_status()
        return in_flight

    def clear_target_status(self):
        self.target = None
        self.goal_id = None
        self.desired_positions = None
        self.error = None
        self.action_status = IDLE


def sample_reachable_target(lengths, rng):
    l1, l2 = lengths[0], lengths[1]
    min_reach = abs(l1 - l2)
    max_reach = l1 + l2
    wrist_radius = min_reach + rng.next_f64() * (max_reach - min_reach)
    wrist_angle = rng.next_f64() * 2.0 * math.pi
    wrist_sine, wrist_cosine = arm.sincos(wrist_angle)
    wrist_x = wrist_radius * wrist_cosine
    wrist_y = wrist_radius * wrist_sine
    if len(lengths) == 3:
        phi = rng.next_f64() * 2.0 * math.pi - math.pi
        sine, cosine = arm.sincos(phi)
        return wrist_x + lengths[2] * cosine, wrist_y + lengths[2] * sine, phi
    return wrist_x, wrist_y, None
