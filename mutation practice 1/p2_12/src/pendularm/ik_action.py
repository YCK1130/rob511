import math
from dataclasses import dataclass
from typing import List, Optional

from pendularm import ik
from pendularm.lib.errors import Rejected

DEFAULT_EPSILON = 0.01
DEFAULT_SUCCESS_HOLD = 0.0
REACHED = "reached"
PREEMPTED = "preempted"


@dataclass(frozen=True)
class Target:
    x: float
    y: float
    phi: Optional[float] = None


@dataclass
class GoalResult:
    goal_id: str
    outcome: str
    target: Target
    final_distance: float


@dataclass
class Feedback:
    goal_id: str
    target: Target
    positions: List[float]
    distance_remaining: float
    elapsed: float


@dataclass
class Goal:
    goal_id: str
    target: Target
    positions: List[float]
    epsilon: float
    success_hold: float
    dwell_since: Optional[float] = None


@dataclass
class SendGoalOutcome:
    goal_id: str
    positions: List[float]
    preempted: Optional[GoalResult]


def goal_options(epsilon=None, success_hold=None):
    epsilon = DEFAULT_EPSILON if epsilon is None else epsilon
    if not (math.isfinite(epsilon) and epsilon > 0.0):
        raise Rejected("'epsilon' must be positive")
    success_hold = DEFAULT_SUCCESS_HOLD if success_hold is None else success_hold
    if not (math.isfinite(success_hold) and success_hold >= 0.0):
        raise Rejected("'success_hold' must be non-negative")
    return epsilon, success_hold


def distance_to(lengths, positions, target):
    x, y = ik.forward_kinematics(lengths, positions)
    dx = x - target.x
    dy = y - target.y
    return math.sqrt(dx * dx + dy * dy)


def round_half_away(value):
    if not math.isfinite(value):
        return value
    magnitude = abs(value)
    whole = math.floor(magnitude)
    if magnitude - whole >= 0.5:
        whole += 1
    return math.copysign(whole, value)


def nearest_equivalent(solution, current):
    shifted = []
    for index, angle in enumerate(solution):
        if index < len(current) and math.isfinite(current[index]):
            angle += round_half_away((current[index] - angle) / math.tau) * math.tau
        shifted.append(angle)
    return shifted


class IkAction:
    def __init__(self):
        self.active = None
        self.goal_start_time = None
        self.next_id = 0

    def __repr__(self):
        return "IkAction(active={!r}, goal_start_time={})".format(self.active, self.goal_start_time)

    def has_active_goal(self):
        return self.active is not None

    def send_goal(self, lengths, current_positions, sim_time, target, solution, options):
        epsilon, success_hold = options
        positions = nearest_equivalent(solution, current_positions)
        preempted = None
        if self.active is not None:
            preempted = self.result_for(self.active, lengths, current_positions, PREEMPTED)
        self.next_id += 1
        goal_id = "goal-{}".format(self.next_id)
        self.active = Goal(goal_id, target, list(positions), epsilon, success_hold)
        self.goal_start_time = sim_time
        return SendGoalOutcome(goal_id, positions, preempted)

    def cancel_goal(self, goal_id, lengths, current_positions):
        if self.active is None:
            raise Rejected("no active goal")
        if goal_id is not None and goal_id != self.active.goal_id:
            raise Rejected("goal_id does not match the active goal")
        goal = self.active
        self.active = None
        self.goal_start_time = None
        return self.result_for(goal, lengths, current_positions, PREEMPTED)

    def tick(self, lengths, current_positions, sim_time):
        if self.goal_start_time is not None and sim_time < self.goal_start_time:
            self.goal_start_time = sim_time
            if self.active is not None:
                self.active.dwell_since = None
        goal = self.active
        if goal is None:
            return None
        distance = distance_to(lengths, current_positions, goal.target)
        start = self.goal_start_time if self.goal_start_time is not None else sim_time
        feedback = Feedback(goal.goal_id, goal.target, list(goal.positions), distance, sim_time - start)

        reached = False
        if distance <= goal.epsilon:
            if goal.dwell_since is None:
                goal.dwell_since = sim_time
            reached = sim_time - goal.dwell_since >= goal.success_hold
        else:
            goal.dwell_since = None

        result = None
        if reached:
            self.active = None
            self.goal_start_time = None
            result = GoalResult(goal.goal_id, REACHED, goal.target, distance)
        return feedback, result

    @staticmethod
    def result_for(goal, lengths, current_positions, outcome):
        return GoalResult(goal.goal_id, outcome, goal.target, distance_to(lengths, current_positions, goal.target))
