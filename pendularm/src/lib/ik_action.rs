//! `/ik_action/*` action-server state machine: at most one active goal,
//! per-tick feedback, and exactly one result per goal conclusion.
//!
//! Transport- and `Arm`-free, like [`ik`]: every method takes the current
//! link lengths, joint positions, and simulation time as arguments instead
//! of holding a reference to `Arm`, so it stays testable on its own and
//! never risks reading stale state.

use crate::ik;

/// The request-level goal defaults used when `epsilon`/`success_hold` are
/// omitted. The contract requires *some* documented default; it does not
/// mandate these exact values.
pub const DEFAULT_EPSILON: f64 = 0.01;
pub const DEFAULT_SUCCESS_HOLD: f64 = 0.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub x: f64,
    pub y: f64,
    pub phi: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    Reached,
    Preempted,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GoalResult {
    pub goal_id: String,
    pub outcome: Outcome,
    pub target: Target,
    pub final_distance: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Feedback {
    pub goal_id: String,
    pub target: Target,
    /// The commanded IK-solved joint target (fixed for the goal), not the
    /// live measured position -- `distance_remaining` is what tracks
    /// progress against the live position.
    pub positions: Vec<f64>,
    pub distance_remaining: f64,
    pub elapsed: f64,
}

#[derive(Debug, Clone)]
struct Goal {
    id: String,
    target: Target,
    /// The IK-solved joint target commanded to `/joint_trajectory`, echoed
    /// in feedback every tick (fixed for the goal's lifetime, unlike the
    /// live measured position `distance_remaining` is computed from).
    positions: Vec<f64>,
    epsilon: f64,
    success_hold: f64,
    dwell_since: Option<f64>,
}

/// Applies the documented defaults to a goal's optional `epsilon` and
/// `success_hold`, rejecting values outside their allowed ranges.
pub fn goal_options(epsilon: Option<f64>, success_hold: Option<f64>) -> Result<(f64, f64), &'static str> {
    let epsilon = epsilon.unwrap_or(DEFAULT_EPSILON);
    if !(epsilon.is_finite() && epsilon > 0.0) {
        return Err("'epsilon' must be positive");
    }
    let success_hold = success_hold.unwrap_or(DEFAULT_SUCCESS_HOLD);
    if !(success_hold.is_finite() && success_hold >= 0.0) {
        return Err("'success_hold' must be non-negative");
    }
    Ok((epsilon, success_hold))
}

pub struct SendGoalOutcome {
    pub goal_id: String,
    pub positions: Vec<f64>,
    /// The previously active goal's result, if this call preempted one.
    pub preempted: Option<GoalResult>,
}

#[derive(Default)]
pub struct IkAction {
    active: Option<Goal>,
    goal_start_time: Option<f64>,
    next_id: u64,
}

impl IkAction {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn has_active_goal(&self) -> bool {
        self.active.is_some()
    }

    /// Adopts `target` with its IK `solution` (from `/ik/solve`), preempting
    /// any currently active goal (returned as `preempted` so the caller can
    /// publish its result). `epsilon`/`success_hold` come from
    /// [`goal_options`], so an invalid request never reaches this point and
    /// the active goal is left untouched.
    pub fn send_goal(
        &mut self,
        lengths: &[f64],
        current_positions: &[f64],
        sim_time: f64,
        target: Target,
        solution: &[f64],
        (epsilon, success_hold): (f64, f64),
    ) -> SendGoalOutcome {
        let positions = nearest_equivalent(solution, current_positions);
        let preempted = self.active.take().map(|goal| Self::result_for(&goal, lengths, current_positions, Outcome::Preempted));
        self.next_id += 1;
        let goal_id = format!("goal-{}", self.next_id);
        self.active = Some(Goal { id: goal_id.clone(), target, positions: positions.clone(), epsilon, success_hold, dwell_since: None });
        self.goal_start_time = Some(sim_time);
        SendGoalOutcome { goal_id, positions, preempted }
    }

    /// Preempts the active goal. Rejects when no goal is active, or when
    /// `goal_id` is given and does not match it.
    pub fn cancel_goal(&mut self, goal_id: Option<&str>, lengths: &[f64], current_positions: &[f64]) -> Result<GoalResult, &'static str> {
        let Some(goal) = self.active.as_ref() else { return Err("no active goal") };
        if let Some(id) = goal_id {
            if id != goal.id {
                return Err("goal_id does not match the active goal");
            }
        }
        let goal = self.active.take().unwrap();
        self.goal_start_time = None;
        Ok(Self::result_for(&goal, lengths, current_positions, Outcome::Preempted))
    }

    /// One control-tick update for the active goal, if any: recomputes the
    /// remaining Cartesian distance, advances (or resets, on any excursion)
    /// the `success_hold` dwell timer, and returns feedback plus a result
    /// the instant the goal is reached.
    pub fn tick(&mut self, lengths: &[f64], current_positions: &[f64], sim_time: f64) -> Option<(Feedback, Option<GoalResult>)> {
        // A `/arm_sim/reset` rewinds simulation time under an active goal;
        // restart its clocks rather than report negative elapsed/dwell time.
        if self.goal_start_time.is_some_and(|start| sim_time < start) {
            self.goal_start_time = Some(sim_time);
            if let Some(goal) = self.active.as_mut() {
                goal.dwell_since = None;
            }
        }
        let goal_ref = self.active.as_ref()?;
        let target = goal_ref.target;
        let epsilon = goal_ref.epsilon;
        let success_hold = goal_ref.success_hold;
        let goal_id = goal_ref.id.clone();
        let commanded_positions = goal_ref.positions.clone();

        let distance = Self::distance(lengths, current_positions, target);
        let elapsed = sim_time - self.goal_start_time.unwrap_or(sim_time);
        let feedback = Feedback { goal_id: goal_id.clone(), target, positions: commanded_positions, distance_remaining: distance, elapsed };

        let reached = if distance <= epsilon {
            let dwell_since = *self.active.as_mut().unwrap().dwell_since.get_or_insert(sim_time);
            sim_time - dwell_since >= success_hold
        } else {
            self.active.as_mut().unwrap().dwell_since = None;
            false
        };

        let result = reached.then(|| {
            self.active = None;
            self.goal_start_time = None;
            GoalResult { goal_id, outcome: Outcome::Reached, target, final_distance: distance }
        });
        Some((feedback, result))
    }

    fn result_for(goal: &Goal, lengths: &[f64], current_positions: &[f64], outcome: Outcome) -> GoalResult {
        GoalResult { goal_id: goal.id.clone(), outcome, target: goal.target, final_distance: Self::distance(lengths, current_positions, goal.target) }
    }

    fn distance(lengths: &[f64], positions: &[f64], target: Target) -> f64 {
        let (fx, fy) = ik::forward_kinematics(lengths, positions);
        ((fx - target.x).powi(2) + (fy - target.y).powi(2)).sqrt()
    }
}

/// Shifts each joint of `solution` by whole turns to the equivalent angle
/// closest to `current`, so the PID takes the short way round instead of
/// unwinding up to a full revolution. Whole turns leave FK unchanged.
fn nearest_equivalent(solution: &[f64], current: &[f64]) -> Vec<f64> {
    use std::f64::consts::TAU;
    solution.iter().enumerate().map(|(i, &q)| match current.get(i) {
        Some(&c) if c.is_finite() => q + ((c - q) / TAU).round() * TAU,
        _ => q,
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const LENGTHS: [f64; 2] = [1.0, 1.0];

    /// What the `ik_action` node does per `send_goal`: validate options,
    /// solve (there via `/ik/solve`), then adopt.
    fn send(action: &mut IkAction, current: &[f64], sim_time: f64, x: f64, y: f64, epsilon: Option<f64>, success_hold: Option<f64>) -> Result<SendGoalOutcome, &'static str> {
        let options = goal_options(epsilon, success_hold)?;
        let solution = ik::solve(&LENGTHS, x, y, None)?;
        Ok(action.send_goal(&LENGTHS, current, sim_time, Target { x, y, phi: None }, &solution, options))
    }

    #[test]
    fn goals_are_commanded_the_short_way_round_from_the_current_pose() {
        let mut action = IkAction::new();
        // (-1.2, -0.8) solves to q1 ~ -3.32; from q1 = 1.84 the short way is q1 + 2pi.
        let current = [1.84, 2.0];
        let sent = send(&mut action, &current, 0.0, -1.2, -0.8, None, None).unwrap();
        for (q, c) in sent.positions.iter().zip(current) {
            assert!((q - c).abs() <= std::f64::consts::PI, "{:?} is not the nearest equivalent of {current:?}", sent.positions);
        }
        let (fx, fy) = ik::forward_kinematics(&LENGTHS, &sent.positions);
        assert!((fx + 1.2).abs() < 1e-9 && (fy + 0.8).abs() < 1e-9);
    }

    #[test]
    fn success_hold_needs_continuous_simulated_dwell_and_concludes_exactly_once() {
        let mut action = IkAction::new();
        let far = [0.0, 0.0];
        let sent = send(&mut action, &far, 10.0, 1.0, 0.5, Some(0.05), Some(1.0)).unwrap();
        let on_target = sent.positions.clone();

        let (feedback, result) = action.tick(&LENGTHS, &far, 10.5).unwrap();
        assert!(result.is_none());
        assert_eq!((feedback.goal_id.as_str(), feedback.elapsed, &feedback.positions), (sent.goal_id.as_str(), 0.5, &on_target));
        // The folded-out start pose puts the tip at (2, 0); the target is (1, 0.5).
        assert!((feedback.distance_remaining - 1.25f64.sqrt()).abs() < 1e-12);

        for (time, position, concluded) in [(11.0, &on_target, false), (11.8, &on_target, false), (11.9, &far.to_vec(), false), (12.0, &on_target, false), (12.9, &on_target, false), (13.0, &on_target, true)] {
            let (_, result) = action.tick(&LENGTHS, position, time).unwrap();
            assert_eq!(result.is_some(), concluded, "t = {time}: an excursion must restart the 1 s dwell");
            if let Some(result) = result {
                assert_eq!((result.outcome, result.goal_id.as_str()), (Outcome::Reached, sent.goal_id.as_str()));
                assert!(result.final_distance < 1e-9);
            }
        }
        assert!(action.tick(&LENGTHS, &on_target, 14.0).is_none(), "a concluded goal publishes nothing more");

        // A zero hold is a one-shot epsilon check on the first tick inside it.
        let sent = send(&mut action, &far, 20.0, 0.0, 1.5, None, Some(0.0)).unwrap();
        assert_eq!(action.tick(&LENGTHS, &sent.positions, 20.0).unwrap().1.unwrap().outcome, Outcome::Reached);
        for (epsilon, hold) in [(Some(0.0), None), (Some(-1.0), None), (None, Some(-0.1))] {
            assert!(send(&mut action, &far, 0.0, 1.0, 0.0, epsilon, hold).is_err());
        }
    }
}
