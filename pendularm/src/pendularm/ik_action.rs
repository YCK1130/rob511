//! `/ik_action/*` action-server state machine: at most one active goal,
//! per-tick feedback, and exactly one result per goal conclusion.
//!
//! Transport- and `Arm`-free, like [`ik`]: every method takes the current
//! link lengths, joint positions, and simulation time as arguments instead
//! of holding a reference to `Arm`, so it stays testable on its own and
//! never risks reading stale state.

use crate::pendularm::ik;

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

    /// Solves the target through [`ik::solve`], and on success preempts any
    /// currently active goal (returned as `preempted` so the caller can
    /// publish its result) before adopting the new one. An unreachable
    /// target is rejected with the active goal left untouched.
    #[allow(clippy::too_many_arguments)]
    pub fn send_goal(
        &mut self,
        lengths: &[f64],
        current_positions: &[f64],
        sim_time: f64,
        x: f64,
        y: f64,
        phi: Option<f64>,
        epsilon: Option<f64>,
        success_hold: Option<f64>,
    ) -> Result<SendGoalOutcome, &'static str> {
        let epsilon = epsilon.unwrap_or(DEFAULT_EPSILON);
        if !(epsilon.is_finite() && epsilon > 0.0) {
            return Err("'epsilon' must be positive");
        }
        let success_hold = success_hold.unwrap_or(DEFAULT_SUCCESS_HOLD);
        if !(success_hold.is_finite() && success_hold >= 0.0) {
            return Err("'success_hold' must be non-negative");
        }
        let target = Target { x, y, phi };
        let positions = ik::solve(lengths, x, y, phi)?;

        let preempted = self.active.take().map(|goal| Self::result_for(&goal, lengths, current_positions, Outcome::Preempted));
        self.next_id += 1;
        let goal_id = format!("goal-{}", self.next_id);
        self.active = Some(Goal { id: goal_id.clone(), target, positions: positions.clone(), epsilon, success_hold, dwell_since: None });
        self.goal_start_time = Some(sim_time);
        Ok(SendGoalOutcome { goal_id, positions, preempted })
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

#[cfg(test)]
mod tests {
    use super::*;

    const LENGTHS: [f64; 2] = [1.0, 1.0];

    #[test]
    fn send_goal_rejects_unreachable_target_without_disturbing_the_active_one() {
        let mut action = IkAction::new();
        let start = [0.0, 0.0];
        let first = action.send_goal(&LENGTHS, &start, 0.0, 1.0, 0.0, None, None, None).unwrap();
        let result = action.send_goal(&LENGTHS, &start, 0.0, 10.0, 0.0, None, None, None);
        assert!(result.is_err());
        assert!(action.has_active_goal());
        let (feedback, _) = action.tick(&LENGTHS, &start, 0.0).unwrap();
        assert_eq!(feedback.goal_id, first.goal_id, "the unreachable request must not replace the active goal");
    }

    #[test]
    fn a_second_reachable_goal_preempts_the_first_exactly_once() {
        let mut action = IkAction::new();
        let position = [0.0, 0.0];
        let first = action.send_goal(&LENGTHS, &position, 0.0, 1.0, 0.0, None, None, None).unwrap();
        assert!(first.preempted.is_none());
        let second = action.send_goal(&LENGTHS, &position, 1.0, 0.0, 1.0, None, None, None).unwrap();
        let preempted = second.preempted.expect("a reachable new goal must preempt the old one");
        assert_eq!(preempted.goal_id, first.goal_id);
        assert_eq!(preempted.outcome, Outcome::Preempted);
        assert_ne!(second.goal_id, first.goal_id);
    }

    #[test]
    fn cancel_rejects_when_no_goal_is_active_or_the_id_does_not_match() {
        let mut action = IkAction::new();
        assert!(action.cancel_goal(None, &LENGTHS, &[0.0, 0.0]).is_err());
        let sent = action.send_goal(&LENGTHS, &[0.0, 0.0], 0.0, 1.0, 0.0, None, None, None).unwrap();
        assert!(action.cancel_goal(Some("not-the-goal-id"), &LENGTHS, &[0.0, 0.0]).is_err());
        assert!(action.has_active_goal());
        let result = action.cancel_goal(Some(&sent.goal_id), &LENGTHS, &[0.0, 0.0]).unwrap();
        assert_eq!(result.outcome, Outcome::Preempted);
        assert!(!action.has_active_goal());
    }

    #[test]
    fn zero_success_hold_reaches_on_first_tick_inside_epsilon() {
        let mut action = IkAction::new();
        let sent = action.send_goal(&LENGTHS, &[0.0, 0.0], 0.0, 1.0, 0.0, None, Some(0.05), Some(0.0)).unwrap();
        let solved = sent.positions;
        let (_, result) = action.tick(&LENGTHS, &solved, 0.1).unwrap();
        assert_eq!(result.unwrap().outcome, Outcome::Reached);
    }

    #[test]
    fn feedback_positions_report_the_commanded_goal_not_the_live_measured_position() {
        let mut action = IkAction::new();
        let sent = action.send_goal(&LENGTHS, &[0.0, 0.0], 0.0, 1.0, 0.0, None, None, None).unwrap();
        let live_position = [0.2, 0.1]; // deliberately not yet at the commanded target
        let (feedback, _) = action.tick(&LENGTHS, &live_position, 0.0).unwrap();
        assert_eq!(feedback.positions, sent.positions, "feedback.positions must echo the commanded IK solution");
        assert_ne!(feedback.positions, live_position, "the live position differs from the commanded goal in this test");
    }

    #[test]
    fn success_hold_requires_continuous_in_epsilon_time_and_resets_on_excursion() {
        let mut action = IkAction::new();
        let sent = action.send_goal(&LENGTHS, &[0.0, 0.0], 0.0, 1.0, 0.0, None, Some(0.05), Some(1.0)).unwrap();
        let solved = sent.positions;
        let far = [0.0, 0.0];

        let (_, result) = action.tick(&LENGTHS, &solved, 0.5).unwrap();
        assert!(result.is_none(), "0.5s of dwell must not satisfy a 1.0s hold");
        let (_, result) = action.tick(&LENGTHS, &far, 0.6).unwrap();
        assert!(result.is_none(), "an excursion outside epsilon must not conclude the goal");
        // The dwell timer must have reset: re-entering epsilon at t=1.4
        // starts a fresh dwell window, so only 0.2s in (t=1.6) is still
        // short of the 1.0s hold.
        let (_, result) = action.tick(&LENGTHS, &solved, 1.4).unwrap();
        assert!(result.is_none(), "re-entering epsilon must start a fresh dwell window");
        let (_, result) = action.tick(&LENGTHS, &solved, 1.6).unwrap();
        assert!(result.is_none(), "0.2s into the fresh dwell window must still be short of the 1.0s hold");
        let (_, result) = action.tick(&LENGTHS, &solved, 2.5).unwrap();
        assert_eq!(result.unwrap().outcome, Outcome::Reached);
    }

    #[test]
    fn feedback_reports_distance_remaining_and_simulation_elapsed_time() {
        let mut action = IkAction::new();
        action.send_goal(&LENGTHS, &[0.0, 0.0], 10.0, 1.0, 0.0, None, None, None).unwrap();
        let (feedback, _) = action.tick(&LENGTHS, &[0.0, 0.0], 10.5).unwrap();
        assert_eq!(feedback.elapsed, 0.5);
        assert!(feedback.distance_remaining > 0.9, "starting from the origin toward (1,0) almost the whole meter should remain");
    }

    #[test]
    fn tick_is_a_no_op_without_an_active_goal() {
        let mut action = IkAction::new();
        assert!(action.tick(&LENGTHS, &[0.0, 0.0], 0.0).is_none());
    }
}
