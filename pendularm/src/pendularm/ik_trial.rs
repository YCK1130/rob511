//! `/ik_trial/*` harness state machine: repeatedly samples reachable
//! targets and submits them through [`IkAction`], counting how many are
//! reached within a fixed trial duration.
//!
//! A client of `IkAction` only: every joint command flows through
//! [`IkAction::send_goal`]/[`IkAction::cancel_goal`], never directly into
//! `Arm`. This module never even takes `Arm` as a parameter -- only the
//! plain lengths/positions/time values those calls themselves require --
//! and it never builds a `/joint_trajectory` message itself. Applying a
//! newly submitted target to `Arm` and publishing `/joint_trajectory` (and
//! any `/ik_action/result` a cancellation produces) is left to the same
//! shared wire-effect helper a direct `/ik_action/send_goal` call uses; see
//! `ik_trial_service`.

use crate::pendularm::ik_action::{self, Feedback, GoalResult, IkAction, Outcome, SendGoalOutcome, Target};
use crate::pendularm::rng::Rng;

/// The trial-length default used when `duration` is omitted from
/// `/ik_trial/start`. The contract requires *some* documented default; it
/// does not mandate this exact value.
pub const DEFAULT_DURATION: f64 = 60.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ActionStatus {
    #[default]
    Idle,
    Active,
    Reached,
    Preempted,
}

impl ActionStatus {
    pub fn name(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Active => "active",
            Self::Reached => "reached",
            Self::Preempted => "preempted",
        }
    }
}

pub struct Status<'a> {
    pub running: bool,
    pub elapsed: f64,
    pub duration: f64,
    pub targets_reached: u64,
    pub target: Option<Target>,
    pub error: Option<f64>,
    pub desired_positions: Option<&'a [f64]>,
    pub action_status: ActionStatus,
}

/// What submitting a new target (via `start`/`skip`, or automatically after
/// a mid-trial `reached`) produced, for the caller to apply to `Arm` and
/// the wire.
pub struct SubmitOutcome {
    /// The result of canceling a goal that was already active (a leftover
    /// from outside the trial, on `start`; the in-flight one, on `skip`).
    pub cancelled_previous: Option<GoalResult>,
    pub new_target: SendGoalOutcome,
}

/// What one control tick produced, for the caller to apply.
#[derive(Default)]
pub struct TrialTick {
    /// Set when a `reached` mid-trial triggered an automatic resubmission.
    pub new_target: Option<SendGoalOutcome>,
    /// Set when `duration` elapsed while a goal was still active, and the
    /// trial canceled it as part of auto-stopping.
    pub cancelled_on_timeout: Option<GoalResult>,
}

#[derive(Default)]
pub struct IkTrial {
    running: bool,
    duration: f64,
    epsilon: f64,
    success_hold: f64,
    start_sim_time: f64,
    elapsed: f64,
    targets_reached: u64,
    target: Option<Target>,
    desired_positions: Option<Vec<f64>>,
    error: Option<f64>,
    action_status: ActionStatus,
}

impl IkTrial {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_running(&self) -> bool {
        self.running
    }

    /// Cancels any leftover active goal, resets counts/timing, and submits
    /// a freshly sampled reachable target. Always starts a fresh trial
    /// (never rejects merely because one was already running).
    #[allow(clippy::too_many_arguments)]
    pub fn start(
        &mut self,
        action: &mut IkAction,
        lengths: &[f64],
        current_positions: &[f64],
        sim_time: f64,
        rng: &mut Rng,
        duration: Option<f64>,
        epsilon: Option<f64>,
        success_hold: Option<f64>,
    ) -> Result<SubmitOutcome, &'static str> {
        let duration = duration.unwrap_or(DEFAULT_DURATION);
        if !(duration.is_finite() && duration > 0.0) {
            return Err("'duration' must be positive");
        }
        let epsilon = epsilon.unwrap_or(ik_action::DEFAULT_EPSILON);
        if !(epsilon.is_finite() && epsilon > 0.0) {
            return Err("'epsilon' must be positive");
        }
        let success_hold = success_hold.unwrap_or(ik_action::DEFAULT_SUCCESS_HOLD);
        if !(success_hold.is_finite() && success_hold >= 0.0) {
            return Err("'success_hold' must be non-negative");
        }

        let cancelled_previous = action.has_active_goal().then(|| action.cancel_goal(None, lengths, current_positions).ok()).flatten();
        self.duration = duration;
        self.epsilon = epsilon;
        self.success_hold = success_hold;
        self.targets_reached = 0;
        self.start_sim_time = sim_time;
        self.elapsed = 0.0;
        self.running = true;

        match self.submit_new_target(action, lengths, current_positions, sim_time, rng) {
            Ok(new_target) => Ok(SubmitOutcome { cancelled_previous, new_target }),
            Err(error) => {
                self.running = false;
                self.clear_target_status();
                Err(error)
            }
        }
    }

    /// Abandons the in-flight target without counting it, and immediately
    /// submits another. Rejected when no trial is running.
    pub fn skip(&mut self, action: &mut IkAction, lengths: &[f64], current_positions: &[f64], sim_time: f64, rng: &mut Rng) -> Result<SubmitOutcome, &'static str> {
        if !self.running {
            return Err("no trial is running");
        }
        let cancelled_previous = action.has_active_goal().then(|| action.cancel_goal(None, lengths, current_positions).ok()).flatten();
        match self.submit_new_target(action, lengths, current_positions, sim_time, rng) {
            Ok(new_target) => Ok(SubmitOutcome { cancelled_previous, new_target }),
            Err(error) => {
                self.running = false;
                self.clear_target_status();
                Err(error)
            }
        }
    }

    /// Abandons the current target and halts without a replacement.
    /// Rejected when no trial is running.
    pub fn stop(&mut self, action: &mut IkAction, lengths: &[f64], current_positions: &[f64]) -> Result<Option<GoalResult>, &'static str> {
        if !self.running {
            return Err("no trial is running");
        }
        let cancelled = action.has_active_goal().then(|| action.cancel_goal(None, lengths, current_positions).ok()).flatten();
        self.running = false;
        self.clear_target_status();
        Ok(cancelled)
    }

    /// One control-tick update: advances elapsed trial time, applies this
    /// tick's `IkAction` outcome (if any) to the trial's status -- counting
    /// and auto-resubmitting on `reached` -- and auto-stops once `duration`
    /// has elapsed, canceling any still-active goal exactly like `stop`.
    #[allow(clippy::too_many_arguments)]
    pub fn tick(
        &mut self,
        action: &mut IkAction,
        lengths: &[f64],
        current_positions: &[f64],
        sim_time: f64,
        rng: &mut Rng,
        action_outcome: Option<(&Feedback, Option<&GoalResult>)>,
    ) -> TrialTick {
        let mut tick = TrialTick::default();
        if !self.running {
            return tick;
        }
        self.elapsed = sim_time - self.start_sim_time;

        if let Some((feedback, result)) = action_outcome {
            self.desired_positions = Some(feedback.positions.clone());
            self.error = Some(feedback.distance_remaining);
            self.action_status = ActionStatus::Active;
            if let Some(result) = result {
                self.action_status = match result.outcome {
                    Outcome::Reached => ActionStatus::Reached,
                    Outcome::Preempted => ActionStatus::Preempted,
                };
                if result.outcome == Outcome::Reached {
                    self.targets_reached += 1;
                    if self.elapsed < self.duration {
                        match self.submit_new_target(action, lengths, current_positions, sim_time, rng) {
                            Ok(new_target) => tick.new_target = Some(new_target),
                            Err(_) => {
                                self.running = false;
                                self.clear_target_status();
                                return tick;
                            }
                        }
                    }
                }
            }
        }

        if self.running && self.elapsed >= self.duration {
            tick.cancelled_on_timeout = action.has_active_goal().then(|| action.cancel_goal(None, lengths, current_positions).ok()).flatten();
            self.running = false;
            self.clear_target_status();
        }
        tick
    }

    pub fn status(&self) -> Status<'_> {
        Status {
            running: self.running,
            elapsed: self.elapsed,
            duration: self.duration,
            targets_reached: self.targets_reached,
            target: self.target,
            error: self.error,
            desired_positions: self.desired_positions.as_deref(),
            action_status: self.action_status,
        }
    }

    fn clear_target_status(&mut self) {
        self.target = None;
        self.desired_positions = None;
        self.error = None;
        self.action_status = ActionStatus::Idle;
    }

    fn submit_new_target(&mut self, action: &mut IkAction, lengths: &[f64], current_positions: &[f64], sim_time: f64, rng: &mut Rng) -> Result<SendGoalOutcome, &'static str> {
        let (x, y, phi) = sample_reachable_target(lengths, rng);
        let outcome = action.send_goal(lengths, current_positions, sim_time, x, y, phi, Some(self.epsilon), Some(self.success_hold))?;
        self.target = Some(Target { x, y, phi });
        self.desired_positions = Some(outcome.positions.clone());
        self.error = None;
        self.action_status = ActionStatus::Active;
        Ok(outcome)
    }
}

/// Samples a target guaranteed reachable by construction: a wrist point
/// drawn uniformly in angle over the 2-link annulus `[|l1-l2|, l1+l2]`, and
/// (for 3 links) a uniformly sampled `phi` completing the end effector's
/// position from that wrist. No rejection sampling is needed because
/// [`ik::solve`](crate::pendularm::ik::solve) is fed exactly the geometry
/// it was constructed from.
fn sample_reachable_target(lengths: &[f64], rng: &mut Rng) -> (f64, f64, Option<f64>) {
    use std::f64::consts::PI;
    let (l1, l2) = (lengths[0], lengths[1]);
    let min_reach = (l1 - l2).abs();
    let max_reach = l1 + l2;
    let wrist_radius = min_reach + rng.next_f64() * (max_reach - min_reach);
    let wrist_angle = rng.next_f64() * 2.0 * PI;
    let wrist_x = wrist_radius * wrist_angle.cos();
    let wrist_y = wrist_radius * wrist_angle.sin();
    if lengths.len() == 3 {
        let phi = rng.next_f64() * 2.0 * PI - PI;
        (wrist_x + lengths[2] * phi.cos(), wrist_y + lengths[2] * phi.sin(), Some(phi))
    } else {
        (wrist_x, wrist_y, None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pendularm::ik;

    const LENGTHS_2: [f64; 2] = [1.0, 0.6];
    const LENGTHS_3: [f64; 3] = [1.0, 0.6, 0.4];

    #[test]
    fn sampled_targets_are_always_reachable_for_2_and_3_links() {
        let mut rng = Rng::seeded(123);
        for _ in 0..500 {
            let (x, y, phi) = sample_reachable_target(&LENGTHS_2, &mut rng);
            assert!(ik::solve(&LENGTHS_2, x, y, phi).is_ok(), "({x},{y},{phi:?}) unexpectedly unreachable for 2 links");
            let (x, y, phi) = sample_reachable_target(&LENGTHS_3, &mut rng);
            assert!(ik::solve(&LENGTHS_3, x, y, phi).is_ok(), "({x},{y},{phi:?}) unexpectedly unreachable for 3 links");
        }
    }

    #[test]
    fn start_rejects_invalid_fields_without_starting_a_trial() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(1);
        assert!(trial.start(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng, Some(-1.0), None, None).is_err());
        assert!(!trial.is_running());
        assert!(trial.start(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng, None, Some(0.0), None).is_err());
        assert!(!trial.is_running());
    }

    #[test]
    fn start_cancels_a_leftover_goal_and_submits_a_fresh_reachable_target() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(1);
        action.send_goal(&LENGTHS_2, &[0.0, 0.0], 0.0, 0.5, 0.2, None, None, None).unwrap();
        assert!(action.has_active_goal());

        let outcome = trial.start(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng, Some(10.0), None, None).unwrap();
        assert!(outcome.cancelled_previous.is_some(), "the leftover goal must be canceled");
        assert!(trial.is_running());
        let status = trial.status();
        assert_eq!(status.targets_reached, 0);
        assert!(status.target.is_some());
        assert_eq!(status.action_status, ActionStatus::Active);
    }

    #[test]
    fn skip_rejects_when_no_trial_is_running() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(1);
        assert!(trial.skip(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng).is_err());
    }

    #[test]
    fn skip_replaces_the_target_without_counting_it_as_reached() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(9);
        trial.start(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng, Some(10.0), None, None).unwrap();
        let first_target = trial.status().target;
        let outcome = trial.skip(&mut action, &LENGTHS_2, &[0.0, 0.0], 1.0, &mut rng).unwrap();
        assert!(outcome.cancelled_previous.is_some());
        assert_eq!(outcome.cancelled_previous.unwrap().outcome, Outcome::Preempted);
        assert_eq!(trial.status().targets_reached, 0, "a skipped target must not count as reached");
        assert_ne!(trial.status().target, first_target, "skip must submit a different target");
    }

    #[test]
    fn stop_rejects_when_no_trial_is_running_and_otherwise_clears_status() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(1);
        assert!(trial.stop(&mut action, &LENGTHS_2, &[0.0, 0.0]).is_err());

        trial.start(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng, Some(10.0), None, None).unwrap();
        let cancelled = trial.stop(&mut action, &LENGTHS_2, &[0.0, 0.0]).unwrap();
        assert!(cancelled.is_some());
        assert!(!trial.is_running());
        let status = trial.status();
        assert!(status.target.is_none());
        assert!(status.desired_positions.is_none());
        assert!(status.error.is_none());
        assert_eq!(status.action_status, ActionStatus::Idle);
    }

    #[test]
    fn reaching_a_target_counts_it_and_submits_a_replacement() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(5);
        let submit = trial.start(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng, Some(100.0), Some(0.05), Some(0.0)).unwrap();
        let commanded = submit.new_target.positions.clone();
        let first_target = trial.status().target;

        // Drive the joints exactly onto the commanded target and tick the
        // action so it reports "reached" this tick.
        let action_outcome = action.tick(&LENGTHS_2, &commanded, 0.5).unwrap();
        let tick = trial.tick(&mut action, &LENGTHS_2, &commanded, 0.5, &mut rng, Some((&action_outcome.0, action_outcome.1.as_ref())));

        assert_eq!(trial.status().targets_reached, 1);
        assert!(tick.new_target.is_some(), "reaching mid-trial must submit a replacement");
        assert_ne!(trial.status().target, first_target, "the replacement must be a new target");
        assert_eq!(trial.status().action_status, ActionStatus::Active, "the freshly submitted replacement must read back as active");
    }

    #[test]
    fn duration_elapsing_auto_stops_and_cancels_any_active_goal() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(3);
        trial.start(&mut action, &LENGTHS_2, &[0.0, 0.0], 0.0, &mut rng, Some(1.0), None, None).unwrap();
        assert!(action.has_active_goal());

        let tick = trial.tick(&mut action, &LENGTHS_2, &[0.0, 0.0], 1.5, &mut rng, None);
        assert!(!trial.is_running(), "the trial must auto-stop once duration has elapsed");
        assert!(tick.cancelled_on_timeout.is_some(), "the still-active goal must be canceled on timeout");
        assert!(!action.has_active_goal());
        let status = trial.status();
        assert!(status.target.is_none());
        assert_eq!(status.action_status, ActionStatus::Idle);
    }

    #[test]
    fn tick_is_a_no_op_when_no_trial_is_running() {
        let mut trial = IkTrial::new();
        let mut action = IkAction::new();
        let mut rng = Rng::seeded(1);
        let tick = trial.tick(&mut action, &LENGTHS_2, &[0.0, 0.0], 5.0, &mut rng, None);
        assert!(tick.new_target.is_none());
        assert!(tick.cancelled_on_timeout.is_none());
    }
}
