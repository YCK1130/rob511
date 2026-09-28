//! `/ik_trial/*` harness state machine: repeatedly samples reachable
//! targets, submits them to the `ik_action` node, and counts how many are
//! reached within a fixed trial duration.
//!
//! Strictly a client of `/ik_action/*`: this module never sees joint
//! positions, `IkAction`, or `/joint_trajectory`. It only records which goal
//! it submitted and what `/ik_action/feedback` and `/ik_action/result` later
//! say about that goal, ignoring messages about anyone else's goals. The
//! `ik_trial` node performs the actual service calls this state machine asks
//! for.

use crate::ik_action::{self, Outcome, Target};
use crate::rng::Rng;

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

/// A goal to submit through `/ik_action/send_goal`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GoalSubmission {
    pub target: Target,
    pub epsilon: f64,
    pub success_hold: f64,
}

#[derive(Default)]
pub struct IkTrial {
    running: bool,
    duration: f64,
    epsilon: f64,
    success_hold: f64,
    start_time: f64,
    elapsed: f64,
    targets_reached: u64,
    target: Option<Target>,
    /// The `ik_action` goal this trial submitted and is still tracking.
    goal_id: Option<String>,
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

    /// Validates the request and resets counts/timing for a fresh trial
    /// (never rejects merely because one was already running). The caller
    /// then submits the first target with [`IkTrial::next_goal`]; that
    /// submission preempts any goal left over from before.
    pub fn start(&mut self, now: f64, duration: Option<f64>, epsilon: Option<f64>, success_hold: Option<f64>) -> Result<(), &'static str> {
        let duration = duration.unwrap_or(DEFAULT_DURATION);
        if !(duration.is_finite() && duration > 0.0) {
            return Err("'duration' must be positive");
        }
        let (epsilon, success_hold) = ik_action::goal_options(epsilon, success_hold)?;
        self.duration = duration;
        self.epsilon = epsilon;
        self.success_hold = success_hold;
        self.targets_reached = 0;
        self.start_time = now;
        self.elapsed = 0.0;
        self.running = true;
        self.clear_target_status();
        Ok(())
    }

    /// Checks that `/ik_trial/skip` is allowed. The caller then submits a
    /// replacement with [`IkTrial::next_goal`]; `ik_action` preempts the
    /// abandoned goal, and its `preempted` result is never counted.
    pub fn skip(&self) -> Result<(), &'static str> {
        if self.running { Ok(()) } else { Err("no trial is running") }
    }

    /// Halts without a replacement, returning the in-flight goal for the
    /// caller to cancel. Rejected when no trial is running.
    pub fn stop(&mut self) -> Result<Option<String>, &'static str> {
        if !self.running {
            return Err("no trial is running");
        }
        Ok(self.halt())
    }

    /// Samples the next reachable target for the given link lengths and
    /// records it as the one in flight.
    pub fn next_goal(&mut self, lengths: &[f64], rng: &mut Rng) -> GoalSubmission {
        let (x, y, phi) = sample_reachable_target(lengths, rng);
        let target = Target { x, y, phi };
        self.target = Some(target);
        self.goal_id = None;
        self.desired_positions = None;
        self.error = None;
        self.action_status = ActionStatus::Active;
        GoalSubmission { target, epsilon: self.epsilon, success_hold: self.success_hold }
    }

    /// Records the id `/ik_action/send_goal` assigned the submitted target.
    pub fn goal_accepted(&mut self, goal_id: String) {
        self.goal_id = Some(goal_id);
    }

    /// A submission failed (e.g. `ik_action` is unreachable): the trial
    /// cannot continue.
    pub fn goal_rejected(&mut self) {
        self.running = false;
        self.clear_target_status();
    }

    /// Applies one `/ik_action/feedback` message, if it is about our goal.
    pub fn on_feedback(&mut self, goal_id: &str, positions: Vec<f64>, distance_remaining: f64) {
        if self.goal_id.as_deref() != Some(goal_id) {
            return;
        }
        self.desired_positions = Some(positions);
        self.error = Some(distance_remaining);
        self.action_status = ActionStatus::Active;
    }

    /// Applies one `/ik_action/result` message, if it is about our goal.
    /// Returns true when the goal was reached with trial time left, i.e.
    /// the caller should submit the next target.
    pub fn on_result(&mut self, goal_id: &str, outcome: Outcome, final_distance: f64) -> bool {
        if !self.running || self.goal_id.as_deref() != Some(goal_id) {
            return false;
        }
        self.goal_id = None;
        self.error = Some(final_distance);
        self.action_status = match outcome {
            Outcome::Reached => ActionStatus::Reached,
            Outcome::Preempted => ActionStatus::Preempted,
        };
        if outcome == Outcome::Reached {
            self.targets_reached += 1;
            return self.elapsed < self.duration;
        }
        false
    }

    /// Advances the trial clock. Once `duration` has elapsed, stops the
    /// trial exactly like `stop`, returning any in-flight goal to cancel.
    pub fn tick(&mut self, now: f64) -> Option<String> {
        if !self.running {
            return None;
        }
        self.elapsed = now - self.start_time;
        if self.elapsed >= self.duration {
            return self.halt();
        }
        None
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

    fn halt(&mut self) -> Option<String> {
        self.running = false;
        let in_flight = self.goal_id.take();
        self.clear_target_status();
        in_flight
    }

    fn clear_target_status(&mut self) {
        self.target = None;
        self.goal_id = None;
        self.desired_positions = None;
        self.error = None;
        self.action_status = ActionStatus::Idle;
    }
}

/// Samples a target guaranteed reachable by construction: a wrist point
/// drawn uniformly in angle over the 2-link annulus `[|l1-l2|, l1+l2]`, and
/// (for 3 links) a uniformly sampled `phi` completing the end effector's
/// position from that wrist. No rejection sampling is needed because
/// [`ik::solve`](crate::ik::solve) is fed exactly the geometry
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
    use crate::ik;

    #[test]
    fn sampled_targets_are_always_reachable() {
        for lengths in [vec![1.0, 0.6], vec![1.0, 0.6, 0.4]] {
            let mut rng = Rng::seeded(7);
            for _ in 0..300 {
                let (x, y, phi) = sample_reachable_target(&lengths, &mut rng);
                assert!(ik::solve(&lengths, x, y, phi).is_ok(), "sampled ({x},{y},{phi:?}) is unreachable");
            }
        }
    }

    #[test]
    fn trial_counts_its_own_reached_goals_and_stops_on_timeout() {
        let lengths = [1.0, 0.6];
        let (mut trial, mut rng) = (IkTrial::new(), Rng::seeded(5));
        assert!(trial.skip().is_err() && trial.stop().is_err());
        for (duration, epsilon, hold) in [(Some(0.0), None, None), (None, Some(-1.0), None), (None, None, Some(-0.1))] {
            assert!(trial.start(0.0, duration, epsilon, hold).is_err());
        }

        trial.start(0.0, Some(2.0), Some(0.05), Some(0.0)).unwrap();
        let first = trial.next_goal(&lengths, &mut rng);
        assert_eq!((first.epsilon, first.success_hold), (0.05, 0.0));
        trial.goal_accepted("goal-1".into());

        // Messages about someone else's goal are ignored.
        trial.on_feedback("goal-9", vec![9.0, 9.0], 9.0);
        assert!(!trial.on_result("goal-9", Outcome::Reached, 0.0));
        assert_eq!((trial.status().error, trial.status().targets_reached), (None, 0));

        trial.on_feedback("goal-1", vec![0.3, 0.4], 0.2);
        let status = trial.status();
        assert_eq!((status.error, status.desired_positions), (Some(0.2), Some(&[0.3, 0.4][..])));
        trial.tick(0.5);
        assert!(trial.on_result("goal-1", Outcome::Reached, 0.01), "reached with time left resubmits");
        assert_eq!((trial.status().targets_reached, trial.status().action_status), (1, ActionStatus::Reached));

        let second = trial.next_goal(&lengths, &mut rng);
        assert_ne!(second.target, first.target);
        trial.goal_accepted("goal-2".into());
        assert!(!trial.on_result("goal-2", Outcome::Preempted, 0.3), "preemption never counts or resubmits");
        assert_eq!(trial.status().action_status, ActionStatus::Preempted);

        trial.next_goal(&lengths, &mut rng);
        trial.goal_accepted("goal-3".into());
        assert_eq!(trial.tick(2.5).as_deref(), Some("goal-3"), "timeout hands back the goal to cancel");
        let status = trial.status();
        assert!(!status.running && status.target.is_none() && status.error.is_none() && status.desired_positions.is_none());
        assert_eq!((status.action_status, status.targets_reached), (ActionStatus::Idle, 1));
    }
}
