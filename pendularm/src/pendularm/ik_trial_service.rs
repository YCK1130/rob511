//! rosbridge-contract adapter for `/ik_trial/*`.
//!
//! Every wire effect a submitted target needs (setting `Arm`'s setpoint,
//! publishing `/joint_trajectory`, publishing an `/ik_action/result` for
//! anything the trial preempted or timed out) goes through
//! [`ik_action_service::apply_send_goal_outcome`] and [`result_message`],
//! the exact helpers a direct `/ik_action/*` call uses -- this module and
//! [`ik_trial`] never build those messages themselves.

use crate::json::Json;
use crate::pendularm::arm::Arm;
use crate::pendularm::ik_action::IkAction;
use crate::pendularm::ik_action_service::{self, failure, optional_number, result_message, ServiceOutcome};
use crate::pendularm::ik_trial::IkTrial;
use crate::pendularm::integration_service::Response;
use crate::pendularm::rng::Rng;

pub fn handle_start(arm: &mut Arm, action: &mut IkAction, trial: &mut IkTrial, rng: &mut Rng, args: &Json) -> ServiceOutcome {
    let duration = match optional_number(args, "duration") { Ok(value) => value, Err(error) => return failure(error) };
    let epsilon = match optional_number(args, "epsilon") { Ok(value) => value, Err(error) => return failure(error) };
    let success_hold = match optional_number(args, "success_hold") { Ok(value) => value, Err(error) => return failure(error) };

    match trial.start(action, &arm.params.lengths, &arm.position, arm.time, rng, duration, epsilon, success_hold) {
        Ok(outcome) => {
            let mut publishes = ik_action_service::apply_send_goal_outcome(arm, &outcome.new_target);
            if let Some(cancelled) = &outcome.cancelled_previous {
                publishes.push(("/ik_action/result", result_message(cancelled)));
            }
            ServiceOutcome { response: Response { result: true, status: String::new(), values: Json::Object(vec![]) }, publishes }
        }
        Err(error) => failure(error),
    }
}

pub fn handle_skip(arm: &mut Arm, action: &mut IkAction, trial: &mut IkTrial, rng: &mut Rng, _args: &Json) -> ServiceOutcome {
    match trial.skip(action, &arm.params.lengths, &arm.position, arm.time, rng) {
        Ok(outcome) => {
            let mut publishes = ik_action_service::apply_send_goal_outcome(arm, &outcome.new_target);
            if let Some(cancelled) = &outcome.cancelled_previous {
                publishes.push(("/ik_action/result", result_message(cancelled)));
            }
            ServiceOutcome { response: Response { result: true, status: String::new(), values: Json::Object(vec![]) }, publishes }
        }
        Err(error) => failure(error),
    }
}

pub fn handle_stop(arm: &Arm, action: &mut IkAction, trial: &mut IkTrial, _args: &Json) -> ServiceOutcome {
    match trial.stop(action, &arm.params.lengths, &arm.position) {
        Ok(cancelled) => {
            let publishes = cancelled.as_ref().map(|result| ("/ik_action/result", result_message(result))).into_iter().collect();
            ServiceOutcome { response: Response { result: true, status: String::new(), values: Json::Object(vec![]) }, publishes }
        }
        Err(error) => failure(error),
    }
}

/// Called once per control tick with this tick's `IkAction` outcome (if
/// any); returns any wire messages a trial-driven resubmission or timeout
/// cancellation must publish, alongside the freshly built `/ik_trial/status`.
#[allow(clippy::too_many_arguments)]
pub fn tick(
    arm: &mut Arm,
    action: &mut IkAction,
    trial: &mut IkTrial,
    rng: &mut Rng,
    action_outcome: Option<(&crate::pendularm::ik_action::Feedback, Option<&crate::pendularm::ik_action::GoalResult>)>,
) -> (Vec<(&'static str, Json)>, Json) {
    let mut publishes = Vec::new();
    if trial.is_running() {
        let update = trial.tick(action, &arm.params.lengths.clone(), &arm.position.clone(), arm.time, rng, action_outcome);
        if let Some(new_target) = &update.new_target {
            publishes.extend(ik_action_service::apply_send_goal_outcome(arm, new_target));
        }
        if let Some(cancelled) = &update.cancelled_on_timeout {
            publishes.push(("/ik_action/result", result_message(cancelled)));
        }
    }
    (publishes, status_message(&trial.status()))
}

fn status_message(status: &crate::pendularm::ik_trial::Status<'_>) -> Json {
    Json::obj(vec![
        ("running", Json::Bool(status.running)),
        ("elapsed", Json::Number(status.elapsed)),
        ("duration", Json::Number(status.duration)),
        ("targets_reached", Json::Number(status.targets_reached as f64)),
        ("target", status.target.map(|t| ik_action_service::target_message(&t)).unwrap_or(Json::Null)),
        ("error", status.error.map(Json::Number).unwrap_or(Json::Null)),
        (
            "desired_positions",
            status.desired_positions.map(|positions| Json::Array(positions.iter().copied().map(Json::Number).collect())).unwrap_or(Json::Null),
        ),
        ("action_status", Json::String(status.action_status.name().into())),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn start_publishes_a_joint_trajectory_and_reports_a_running_status_via_tick() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        let mut trial = IkTrial::new();
        let mut rng = Rng::seeded(1);

        let outcome = handle_start(&mut arm, &mut action, &mut trial, &mut rng, &parse(r#"{"duration":30.0}"#).unwrap());
        assert!(outcome.response.result);
        assert!(outcome.publishes.iter().any(|(topic, _)| *topic == "/joint_trajectory"), "start must publish the first target's /joint_trajectory");
        assert_ne!(arm.setpoint, vec![0.0, 0.0], "the sampled target must become the held setpoint");

        let (_, status) = tick(&mut arm, &mut action, &mut trial, &mut rng, None);
        assert_eq!(status.get("running").unwrap().as_bool(), Some(true));
        assert_eq!(status.get("action_status").unwrap().as_str(), Some("active"));
        assert!(status.get("target").unwrap().get("x").is_some());
    }

    #[test]
    fn skip_and_stop_reject_without_a_running_trial() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        let mut trial = IkTrial::new();
        let mut rng = Rng::seeded(1);
        assert!(!handle_skip(&mut arm, &mut action, &mut trial, &mut rng, &Json::obj(vec![])).response.result);
        assert!(!handle_stop(&arm, &mut action, &mut trial, &Json::obj(vec![])).response.result);
    }

    #[test]
    fn stop_publishes_the_canceled_goals_result_and_status_goes_idle() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        let mut trial = IkTrial::new();
        let mut rng = Rng::seeded(2);
        handle_start(&mut arm, &mut action, &mut trial, &mut rng, &Json::obj(vec![]));

        let outcome = handle_stop(&arm, &mut action, &mut trial, &Json::obj(vec![]));
        assert!(outcome.response.result);
        assert_eq!(outcome.publishes.len(), 1);
        assert_eq!(outcome.publishes[0].0, "/ik_action/result");
        assert_eq!(outcome.publishes[0].1.get("outcome").unwrap().as_str(), Some("preempted"));

        let (_, status) = tick(&mut arm, &mut action, &mut trial, &mut rng, None);
        assert_eq!(status.get("running").unwrap().as_bool(), Some(false));
        assert_eq!(status.get("action_status").unwrap().as_str(), Some("idle"));
        assert_eq!(status.get("target").unwrap(), &Json::Null);
        assert_eq!(status.get("desired_positions").unwrap(), &Json::Null);
        assert_eq!(status.get("error").unwrap(), &Json::Null);
    }

    #[test]
    fn skip_publishes_a_new_joint_trajectory_and_does_not_increment_targets_reached() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        let mut trial = IkTrial::new();
        let mut rng = Rng::seeded(4);
        handle_start(&mut arm, &mut action, &mut trial, &mut rng, &Json::obj(vec![]));

        let outcome = handle_skip(&mut arm, &mut action, &mut trial, &mut rng, &Json::obj(vec![]));
        assert!(outcome.response.result);
        assert!(outcome.publishes.iter().any(|(topic, _)| *topic == "/joint_trajectory"));

        let (_, status) = tick(&mut arm, &mut action, &mut trial, &mut rng, None);
        assert_eq!(status.get("targets_reached").unwrap().as_f64(), Some(0.0));
    }
}
