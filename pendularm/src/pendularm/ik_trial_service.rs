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
            let mut publishes: Vec<_> = outcome.cancelled_previous.iter().map(|cancelled| ("/ik_action/result", result_message(cancelled))).collect();
            publishes.extend(ik_action_service::apply_send_goal_outcome(arm, &outcome.new_target));
            ServiceOutcome { response: Response { result: true, status: String::new(), values: Json::Object(vec![]) }, publishes }
        }
        Err(error) => failure(error),
    }
}

pub fn handle_skip(arm: &mut Arm, action: &mut IkAction, trial: &mut IkTrial, rng: &mut Rng, _args: &Json) -> ServiceOutcome {
    match trial.skip(action, &arm.params.lengths, &arm.position, arm.time, rng) {
        Ok(outcome) => {
            let mut publishes: Vec<_> = outcome.cancelled_previous.iter().map(|cancelled| ("/ik_action/result", result_message(cancelled))).collect();
            publishes.extend(ik_action_service::apply_send_goal_outcome(arm, &outcome.new_target));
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

    fn call_start(state: &mut (Arm, IkAction, IkTrial, Rng), args: &str) -> ServiceOutcome {
        let (arm, action, trial, rng) = state;
        handle_start(arm, action, trial, rng, &parse(args).unwrap())
    }

    fn status(state: &mut (Arm, IkAction, IkTrial, Rng)) -> Json {
        let (arm, action, trial, rng) = state;
        tick(arm, action, trial, rng, None).1
    }

    #[test]
    fn start_skip_and_stop_drive_goals_through_ik_action_and_report_status() {
        let mut state = (Arm::new(3), IkAction::new(), IkTrial::new(), Rng::seeded(3));
        let idle = status(&mut state);
        assert_eq!(idle.get("running").unwrap().as_bool(), Some(false));
        assert_eq!(idle.get("action_status").unwrap().as_str(), Some("idle"));
        {
            let (arm, action, trial, rng) = &mut state;
            assert!(!handle_skip(arm, action, trial, rng, &parse("{}").unwrap()).response.result);
            assert!(!handle_stop(arm, action, trial, &parse("{}").unwrap()).response.result);
        }
        for bad in [r#"{"duration":0}"#, r#"{"epsilon":-1}"#, r#"{"success_hold":"x"}"#] {
            assert!(!call_start(&mut state, bad).response.result, "{bad}");
        }

        // A leftover direct goal is preempted by start.
        handle_send_goal_for_test(&mut state);
        let started = call_start(&mut state, r#"{"duration":30,"epsilon":0.02,"success_hold":0.1}"#);
        assert!(started.response.result && started.response.status.is_empty());
        let topics: Vec<_> = started.publishes.iter().map(|(topic, _)| *topic).collect();
        assert_eq!(topics, vec!["/ik_action/result", "/joint_trajectory"]);

        let running = status(&mut state);
        assert_eq!(running.get("running").unwrap().as_bool(), Some(true));
        assert_eq!(running.get("duration").unwrap().as_f64(), Some(30.0));
        assert_eq!(running.get("targets_reached").unwrap().as_f64(), Some(0.0));
        assert_eq!(running.get("action_status").unwrap().as_str(), Some("active"));
        assert!(running.get("target").unwrap().get("phi").is_some(), "3-link targets carry phi");
        assert_eq!(running.get("desired_positions").unwrap().as_array().unwrap().len(), 3);
        assert!(running.get("error").unwrap().as_f64().is_some() && running.get("elapsed").unwrap().as_f64().is_some());

        let (arm, action, trial, rng) = &mut state;
        let skipped = handle_skip(arm, action, trial, rng, &parse("{}").unwrap());
        assert!(skipped.response.result);
        assert_eq!(skipped.publishes[0].1.get("outcome").unwrap().as_str(), Some("preempted"));
        let stopped = handle_stop(arm, action, trial, &parse("{}").unwrap());
        assert!(stopped.response.result && !action.has_active_goal());
        let after = status(&mut state);
        assert_eq!(after.get("targets_reached").unwrap().as_f64(), Some(0.0), "skips never count");
        for field in ["target", "error", "desired_positions"] {
            assert_eq!(after.get(field), Some(&Json::Null), "{field} must clear on stop");
        }
        assert_eq!(after.get("action_status").unwrap().as_str(), Some("idle"));
    }

    fn handle_send_goal_for_test(state: &mut (Arm, IkAction, IkTrial, Rng)) {
        let (arm, action, _, _) = state;
        assert!(ik_action_service::handle_send_goal(arm, action, &parse(r#"{"x":1.0,"y":1.0}"#).unwrap()).response.result);
    }
}
