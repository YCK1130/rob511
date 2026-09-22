//! rosbridge-contract adapter for `/ik_action/*`, bridging JSON requests to
//! [`IkAction`] and translating its outcomes into the wire messages
//! `send_goal`/`cancel_goal` must publish: an immediate `/joint_trajectory`
//! target on success, and an `/ik_action/result` for any goal that ends as
//! a side effect (preemption or cancellation) rather than through `tick`.

use crate::json::Json;
use crate::pendularm::arm::Arm;
use crate::pendularm::ik_action::{Feedback, GoalResult, IkAction, Outcome, Target};
use crate::pendularm::integration_service::Response;

/// A service response plus the topic messages it must also publish. `tick`
/// only ever returns the feedback/result pair directly, so `publishes`
/// (also (topic, payload)) is not reused there -- see
/// [`crate::pendularm::ik_action_service::tick_messages`].
pub struct ServiceOutcome {
    pub response: Response,
    pub publishes: Vec<(&'static str, Json)>,
}

fn failure(message: impl Into<String>) -> ServiceOutcome {
    ServiceOutcome { response: Response { result: false, status: message.into(), values: Json::Object(vec![]) }, publishes: vec![] }
}

fn number(args: &Json, field: &str) -> Result<f64, String> {
    args.get(field)
        .and_then(Json::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| format!("'{}' must be a finite number", field))
}

fn optional_number(args: &Json, field: &str) -> Result<Option<f64>, String> {
    match args.get(field) {
        None => Ok(None),
        Some(_) => number(args, field).map(Some),
    }
}

pub fn target_message(target: &Target) -> Json {
    Json::obj(vec![
        ("x", Json::Number(target.x)),
        ("y", Json::Number(target.y)),
        ("phi", target.phi.map(Json::Number).unwrap_or(Json::Null)),
    ])
}

pub fn result_message(result: &GoalResult) -> Json {
    Json::obj(vec![
        ("goal_id", Json::String(result.goal_id.clone())),
        ("outcome", Json::String(match result.outcome { Outcome::Reached => "reached".into(), Outcome::Preempted => "preempted".into() })),
        ("target", target_message(&result.target)),
        ("final_distance", Json::Number(result.final_distance)),
    ])
}

pub fn feedback_message(feedback: &Feedback) -> Json {
    Json::obj(vec![
        ("goal_id", Json::String(feedback.goal_id.clone())),
        ("target", target_message(&feedback.target)),
        ("positions", Json::Array(feedback.positions.iter().copied().map(Json::Number).collect())),
        ("distance_remaining", Json::Number(feedback.distance_remaining)),
        ("elapsed", Json::Number(feedback.elapsed)),
    ])
}

fn joint_trajectory_message(positions: &[f64]) -> Json {
    Json::obj(vec![
        ("header", Json::obj(vec![("stamp", Json::obj(vec![("sec", Json::Number(0.0)), ("nanosec", Json::Number(0.0))])), ("frame_id", Json::String(String::new()))])),
        (
            "points",
            Json::Array(vec![Json::obj(vec![
                ("positions", Json::Array(positions.iter().copied().map(Json::Number).collect())),
                ("velocities", Json::Array(vec![Json::Number(0.0); positions.len()])),
                ("accelerations", Json::Array(vec![])),
                ("time_from_start", Json::obj(vec![("sec", Json::Number(0.0)), ("nanosec", Json::Number(0.0))])),
            ])]),
        ),
    ])
}

pub fn handle_send_goal(arm: &mut Arm, action: &mut IkAction, args: &Json) -> ServiceOutcome {
    let x = match number(args, "x") { Ok(value) => value, Err(error) => return failure(error) };
    let y = match number(args, "y") { Ok(value) => value, Err(error) => return failure(error) };
    let phi = match optional_number(args, "phi") { Ok(value) => value, Err(error) => return failure(error) };
    let epsilon = match optional_number(args, "epsilon") { Ok(value) => value, Err(error) => return failure(error) };
    let success_hold = match optional_number(args, "success_hold") { Ok(value) => value, Err(error) => return failure(error) };

    match action.send_goal(&arm.params.lengths, &arm.position, arm.time, x, y, phi, epsilon, success_hold) {
        Ok(outcome) => {
            let zero_velocity = vec![0.0; outcome.positions.len()];
            let _ = arm.set_setpoint(&outcome.positions, &zero_velocity);
            let mut publishes = vec![("/joint_trajectory", joint_trajectory_message(&outcome.positions))];
            if let Some(preempted) = &outcome.preempted {
                publishes.push(("/ik_action/result", result_message(preempted)));
            }
            ServiceOutcome {
                response: Response { result: true, status: String::new(), values: Json::obj(vec![("goal_id", Json::String(outcome.goal_id))]) },
                publishes,
            }
        }
        Err(error) => failure(error),
    }
}

pub fn handle_cancel_goal(arm: &Arm, action: &mut IkAction, args: &Json) -> ServiceOutcome {
    let goal_id = args.get("goal_id").and_then(Json::as_str);
    match action.cancel_goal(goal_id, &arm.params.lengths, &arm.position) {
        Ok(result) => ServiceOutcome {
            response: Response { result: true, status: String::new(), values: Json::Object(vec![]) },
            publishes: vec![("/ik_action/result", result_message(&result))],
        },
        Err(error) => failure(error),
    }
}

/// Called once per control tick; returns the wire messages to publish for
/// the active goal, if any (feedback, plus a result exactly when it
/// concludes this tick).
pub fn tick_messages(arm: &Arm, action: &mut IkAction) -> Vec<(&'static str, Json)> {
    let Some((feedback, result)) = action.tick(&arm.params.lengths, &arm.position, arm.time) else { return vec![] };
    let mut messages = vec![("/ik_action/feedback", feedback_message(&feedback))];
    if let Some(result) = result {
        messages.push(("/ik_action/result", result_message(&result)));
    }
    messages
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn send_goal_sets_the_setpoint_and_publishes_a_joint_trajectory() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        let outcome = handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":1.0,"y":0.0}"#).unwrap());
        assert!(outcome.response.result);
        assert!(outcome.response.values.get("goal_id").unwrap().as_str().is_some());
        assert_eq!(outcome.publishes.len(), 1);
        assert_eq!(outcome.publishes[0].0, "/joint_trajectory");
        assert_ne!(arm.setpoint, vec![0.0, 0.0], "the solved target must become the held setpoint");
    }

    #[test]
    fn send_goal_rejects_unreachable_target_without_publishing() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        let outcome = handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":50.0,"y":0.0}"#).unwrap());
        assert!(!outcome.response.result);
        assert!(outcome.publishes.is_empty());
    }

    #[test]
    fn a_preempting_send_goal_also_publishes_the_old_goals_result() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":1.0,"y":0.0}"#).unwrap());
        let outcome = handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":0.0,"y":1.0}"#).unwrap());
        assert_eq!(outcome.publishes.len(), 2);
        assert_eq!(outcome.publishes[0].0, "/joint_trajectory");
        assert_eq!(outcome.publishes[1].0, "/ik_action/result");
        assert_eq!(outcome.publishes[1].1.get("outcome").unwrap().as_str(), Some("preempted"));
    }

    #[test]
    fn cancel_goal_rejects_with_no_active_goal() {
        let arm = Arm::new(2);
        let mut action = IkAction::new();
        let outcome = handle_cancel_goal(&arm, &mut action, &Json::obj(vec![]));
        assert!(!outcome.response.result);
        assert!(outcome.publishes.is_empty());
    }

    #[test]
    fn cancel_goal_publishes_a_preempted_result() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":1.0,"y":0.0}"#).unwrap());
        let outcome = handle_cancel_goal(&arm, &mut action, &Json::obj(vec![]));
        assert!(outcome.response.result);
        assert_eq!(outcome.publishes[0].0, "/ik_action/result");
        assert_eq!(outcome.publishes[0].1.get("outcome").unwrap().as_str(), Some("preempted"));
    }

    #[test]
    fn tick_publishes_feedback_and_a_reached_result_once() {
        let mut arm = Arm::new(2);
        let mut action = IkAction::new();
        let outcome = handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":1.0,"y":0.0,"epsilon":0.05,"success_hold":0.0}"#).unwrap());
        arm.position = outcome.publishes[0].1.get("points").unwrap().as_array().unwrap()[0].get("positions").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();

        let messages = tick_messages(&arm, &mut action);
        assert_eq!(messages.len(), 2, "reaching within epsilon on the first tick must publish feedback and a result together");
        assert_eq!(messages[0].0, "/ik_action/feedback");
        assert_eq!(messages[1].0, "/ik_action/result");
        assert_eq!(messages[1].1.get("outcome").unwrap().as_str(), Some("reached"));

        assert!(tick_messages(&arm, &mut action).is_empty(), "a concluded goal must not publish again");
    }
}
