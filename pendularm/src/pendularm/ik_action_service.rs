//! rosbridge-contract adapter for `/ik_action/*`, bridging JSON requests to
//! [`IkAction`] and translating its outcomes into the wire messages
//! `send_goal`/`cancel_goal` must publish: an immediate `/joint_trajectory`
//! target on success, and an `/ik_action/result` for any goal that ends as
//! a side effect (preemption or cancellation) rather than through `tick`.

use crate::json::Json;
use crate::pendularm::arm::Arm;
use crate::pendularm::ik_action::{Feedback, GoalResult, IkAction, Outcome, SendGoalOutcome, Target};
use crate::pendularm::integration_service::Response;

/// A service response plus the topic messages it must also publish. `tick`
/// only ever returns the feedback/result pair directly, so `publishes`
/// (also (topic, payload)) is not reused there -- see
/// [`crate::pendularm::ik_action_service::tick_messages`].
pub struct ServiceOutcome {
    pub response: Response,
    pub publishes: Vec<(&'static str, Json)>,
}

pub fn failure(message: impl Into<String>) -> ServiceOutcome {
    ServiceOutcome { response: Response { result: false, status: message.into(), values: Json::Object(vec![]) }, publishes: vec![] }
}

fn number(args: &Json, field: &str) -> Result<f64, String> {
    args.get(field)
        .and_then(Json::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| format!("'{}' must be a finite number", field))
}

pub fn optional_number(args: &Json, field: &str) -> Result<Option<f64>, String> {
    match args.get(field) {
        None => Ok(None),
        Some(_) => number(args, field).map(Some),
    }
}

/// `{"x", "y"}` plus `"phi"` only when the goal specified one.
pub fn target_message(target: &Target) -> Json {
    let mut fields = vec![("x", Json::Number(target.x)), ("y", Json::Number(target.y))];
    if let Some(phi) = target.phi {
        fields.push(("phi", Json::Number(phi)));
    }
    Json::obj(fields)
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

pub fn joint_trajectory_message(positions: &[f64]) -> Json {
    Json::obj(vec![
        ("header", Json::obj(vec![("stamp", Json::obj(vec![("sec", Json::Number(0.0)), ("nanosec", Json::Number(0.0))])), ("frame_id", Json::String(String::new()))])),
        ("joint_names", Json::Array((1..=positions.len()).map(|i| Json::String(format!("joint{}", i))).collect())),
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

/// Applies a freshly submitted goal's target to `Arm` and returns the wire
/// messages it must publish: an immediate `/joint_trajectory`, plus an
/// `/ik_action/result` for any goal it preempted. Shared by `handle_send_goal`
/// and `ik_trial_service`, so a trial-submitted target gets exactly the same
/// treatment as one from a direct `/ik_action/send_goal` call -- the trial
/// harness itself never builds either message.
pub fn apply_send_goal_outcome(arm: &mut Arm, outcome: &SendGoalOutcome) -> Vec<(&'static str, Json)> {
    let zero_velocity = vec![0.0; outcome.positions.len()];
    let _ = arm.set_setpoint(&outcome.positions, &zero_velocity);
    // The old goal concludes before the new one starts commanding the arm.
    let mut publishes: Vec<_> = outcome.preempted.iter().map(|preempted| ("/ik_action/result", result_message(preempted))).collect();
    publishes.push(("/joint_trajectory", joint_trajectory_message(&outcome.positions)));
    publishes
}

pub fn handle_send_goal(arm: &mut Arm, action: &mut IkAction, args: &Json) -> ServiceOutcome {
    let x = match number(args, "x") { Ok(value) => value, Err(error) => return failure(error) };
    let y = match number(args, "y") { Ok(value) => value, Err(error) => return failure(error) };
    let phi = match optional_number(args, "phi") { Ok(value) => value, Err(error) => return failure(error) };
    let epsilon = match optional_number(args, "epsilon") { Ok(value) => value, Err(error) => return failure(error) };
    let success_hold = match optional_number(args, "success_hold") { Ok(value) => value, Err(error) => return failure(error) };

    match action.send_goal(&arm.params.lengths, &arm.position, arm.time, x, y, phi, epsilon, success_hold) {
        Ok(outcome) => {
            let goal_id = outcome.goal_id.clone();
            let publishes = apply_send_goal_outcome(arm, &outcome);
            ServiceOutcome { response: Response { result: true, status: String::new(), values: Json::obj(vec![("goal_id", Json::String(goal_id))]) }, publishes }
        }
        Err(error) => failure(error),
    }
}

pub fn handle_cancel_goal(arm: &Arm, action: &mut IkAction, args: &Json) -> ServiceOutcome {
    let goal_id = match args.get("goal_id") {
        None | Some(Json::Null) => None,
        Some(Json::String(id)) => Some(id.as_str()),
        Some(_) => return failure("'goal_id' must be a string"),
    };
    match action.cancel_goal(goal_id, &arm.params.lengths, &arm.position) {
        Ok(result) => ServiceOutcome {
            response: Response { result: true, status: String::new(), values: Json::Object(vec![]) },
            publishes: vec![("/ik_action/result", result_message(&result))],
        },
        Err(error) => failure(error),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    fn topics(outcome: &ServiceOutcome) -> Vec<&'static str> {
        outcome.publishes.iter().map(|(topic, _)| *topic).collect()
    }

    #[test]
    fn send_goal_and_cancel_goal_follow_the_action_contract() {
        let mut arm = Arm::new(3);
        let mut action = IkAction::new();

        let first = handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":1.5,"y":1.0,"phi":0.3,"epsilon":0.02,"success_hold":0.5}"#).unwrap());
        assert!(first.response.result && first.response.status.is_empty());
        let first_id = first.response.values.get("goal_id").unwrap().as_str().unwrap().to_string();
        assert_eq!(topics(&first), vec!["/joint_trajectory"]);
        let point = &first.publishes[0].1.get("points").unwrap().as_array().unwrap()[0];
        let commanded: Vec<f64> = point.get("positions").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        assert_eq!(arm.setpoint, commanded, "the solved joints become the held setpoint");

        // Unreachable or malformed goals leave the active goal untouched.
        for request in [r#"{"x":50,"y":0}"#, r#"{"y":1}"#, r#"{"x":1,"y":1,"epsilon":0}"#, r#"{"x":1,"y":1,"success_hold":-1}"#] {
            let rejected = handle_send_goal(&mut arm, &mut action, &parse(request).unwrap());
            assert!(!rejected.response.result && !rejected.response.status.is_empty() && rejected.publishes.is_empty(), "{request}");
        }
        assert_eq!(arm.setpoint, commanded);
        let (feedback, _) = action.tick(&arm.params.lengths, &arm.position, arm.time).unwrap();
        let feedback = feedback_message(&feedback);
        assert_eq!(feedback.get("goal_id").unwrap().as_str(), Some(first_id.as_str()));
        assert_eq!(feedback.get("target").unwrap().get("phi").unwrap().as_f64(), Some(0.3));
        for field in ["positions", "distance_remaining", "elapsed"] {
            assert!(feedback.get(field).is_some(), "feedback lacks {field}");
        }

        // A reachable goal preempts: the old result is published first.
        let second = handle_send_goal(&mut arm, &mut action, &parse(r#"{"x":0.5,"y":1.0}"#).unwrap());
        assert!(second.response.result);
        assert_eq!(topics(&second), vec!["/ik_action/result", "/joint_trajectory"]);
        let preempted = &second.publishes[0].1;
        assert_eq!(preempted.get("goal_id").unwrap().as_str(), Some(first_id.as_str()));
        assert_eq!(preempted.get("outcome").unwrap().as_str(), Some("preempted"));
        assert!(preempted.get("final_distance").unwrap().as_f64().is_some());
        let second_id = second.response.values.get("goal_id").unwrap().as_str().unwrap().to_string();
        assert_ne!(second_id, first_id);
        assert!(second.publishes[1].1.get("target").is_none() && preempted.get("target").unwrap().get("x").is_some());

        for request in [r#"{"goal_id":"goal-999"}"#.to_string(), format!(r#"{{"goal_id":"{first_id}"}}"#), r#"{"goal_id":7}"#.to_string()] {
            let rejected = handle_cancel_goal(&arm, &mut action, &parse(&request).unwrap());
            assert!(!rejected.response.result && rejected.publishes.is_empty(), "{request}");
        }
        let cancelled = handle_cancel_goal(&arm, &mut action, &parse(&format!(r#"{{"goal_id":"{second_id}"}}"#)).unwrap());
        assert!(cancelled.response.result);
        assert_eq!(topics(&cancelled), vec!["/ik_action/result"]);
        assert_eq!(cancelled.publishes[0].1.get("target").unwrap().get("phi"), None, "a position-only goal has no phi");
        assert!(!handle_cancel_goal(&arm, &mut action, &parse("{}").unwrap()).response.result, "nothing left to cancel");
    }
}
