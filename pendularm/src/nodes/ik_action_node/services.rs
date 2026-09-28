//! The `ik_action` node's JSON contract: `/ik_action/send_goal` and
//! `/ik_action/cancel_goal`, the `/ik_action/feedback` and
//! `/ik_action/result` messages, and the client-side helpers the trial
//! harness uses to call and follow them.
//!
//! Socket-free: the node makes the `/ik/solve` and `/arm_sim/set_params`
//! calls and feeds their results in here.

use crate::ik_action::{self, Feedback, GoalResult, IkAction, Outcome, SendGoalOutcome, Target};
use crate::json::Json;
use crate::nodes::arm_sim_node::services::joint_trajectory_message;
use crate::services::{err, number, numbers_json, ok, optional_number, parse_numbers, ServiceResult};

/// A validated `/ik_action/send_goal` request, ready to be solved.
pub struct GoalRequest {
    pub target: Target,
    /// `(epsilon, success_hold)`, defaults applied.
    pub options: (f64, f64),
}

pub fn parse_send_goal(args: &Json) -> Result<GoalRequest, String> {
    let x = number(args, "x")?;
    let y = number(args, "y")?;
    let phi = optional_number(args, "phi")?;
    let options = ik_action::goal_options(optional_number(args, "epsilon")?, optional_number(args, "success_hold")?)?;
    Ok(GoalRequest { target: Target { x, y, phi }, options })
}

/// The wire effects of an accepted goal: the preempted goal's result (if
/// any) first, so the old goal concludes before the new one starts
/// commanding the arm, then the new `/joint_trajectory` target.
pub fn goal_accepted(outcome: &SendGoalOutcome) -> ServiceResult {
    let mut accepted = ok(Json::obj(vec![("goal_id", Json::String(outcome.goal_id.clone()))]));
    if let Some(preempted) = &outcome.preempted {
        accepted = accepted.publishing("/ik_action/result", result_message(preempted));
    }
    accepted.publishing("/joint_trajectory", joint_trajectory_message(&outcome.positions))
}

pub fn cancel_goal(action: &mut IkAction, lengths: &[f64], positions: &[f64], args: &Json) -> ServiceResult {
    let goal_id = match args.get("goal_id") {
        None | Some(Json::Null) => None,
        Some(Json::String(id)) => Some(id.as_str()),
        Some(_) => return err("'goal_id' must be a string"),
    };
    match action.cancel_goal(goal_id, lengths, positions) {
        Ok(result) => ok(Json::Object(vec![])).publishing("/ik_action/result", result_message(&result)),
        Err(error) => err(error),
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
        ("outcome", Json::String(outcome_name(result.outcome).into())),
        ("target", target_message(&result.target)),
        ("final_distance", Json::Number(result.final_distance)),
    ])
}

pub fn feedback_message(feedback: &Feedback) -> Json {
    Json::obj(vec![
        ("goal_id", Json::String(feedback.goal_id.clone())),
        ("target", target_message(&feedback.target)),
        ("positions", numbers_json(&feedback.positions)),
        ("distance_remaining", Json::Number(feedback.distance_remaining)),
        ("elapsed", Json::Number(feedback.elapsed)),
    ])
}

fn outcome_name(outcome: Outcome) -> &'static str {
    match outcome {
        Outcome::Reached => "reached",
        Outcome::Preempted => "preempted",
    }
}

// ---- Client side: what a node calling `/ik_action/*` needs. ----

/// An `/ik_action/send_goal` request.
pub fn send_goal_request(target: &Target, epsilon: f64, success_hold: f64) -> Json {
    let Json::Object(mut fields) = target_message(target) else { unreachable!() };
    fields.push(("epsilon".into(), Json::Number(epsilon)));
    fields.push(("success_hold".into(), Json::Number(success_hold)));
    Json::Object(fields)
}

/// The `goal_id` of a successful `/ik_action/send_goal` response.
pub fn parse_goal_id(values: &Json) -> Option<String> {
    values.get("goal_id").and_then(Json::as_str).map(str::to_string)
}

/// `(goal_id, positions, distance_remaining)` of an `/ik_action/feedback`.
pub fn parse_feedback(message: &Json) -> Option<(&str, Vec<f64>, f64)> {
    Some((
        message.get("goal_id")?.as_str()?,
        parse_numbers(message.get("positions")?)?,
        message.get("distance_remaining")?.as_f64()?,
    ))
}

/// `(goal_id, outcome, final_distance)` of an `/ik_action/result`.
pub fn parse_result(message: &Json) -> Option<(&str, Outcome, f64)> {
    let outcome = match message.get("outcome")?.as_str()? {
        "reached" => Outcome::Reached,
        "preempted" => Outcome::Preempted,
        _ => return None,
    };
    Some((message.get("goal_id")?.as_str()?, outcome, message.get("final_distance")?.as_f64()?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::ik;

    const LENGTHS: [f64; 3] = [1.0, 1.0, 1.0];

    fn topics(outcome: &ServiceResult) -> Vec<&'static str> {
        outcome.publishes.iter().map(|(topic, _)| *topic).collect()
    }

    /// The `ik_action` node's send_goal path, with `/ik/solve` done locally.
    fn send_goal(action: &mut IkAction, positions: &[f64], request: &str) -> Result<ServiceResult, String> {
        let request = parse_send_goal(&parse(request).unwrap())?;
        let solution = ik::solve(&LENGTHS, request.target.x, request.target.y, request.target.phi)?;
        Ok(goal_accepted(&action.send_goal(&LENGTHS, positions, 0.0, request.target, &solution, request.options)))
    }

    #[test]
    fn parses_requests_and_messages_on_both_sides() {
        for request in [r#"{"y":1}"#, r#"{"x":1,"y":1,"epsilon":0}"#, r#"{"x":1,"y":1,"success_hold":-1}"#, r#"{"x":1,"y":1,"phi":"up"}"#] {
            assert!(parse_send_goal(&parse(request).unwrap()).is_err(), "{request}");
        }
        let request = parse_send_goal(&parse(r#"{"x":1.5,"y":1.0,"phi":0.3}"#).unwrap()).unwrap();
        assert_eq!(request.options, (ik_action::DEFAULT_EPSILON, ik_action::DEFAULT_SUCCESS_HOLD));

        // What a client sends is what the server parses back.
        let sent = send_goal_request(&Target { x: 1.0, y: 0.5, phi: None }, 0.02, 0.1);
        let received = parse_send_goal(&sent).unwrap();
        assert_eq!((received.target, received.options), (Target { x: 1.0, y: 0.5, phi: None }, (0.02, 0.1)));

        let feedback = Feedback { goal_id: "goal-1".into(), target: received.target, positions: vec![0.1, 0.2], distance_remaining: 0.3, elapsed: 1.0 };
        assert_eq!(parse_feedback(&feedback_message(&feedback)), Some(("goal-1", vec![0.1, 0.2], 0.3)));
        let result = GoalResult { goal_id: "goal-1".into(), outcome: Outcome::Reached, target: received.target, final_distance: 0.01 };
        assert_eq!(parse_result(&result_message(&result)), Some(("goal-1", Outcome::Reached, 0.01)));
        assert_eq!(parse_goal_id(&parse(r#"{"goal_id":"goal-4"}"#).unwrap()).as_deref(), Some("goal-4"));
    }

    #[test]
    fn send_goal_and_cancel_goal_follow_the_action_contract() {
        let mut action = IkAction::new();
        let positions = [0.0, 0.0, 0.0];

        let first = send_goal(&mut action, &positions, r#"{"x":1.5,"y":1.0,"phi":0.3,"epsilon":0.02,"success_hold":0.5}"#).unwrap();
        assert!(first.result && first.status.is_empty());
        let first_id = first.values.get("goal_id").unwrap().as_str().unwrap().to_string();
        assert_eq!(topics(&first), vec!["/joint_trajectory"]);
        let point = &first.publishes[0].1.get("points").unwrap().as_array().unwrap()[0];
        let commanded: Vec<f64> = point.get("positions").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        let (x, y) = ik::forward_kinematics(&LENGTHS, &commanded);
        assert!((x - 1.5).abs() < 1e-9 && (y - 1.0).abs() < 1e-9, "the commanded joints reach the target");

        // Unreachable goals are rejected before the active goal is touched.
        assert!(send_goal(&mut action, &positions, r#"{"x":50,"y":0}"#).is_err());
        let (feedback, _) = action.tick(&LENGTHS, &positions, 0.0).unwrap();
        let feedback = feedback_message(&feedback);
        assert_eq!(feedback.get("goal_id").unwrap().as_str(), Some(first_id.as_str()));
        assert_eq!(feedback.get("target").unwrap().get("phi").unwrap().as_f64(), Some(0.3));
        for field in ["positions", "distance_remaining", "elapsed"] {
            assert!(feedback.get(field).is_some(), "feedback lacks {field}");
        }

        // A reachable goal preempts: the old result is published first.
        let second = send_goal(&mut action, &positions, r#"{"x":0.5,"y":1.0}"#).unwrap();
        assert_eq!(topics(&second), vec!["/ik_action/result", "/joint_trajectory"]);
        let preempted = &second.publishes[0].1;
        assert_eq!(preempted.get("goal_id").unwrap().as_str(), Some(first_id.as_str()));
        assert_eq!(preempted.get("outcome").unwrap().as_str(), Some("preempted"));
        assert!(preempted.get("final_distance").unwrap().as_f64().is_some());
        let second_id = second.values.get("goal_id").unwrap().as_str().unwrap().to_string();
        assert_ne!(second_id, first_id);

        for request in [r#"{"goal_id":"goal-999"}"#.to_string(), format!(r#"{{"goal_id":"{first_id}"}}"#), r#"{"goal_id":7}"#.to_string()] {
            let rejected = cancel_goal(&mut action, &LENGTHS, &positions, &parse(&request).unwrap());
            assert!(!rejected.result && rejected.publishes.is_empty(), "{request}");
        }
        let cancelled = cancel_goal(&mut action, &LENGTHS, &positions, &parse(&format!(r#"{{"goal_id":"{second_id}"}}"#)).unwrap());
        assert!(cancelled.result);
        assert_eq!(topics(&cancelled), vec!["/ik_action/result"]);
        assert_eq!(cancelled.publishes[0].1.get("target").unwrap().get("phi"), None, "a position-only goal has no phi");
        assert!(!cancel_goal(&mut action, &LENGTHS, &positions, &parse("{}").unwrap()).result, "nothing left to cancel");
    }
}
