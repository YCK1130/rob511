mod common;

use common::*;
use pendularm::json::Json;
use std::time::Duration;

fn goal_id(response: &Json) -> String {
    values(response).get("goal_id").unwrap().as_str().unwrap().to_string()
}

#[test]
fn goals_are_commanded_preempted_reached_and_cancelled() {
    let mut c = Client::connect(start_runtime(2));
    for topic in ["/ik_action/feedback", "/ik_action/result", "/joint_trajectory"] {
        c.subscribe(topic);
    }
    assert!(succeeded(&c.call("/pid_controller/enable", args(r#"{"data":true}"#))));
    c.take_topics();

    let first = c.call("/ik_action/send_goal", args(r#"{"x":1.5,"y":0.5,"epsilon":0.05}"#));
    assert!(succeeded(&first));
    assert!(c.take_topics().contains(&"/joint_trajectory".to_string()), "the target is commanded before the call returns");

    // Unreachable goals are rejected, leaving the active goal alone.
    assert!(!succeeded(&c.call("/ik_action/send_goal", args(r#"{"x":50,"y":0}"#))));
    let second = c.call("/ik_action/send_goal", args(r#"{"x":0.5,"y":1.0,"epsilon":0.05}"#));
    let results = c.take("/ik_action/result");
    assert_eq!(results.len(), 1, "the preempted result arrives before the call returns");
    assert_eq!(results[0].get("goal_id").unwrap().as_str(), Some(goal_id(&first).as_str()));
    assert_eq!(results[0].get("outcome").unwrap().as_str(), Some("preempted"));

    c.listen(Duration::from_secs(4));
    let inbox = c.inbox.clone();
    assert!(inbox.iter().any(|m| m.get("topic").and_then(Json::as_str) == Some("/ik_action/feedback")), "feedback flows while active");
    let results = c.take("/ik_action/result");
    assert_eq!(results.len(), 1, "exactly one result per goal");
    assert_eq!(results[0].get("goal_id").unwrap().as_str(), Some(goal_id(&second).as_str()));
    assert_eq!(results[0].get("outcome").unwrap().as_str(), Some("reached"));

    assert!(!succeeded(&c.call("/ik_action/cancel_goal", args("{}"))), "nothing left to cancel");
    let third = c.call("/ik_action/send_goal", args(r#"{"x":1.0,"y":1.0}"#));
    assert!(!succeeded(&c.call("/ik_action/cancel_goal", args(r#"{"goal_id":"goal-999"}"#))));
    assert!(succeeded(&c.call("/ik_action/cancel_goal", Json::obj(vec![("goal_id", Json::String(goal_id(&third)))]))));
    let results = c.take("/ik_action/result");
    assert_eq!(results.last().unwrap().get("outcome").unwrap().as_str(), Some("preempted"));
}
