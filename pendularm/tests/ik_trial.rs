mod common;

use common::*;
use pendularm::json::Json;
use std::time::Duration;

fn last_status(c: &mut Client) -> Json {
    c.take("/ik_trial/status").pop().expect("a status was published")
}

#[test]
fn trial_runs_through_ik_action_and_stops_when_its_time_is_up() {
    let mut c = Client::connect(start_runtime(3));
    c.subscribe("/ik_trial/status");
    assert!(!succeeded(&c.call("/ik_trial/skip", args("{}"))), "no trial yet");
    assert!(!succeeded(&c.call("/ik_trial/start", args(r#"{"duration":0}"#))));
    assert!(succeeded(&c.call("/pid_controller/enable", args(r#"{"data":true}"#))));

    assert!(succeeded(&c.call("/ik_trial/start", args(r#"{"duration":3,"epsilon":0.05,"success_hold":0.1}"#))));
    c.listen(Duration::from_millis(500));
    let running = last_status(&mut c);
    assert_eq!(running.get("running").unwrap().as_bool(), Some(true));
    assert!(running.get("target").unwrap().get("phi").is_some(), "3-link targets carry phi");
    assert_eq!(running.get("action_status").unwrap().as_str(), Some("active"));
    assert_eq!(numbers(running.get("desired_positions").unwrap()).len(), 3);

    assert!(succeeded(&c.call("/ik_trial/skip", args("{}"))));
    c.listen(Duration::from_secs(3));
    let ended = last_status(&mut c);
    assert_eq!(ended.get("running").unwrap().as_bool(), Some(false));
    for field in ["target", "error", "desired_positions"] {
        assert_eq!(ended.get(field), Some(&Json::Null), "{field} must clear when the trial ends");
    }
    assert_eq!(ended.get("action_status").unwrap().as_str(), Some("idle"));
    assert!(!succeeded(&c.call("/ik_trial/stop", args("{}"))), "nothing left to stop");
    assert!(!succeeded(&c.call("/ik_action/cancel_goal", args("{}"))), "the trial's last goal was cancelled");
}

#[test]
fn stop_abandons_the_goal_in_flight() {
    let mut c = Client::connect(start_runtime(2));
    c.subscribe("/ik_trial/status");
    assert!(succeeded(&c.call("/ik_trial/start", args("{}"))));
    assert!(succeeded(&c.call("/ik_trial/stop", args("{}"))));
    assert!(!succeeded(&c.call("/ik_action/cancel_goal", args("{}"))), "stop cancelled the trial's goal");
    c.listen(Duration::from_millis(200));
    let stopped = last_status(&mut c);
    assert_eq!((stopped.get("running").unwrap().as_bool(), stopped.get("target")), (Some(false), Some(&Json::Null)));
}
