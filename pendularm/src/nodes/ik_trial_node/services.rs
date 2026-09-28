//! The `ik_trial` node's JSON contract: `/ik_trial/start`'s request and the
//! `/ik_trial/status` message. (`skip`/`stop` take no arguments.)

use crate::ik_trial::IkTrial;
use crate::json::Json;
use crate::nodes::ik_action_node::services::target_message;
use crate::services::{numbers_json, optional_number};

/// `/ik_trial/start`'s fields, each optional (defaults are `IkTrial`'s).
pub struct StartRequest {
    pub duration: Option<f64>,
    pub epsilon: Option<f64>,
    pub success_hold: Option<f64>,
}

pub fn parse_start(args: &Json) -> Result<StartRequest, String> {
    Ok(StartRequest {
        duration: optional_number(args, "duration")?,
        epsilon: optional_number(args, "epsilon")?,
        success_hold: optional_number(args, "success_hold")?,
    })
}

pub fn status_message(trial: &IkTrial) -> Json {
    let status = trial.status();
    Json::obj(vec![
        ("running", Json::Bool(status.running)),
        ("elapsed", Json::Number(status.elapsed)),
        ("duration", Json::Number(status.duration)),
        ("targets_reached", Json::Number(status.targets_reached as f64)),
        ("target", status.target.map(|t| target_message(&t)).unwrap_or(Json::Null)),
        ("error", status.error.map(Json::Number).unwrap_or(Json::Null)),
        ("desired_positions", status.desired_positions.map(numbers_json).unwrap_or(Json::Null)),
        ("action_status", Json::String(status.action_status.name().into())),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ik_action::Outcome;
    use crate::json::parse;
    use crate::rng::Rng;

    #[test]
    fn parses_start_and_reports_status() {
        let mut trial = IkTrial::new();
        let idle = status_message(&trial);
        assert_eq!(idle.get("running").unwrap().as_bool(), Some(false));
        assert_eq!(idle.get("action_status").unwrap().as_str(), Some("idle"));
        assert!(parse_start(&parse(r#"{"success_hold":"x"}"#).unwrap()).is_err());

        let request = parse_start(&parse(r#"{"duration":30,"epsilon":0.02,"success_hold":0.1}"#).unwrap()).unwrap();
        trial.start(0.0, request.duration, request.epsilon, request.success_hold).unwrap();
        trial.next_goal(&[1.0, 1.0, 1.0], &mut Rng::seeded(3));
        trial.goal_accepted("goal-4".into());
        trial.on_feedback("goal-4", vec![0.1, 0.2, 0.3], 0.5);
        let running = status_message(&trial);
        assert_eq!(running.get("running").unwrap().as_bool(), Some(true));
        assert_eq!(running.get("duration").unwrap().as_f64(), Some(30.0));
        assert_eq!(running.get("action_status").unwrap().as_str(), Some("active"));
        assert!(running.get("target").unwrap().get("phi").is_some(), "3-link targets carry phi");
        assert_eq!(running.get("error").unwrap().as_f64(), Some(0.5));
        assert_eq!(running.get("desired_positions").unwrap().as_array().unwrap().len(), 3);

        trial.on_result("goal-4", Outcome::Reached, 0.01);
        assert_eq!(status_message(&trial).get("targets_reached").unwrap().as_f64(), Some(1.0));
        trial.stop().unwrap();
        let after = status_message(&trial);
        for field in ["target", "error", "desired_positions"] {
            assert_eq!(after.get(field), Some(&Json::Null), "{field} must clear on stop");
        }
        assert_eq!(after.get("action_status").unwrap().as_str(), Some("idle"));
    }
}
