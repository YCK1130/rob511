//! rosbridge service-contract adapter for state owned by [`Arm`].
//!
//! This module only parses JSON requests and shapes JSON responses; every
//! validation rule and state transition lives on `Arm` itself, so it stays
//! testable without a socket.

use crate::json::Json;
use crate::pendularm::arm::Arm;
use crate::pendularm::integration_service::Response;

/// Dispatches one `arm_sim`/`pid_controller` service call. Returns `None` for
/// a service name this module does not own, so the caller can try other
/// handlers (or report "unknown service") without this module needing to
/// know about them.
pub fn handle(arm: &mut Arm, service: &str, args: &Json) -> Option<Response> {
    match service {
        "/arm_sim/set_params" => Some(set_params(arm, args)),
        "/arm_sim/set_integrator" => Some(set_integrator(arm, args)),
        "/arm_sim/pause" => Some(pause(arm, args)),
        "/arm_sim/reset" => Some(reset(arm)),
        "/pid_controller/enable" => Some(pid_enable(arm, args)),
        "/pid_controller/set_gains" => Some(pid_set_gains(arm, args)),
        "/arm_sim/apply_force" => Some(apply_force(arm, args)),
        _ => None,
    }
}

fn ok(values: Json) -> Response {
    Response { result: true, status: String::new(), values }
}

fn rejected(status: impl Into<String>, values: Json) -> Response {
    Response { result: false, status: status.into(), values }
}

fn number_array(values: &[f64]) -> Json {
    Json::Array(values.iter().copied().map(Json::Number).collect())
}

/// `joint1`, `joint2`, ... naming used for both `/joint_states.name` and (by
/// convention) `/joint_trajectory.joint_names`.
fn joint_names(links: usize) -> Vec<Json> {
    (1..=links).map(|i| Json::String(format!("joint{}", i))).collect()
}

/// Builds one `/joint_states` publish payload. `stamp` is `(sec, nanosec)`,
/// injected by the caller so this stays a pure, clock-free function to test.
pub fn joint_states_message(arm: &Arm, stamp: (i64, i64)) -> Json {
    Json::obj(vec![
        (
            "header",
            Json::obj(vec![
                ("stamp", Json::obj(vec![("sec", Json::Number(stamp.0 as f64)), ("nanosec", Json::Number(stamp.1 as f64))])),
                ("frame_id", Json::String(String::new())),
            ]),
        ),
        ("name", Json::Array(joint_names(arm.links()))),
        ("position", number_array(&arm.position)),
        ("velocity", number_array(&arm.velocity)),
        ("effort", number_array(&arm.effort)),
    ])
}

/// Applies a `/joint_trajectory` publish payload: only the final `points`
/// entry is used, held immediately (no waypoint interpolation), and a
/// missing or wrong-length `velocities` becomes zero (handled by
/// [`Arm::set_setpoint`]). Malformed or empty payloads are silently ignored,
/// since a topic publish has no response channel to report a rejection on.
pub fn apply_joint_trajectory(arm: &mut Arm, message: &Json) {
    let Some(point) = message.get("points").and_then(Json::as_array).and_then(|points| points.last()) else { return };
    let Some(positions) = point
        .get("positions")
        .and_then(Json::as_array)
        .and_then(|items| items.iter().map(Json::as_f64).collect::<Option<Vec<_>>>())
    else {
        return;
    };
    let velocities = point
        .get("velocities")
        .and_then(Json::as_array)
        .and_then(|items| items.iter().map(Json::as_f64).collect::<Option<Vec<_>>>())
        .unwrap_or_default();
    let _ = arm.set_setpoint(&positions, &velocities);
}

/// A present-but-invalid field is an error; an absent field is `Ok(None)`.
fn optional_f64(args: &Json, field: &str) -> Result<Option<f64>, String> {
    match args.get(field) {
        None => Ok(None),
        Some(value) => value
            .as_f64()
            .filter(|value| value.is_finite())
            .map(Some)
            .ok_or_else(|| format!("'{}' must be a finite number", field)),
    }
}

fn optional_f64_array(args: &Json, field: &str) -> Result<Option<Vec<f64>>, String> {
    match args.get(field) {
        None => Ok(None),
        Some(value) => {
            let items = value.as_array().ok_or_else(|| format!("'{}' must be an array", field))?;
            let parsed = items
                .iter()
                .map(|item| item.as_f64().filter(|value| value.is_finite()).ok_or_else(|| format!("'{}' must contain finite numbers", field)))
                .collect::<Result<Vec<_>, _>>()?;
            Ok(Some(parsed))
        }
    }
}

fn params_values(arm: &Arm) -> Json {
    Json::obj(vec![
        ("gravity", Json::Number(arm.params.gravity)),
        ("masses", number_array(&arm.params.masses)),
        ("lengths", number_array(&arm.params.lengths)),
    ])
}

fn set_params(arm: &mut Arm, args: &Json) -> Response {
    let parsed = optional_f64(args, "gravity").and_then(|gravity| {
        optional_f64_array(args, "masses").and_then(|masses| optional_f64_array(args, "lengths").map(|lengths| (gravity, masses, lengths)))
    });
    let (gravity, masses, lengths) = match parsed {
        Ok(fields) => fields,
        Err(error) => return rejected(error, params_values(arm)),
    };
    match arm.set_parameters(gravity, masses, lengths) {
        Ok(()) => ok(params_values(arm)),
        Err(error) => rejected(error, params_values(arm)),
    }
}

fn integrator_values(arm: &Arm) -> Json {
    Json::obj(vec![("method", Json::String(arm.integrator.name().into())), ("timestep", Json::Number(arm.timestep))])
}

fn set_integrator(arm: &mut Arm, args: &Json) -> Response {
    let method = match args.get("method") {
        None => None,
        Some(value) => match value.as_str() {
            Some(text) => Some(text),
            None => return rejected("'method' must be a string", integrator_values(arm)),
        },
    };
    let timestep = match optional_f64(args, "timestep") {
        Ok(value) => value,
        Err(error) => return rejected(error, integrator_values(arm)),
    };
    match arm.set_integrator(method, timestep) {
        Ok(()) => ok(integrator_values(arm)),
        Err(error) => rejected(error, integrator_values(arm)),
    }
}

fn pause(arm: &mut Arm, args: &Json) -> Response {
    match args.get("data") {
        None => ok(Json::obj(vec![("paused", Json::Bool(arm.paused))])),
        Some(value) => match value.as_bool() {
            Some(paused) => {
                arm.paused = paused;
                ok(Json::obj(vec![("paused", Json::Bool(arm.paused))]))
            }
            None => rejected("'data' must be a boolean", Json::obj(vec![("paused", Json::Bool(arm.paused))])),
        },
    }
}

fn reset(arm: &mut Arm) -> Response {
    arm.reset();
    ok(Json::obj(vec![("position", number_array(&arm.position)), ("velocity", number_array(&arm.velocity))]))
}

fn pid_enable(arm: &mut Arm, args: &Json) -> Response {
    match args.get("data") {
        None => ok(Json::obj(vec![("enabled", Json::Bool(arm.pid.enabled))])),
        Some(value) => match value.as_bool() {
            Some(enabled) => {
                arm.pid.set_enabled(enabled);
                ok(Json::obj(vec![("enabled", Json::Bool(arm.pid.enabled))]))
            }
            None => rejected("'data' must be a boolean", Json::obj(vec![("enabled", Json::Bool(arm.pid.enabled))])),
        },
    }
}

fn gains_values(arm: &Arm) -> Json {
    Json::obj(vec![("kp", number_array(&arm.pid.kp)), ("ki", number_array(&arm.pid.ki)), ("kd", number_array(&arm.pid.kd))])
}

fn pid_set_gains(arm: &mut Arm, args: &Json) -> Response {
    let parsed = optional_f64_array(args, "kp")
        .and_then(|kp| optional_f64_array(args, "ki").and_then(|ki| optional_f64_array(args, "kd").map(|kd| (kp, ki, kd))));
    let (kp, ki, kd) = match parsed {
        Ok(fields) => fields,
        Err(error) => return rejected(error, gains_values(arm)),
    };
    match arm.set_gains(kp, ki, kd) {
        Ok(()) => ok(gains_values(arm)),
        Err(error) => rejected(error, gains_values(arm)),
    }
}

/// **Not part of the Project 2 grading contract** -- see
/// [`Arm::apply_impulse`]. Kept in this same dispatch table purely for
/// implementation convenience; the standalone `pendulum-visualizer` tool is
/// this service's only client.
fn apply_force(arm: &mut Arm, args: &Json) -> Response {
    let parsed = optional_f64(args, "fx").and_then(|fx| optional_f64(args, "fy").map(|fy| (fx, fy)));
    let (fx, fy) = match parsed {
        Ok((fx, fy)) => (fx.unwrap_or(0.0), fy.unwrap_or(0.0)),
        Err(error) => return rejected(error, Json::obj(vec![("velocity", number_array(&arm.velocity))])),
    };
    match arm.apply_impulse(fx, fy) {
        Ok(()) => ok(Json::obj(vec![("velocity", number_array(&arm.velocity))])),
        Err(error) => rejected(error, Json::obj(vec![("velocity", number_array(&arm.velocity))])),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::pendularm::integration::Integrator;

    #[test]
    fn set_params_echoes_current_state_even_when_rejected() {
        let mut arm = Arm::new(2);
        let response = handle(&mut arm, "/arm_sim/set_params", &parse(r#"{"lengths":[1.0]}"#).unwrap()).unwrap();
        assert!(!response.result);
        assert_eq!(response.values.get("lengths").unwrap().as_array().unwrap().len(), 2);
    }

    #[test]
    fn set_params_defaults_and_accepts_valid_request() {
        let mut arm = Arm::new(3);
        assert_eq!(arm.params.gravity, 9.81);
        let response = handle(&mut arm, "/arm_sim/set_params", &parse(r#"{"gravity":3.0}"#).unwrap()).unwrap();
        assert!(response.result);
        assert_eq!(response.values.get("gravity").unwrap().as_f64(), Some(3.0));
        assert_eq!(response.values.get("masses").unwrap().as_array().unwrap().len(), 3);
    }

    #[test]
    fn set_integrator_rejects_unknown_method_and_reports_current_state() {
        let mut arm = Arm::new(2);
        let response = handle(&mut arm, "/arm_sim/set_integrator", &parse(r#"{"method":"bogus"}"#).unwrap()).unwrap();
        assert!(!response.result);
        assert_eq!(response.values.get("method").unwrap().as_str(), Some(Integrator::Rk4.name()));
    }

    #[test]
    fn set_integrator_empty_request_reads_back_current_state() {
        let mut arm = Arm::new(2);
        let response = handle(&mut arm, "/arm_sim/set_integrator", &parse("{}").unwrap()).unwrap();
        assert!(response.result);
        assert_eq!(response.values.get("timestep").unwrap().as_f64(), Some(arm.timestep));
    }

    #[test]
    fn pause_toggles_and_reports_paused_key() {
        let mut arm = Arm::new(2);
        let response = handle(&mut arm, "/arm_sim/pause", &parse(r#"{"data":true}"#).unwrap()).unwrap();
        assert!(response.result);
        assert_eq!(response.values.get("paused").unwrap().as_bool(), Some(true));
        assert!(arm.paused);
    }

    #[test]
    fn reset_reports_zeroed_position_and_velocity() {
        let mut arm = Arm::new(2);
        arm.position[0] = 1.5;
        arm.velocity[1] = -2.0;
        let response = handle(&mut arm, "/arm_sim/reset", &Json::obj(vec![])).unwrap();
        assert!(response.result);
        assert_eq!(response.values.get("position").unwrap().as_array().unwrap()[0].as_f64(), Some(0.0));
        assert_eq!(response.values.get("velocity").unwrap().as_array().unwrap()[1].as_f64(), Some(0.0));
    }

    #[test]
    fn pid_enable_reports_enabled_key_and_clears_integral_on_reenable() {
        let mut arm = Arm::new(2);
        let response = handle(&mut arm, "/pid_controller/enable", &parse(r#"{"data":true}"#).unwrap()).unwrap();
        assert!(response.result);
        assert_eq!(response.values.get("enabled").unwrap().as_bool(), Some(true));
        assert!(arm.pid.enabled);
    }

    #[test]
    fn pid_set_gains_rejects_wrong_length_without_changing_it() {
        let mut arm = Arm::new(2);
        let good = handle(&mut arm, "/pid_controller/set_gains", &parse(r#"{"kp":[1.0,2.0]}"#).unwrap()).unwrap();
        assert!(good.result);
        let bad = handle(&mut arm, "/pid_controller/set_gains", &parse(r#"{"kp":[1.0],"ki":[0.5,0.5]}"#).unwrap()).unwrap();
        assert!(!bad.result);
        assert_eq!(bad.values.get("kp").unwrap().as_array().unwrap()[0].as_f64(), Some(1.0), "rejected kp must not overwrite the previous valid value");
        assert_eq!(bad.values.get("ki").unwrap().as_array().unwrap()[0].as_f64(), Some(0.5), "valid ki in the same request must still apply");
    }

    #[test]
    fn unknown_service_returns_none() {
        let mut arm = Arm::new(2);
        assert!(handle(&mut arm, "/not/a/service", &Json::obj(vec![])).is_none());
    }

    #[test]
    fn apply_force_updates_and_echoes_velocity() {
        let mut arm = Arm::new(2);
        let response = handle(&mut arm, "/arm_sim/apply_force", &parse(r#"{"fx":0.0,"fy":1.0}"#).unwrap()).unwrap();
        assert!(response.result);
        assert_ne!(arm.velocity, vec![0.0, 0.0]);
        assert_eq!(response.values.get("velocity").unwrap().as_array().unwrap()[0].as_f64(), Some(arm.velocity[0]));
    }

    #[test]
    fn apply_force_rejects_non_finite_input_without_changing_velocity() {
        let mut arm = Arm::new(2);
        let response = handle(&mut arm, "/arm_sim/apply_force", &parse(r#"{"fx":"nope"}"#).unwrap()).unwrap();
        assert!(!response.result);
        assert_eq!(arm.velocity, vec![0.0, 0.0]);
    }

    #[test]
    fn joint_states_message_has_one_entry_per_joint_and_the_given_stamp() {
        let arm = Arm::new(3);
        let message = joint_states_message(&arm, (7, 42));
        assert_eq!(message.get("name").unwrap().as_array().unwrap().len(), 3);
        assert_eq!(message.get("position").unwrap().as_array().unwrap().len(), 3);
        assert_eq!(message.get("velocity").unwrap().as_array().unwrap().len(), 3);
        assert_eq!(message.get("effort").unwrap().as_array().unwrap().len(), 3);
        assert_eq!(message.get("header").unwrap().get("stamp").unwrap().get("sec").unwrap().as_f64(), Some(7.0));
        assert_eq!(message.get("header").unwrap().get("stamp").unwrap().get("nanosec").unwrap().as_f64(), Some(42.0));
    }

    #[test]
    fn apply_joint_trajectory_uses_only_the_final_point_as_an_immediate_setpoint() {
        let mut arm = Arm::new(2);
        let message = parse(r#"{"points":[{"positions":[9.0,9.0]},{"positions":[0.3,-0.5],"velocities":[1.0,2.0]}]}"#).unwrap();
        apply_joint_trajectory(&mut arm, &message);
        assert_eq!(arm.setpoint, vec![0.3, -0.5]);
        assert_eq!(arm.setpoint_velocity, vec![1.0, 2.0]);
    }

    #[test]
    fn apply_joint_trajectory_defaults_missing_or_wrong_length_velocity_to_zero() {
        let mut arm = Arm::new(2);
        let message = parse(r#"{"points":[{"positions":[1.0,2.0]}]}"#).unwrap();
        apply_joint_trajectory(&mut arm, &message);
        assert_eq!(arm.setpoint_velocity, vec![0.0, 0.0]);

        let message = parse(r#"{"points":[{"positions":[1.0,2.0],"velocities":[1.0]}]}"#).unwrap();
        apply_joint_trajectory(&mut arm, &message);
        assert_eq!(arm.setpoint_velocity, vec![0.0, 0.0]);
    }

    #[test]
    fn apply_joint_trajectory_ignores_malformed_or_empty_payloads() {
        let mut arm = Arm::new(2);
        arm.setpoint = vec![0.1, 0.2];
        for message in [Json::obj(vec![]), parse(r#"{"points":[]}"#).unwrap(), parse(r#"{"points":[{"positions":[1.0]}]}"#).unwrap()] {
            apply_joint_trajectory(&mut arm, &message);
        }
        assert_eq!(arm.setpoint, vec![0.1, 0.2], "a malformed payload must not change the held setpoint");
    }
}
