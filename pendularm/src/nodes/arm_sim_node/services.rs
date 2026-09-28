//! The `arm_sim` node's JSON contract: `/arm_sim/*` and `/pid_controller/*`
//! requests and responses, plus the `/joint_states` and `/joint_trajectory`
//! messages.
//!
//! This module only parses JSON requests and shapes JSON responses; every
//! validation rule and state transition lives on `Arm` itself, so it stays
//! testable without a socket.

use crate::arm::Arm;
use crate::json::Json;
use crate::services::{numbers_json, ok, optional_number, parse_numbers, rejected, ServiceResult};

/// Dispatches one `arm_sim`/`pid_controller` service call. Returns `None` for
/// a service name this module does not own, so the caller can try other
/// handlers (or report "unknown service") without this module needing to
/// know about them.
pub fn handle(arm: &mut Arm, service: &str, args: &Json) -> Option<ServiceResult> {
    match service {
        "/arm_sim/set_params" => Some(set_params(arm, args)),
        "/arm_sim/set_integrator" => Some(set_integrator(arm, args)),
        "/arm_sim/pause" => Some(pause(arm, args)),
        "/arm_sim/reset" => Some(reset(arm)),
        "/pid_controller/enable" => Some(pid_enable(arm, args)),
        "/pid_controller/set_gains" => Some(pid_set_gains(arm, args)),
        "/arm_sim/apply_force" => Some(apply_force(arm, args)),
        "/arm_sim/set_effort_limit" => Some(set_effort_limit(arm, args)),
        _ => None,
    }
}

/// `joint1`, `joint2`, ... naming used for both `/joint_states.name` and (by
/// convention) `/joint_trajectory.joint_names`.
fn joint_names(links: usize) -> Vec<Json> {
    (1..=links).map(|i| Json::String(format!("joint{}", i))).collect()
}

/// Builds one `/joint_states` publish payload, stamped with *simulation*
/// time: it freezes while paused and returns to zero on reset, and it is the
/// same clock `/ik_action` dwell timing uses.
pub fn joint_states_message(arm: &Arm) -> Json {
    let seconds = arm.time.max(0.0);
    let stamp = (seconds.floor(), ((seconds - seconds.floor()) * 1e9).floor().min(999_999_999.0));
    Json::obj(vec![
        (
            "header",
            Json::obj(vec![
                ("stamp", Json::obj(vec![("sec", Json::Number(stamp.0)), ("nanosec", Json::Number(stamp.1))])),
                ("frame_id", Json::String(String::new())),
            ]),
        ),
        ("name", Json::Array(joint_names(arm.links()))),
        ("position", numbers_json(&arm.position)),
        ("velocity", numbers_json(&arm.velocity)),
        ("effort", numbers_json(&arm.effort)),
    ])
}

/// Joint positions and simulation time (from `header.stamp`) of one
/// `/joint_states` message -- the subscriber-side decoder.
pub fn parse_joint_state(message: &Json) -> Option<(Vec<f64>, f64)> {
    let positions = parse_numbers(message.get("position")?)?;
    let stamp = message.get("header")?.get("stamp")?;
    let time = stamp.get("sec")?.as_f64()? + stamp.get("nanosec")?.as_f64()? * 1e-9;
    Some((positions, time))
}

/// A `/joint_trajectory` holding one point at `positions` with zero
/// velocity -- the publisher-side encoder.
pub fn joint_trajectory_message(positions: &[f64]) -> Json {
    let zero_stamp = || Json::obj(vec![("sec", Json::Number(0.0)), ("nanosec", Json::Number(0.0))]);
    Json::obj(vec![
        ("header", Json::obj(vec![("stamp", zero_stamp()), ("frame_id", Json::String(String::new()))])),
        ("joint_names", Json::Array(joint_names(positions.len()))),
        (
            "points",
            Json::Array(vec![Json::obj(vec![
                ("positions", numbers_json(positions)),
                ("velocities", numbers_json(&vec![0.0; positions.len()])),
                ("accelerations", Json::Array(vec![])),
                ("time_from_start", zero_stamp()),
            ])]),
        ),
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
        ("masses", numbers_json(&arm.params.masses)),
        ("lengths", numbers_json(&arm.params.lengths)),
    ])
}

/// The `lengths` echoed by an `/arm_sim/set_params` response -- the
/// client-side half of that service, for nodes that query the arm.
pub fn parse_lengths(values: &Json) -> Option<Vec<f64>> {
    parse_numbers(values.get("lengths")?)
}

/// Splits a per-field parse into the value to apply (a malformed field is
/// skipped, like an absent one) and its error, so one malformed field never
/// blocks the other, valid fields of the same request.
fn field<T>(parsed: Result<Option<T>, String>, errors: &mut Vec<String>) -> Option<T> {
    parsed.unwrap_or_else(|error| {
        errors.push(error);
        None
    })
}

/// Combines parse errors with the domain validation result into one response.
fn finish(mut errors: Vec<String>, applied: Result<(), &'static str>, values: Json) -> ServiceResult {
    if let Err(error) = applied {
        errors.push(error.to_string());
    }
    if errors.is_empty() { ok(values) } else { rejected(errors.join("; "), values) }
}

fn set_params(arm: &mut Arm, args: &Json) -> ServiceResult {
    let mut errors = Vec::new();
    let gravity = field(optional_number(args, "gravity"), &mut errors);
    let masses = field(optional_f64_array(args, "masses"), &mut errors);
    let lengths = field(optional_f64_array(args, "lengths"), &mut errors);
    let applied = arm.set_parameters(gravity, masses, lengths);
    finish(errors, applied, params_values(arm))
}

fn integrator_values(arm: &Arm) -> Json {
    Json::obj(vec![("method", Json::String(arm.integrator.name().into())), ("timestep", Json::Number(arm.timestep))])
}

fn set_integrator(arm: &mut Arm, args: &Json) -> ServiceResult {
    let mut errors = Vec::new();
    let method = field(
        match args.get("method") {
            None => Ok(None),
            Some(value) => value.as_str().map(Some).ok_or_else(|| "'method' must be a string".to_string()),
        },
        &mut errors,
    );
    let timestep = field(optional_number(args, "timestep"), &mut errors);
    let applied = arm.set_integrator(method, timestep);
    finish(errors, applied, integrator_values(arm))
}

fn pause(arm: &mut Arm, args: &Json) -> ServiceResult {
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

fn reset(arm: &mut Arm) -> ServiceResult {
    arm.reset();
    ok(Json::obj(vec![("position", numbers_json(&arm.position)), ("velocity", numbers_json(&arm.velocity))]))
}

fn pid_enable(arm: &mut Arm, args: &Json) -> ServiceResult {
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
    Json::obj(vec![("kp", numbers_json(&arm.pid.kp)), ("ki", numbers_json(&arm.pid.ki)), ("kd", numbers_json(&arm.pid.kd))])
}

fn pid_set_gains(arm: &mut Arm, args: &Json) -> ServiceResult {
    let mut errors = Vec::new();
    let kp = field(optional_f64_array(args, "kp"), &mut errors);
    let ki = field(optional_f64_array(args, "ki"), &mut errors);
    let kd = field(optional_f64_array(args, "kd"), &mut errors);
    let applied = arm.set_gains(kp, ki, kd);
    finish(errors, applied, gains_values(arm))
}

/// **Not part of the Project 2 grading contract** -- see
/// [`Arm::apply_impulse`]. Kept in this same dispatch table purely for
/// implementation convenience; the standalone `pendulum-visualizer` tool is
/// this service's only client.
fn apply_force(arm: &mut Arm, args: &Json) -> ServiceResult {
    let parsed = optional_number(args, "fx").and_then(|fx| optional_number(args, "fy").map(|fy| (fx, fy)));
    let (fx, fy) = match parsed {
        Ok((fx, fy)) => (fx.unwrap_or(0.0), fy.unwrap_or(0.0)),
        Err(error) => return rejected(error, Json::obj(vec![("velocity", numbers_json(&arm.velocity))])),
    };
    match arm.apply_impulse(fx, fy) {
        Ok(()) => ok(Json::obj(vec![("velocity", numbers_json(&arm.velocity))])),
        Err(error) => rejected(error, Json::obj(vec![("velocity", numbers_json(&arm.velocity))])),
    }
}

fn effort_limit_values(arm: &Arm) -> Json {
    let limits = arm.effort_limit.iter().map(|limit| limit.map(Json::Number).unwrap_or(Json::Null)).collect();
    Json::obj(vec![("max_effort", Json::Array(limits))])
}

/// **Not part of the Project 2 grading contract** -- see
/// [`Arm::set_effort_limit`]. `{"max_effort": [limit | null, ...]}` sets
/// per-joint torque limits, `{"max_effort": null}` clears them all, and `{}`
/// reads them back.
fn set_effort_limit(arm: &mut Arm, args: &Json) -> ServiceResult {
    let parsed = match args.get("max_effort") {
        None => return ok(effort_limit_values(arm)),
        Some(Json::Null) => Ok(vec![None; arm.links()]),
        Some(Json::Array(items)) => items
            .iter()
            .map(|item| match item {
                Json::Null => Ok(None),
                other => other.as_f64().map(Some).ok_or("max_effort entries must be numbers or null"),
            })
            .collect::<Result<Vec<_>, _>>(),
        Some(_) => Err("max_effort must be an array or null"),
    };
    match parsed.and_then(|limits| arm.set_effort_limit(limits)) {
        Ok(()) => ok(effort_limit_values(arm)),
        Err(error) => rejected(error, effort_limit_values(arm)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::integration::Integrator;

    #[test]
    fn topic_encoders_round_trip_through_their_decoders() {
        let mut arm = Arm::new(2);
        arm.time = 2.5;
        assert_eq!(parse_joint_state(&joint_states_message(&arm)), Some((arm.position.clone(), 2.5)));
        apply_joint_trajectory(&mut arm, &joint_trajectory_message(&[0.3, -0.4]));
        assert_eq!((arm.setpoint.as_slice(), arm.setpoint_velocity.as_slice()), (&[0.3, -0.4][..], &[0.0, 0.0][..]));
        assert_eq!(parse_lengths(&parse(r#"{"gravity":9.81,"lengths":[1,0.5]}"#).unwrap()), Some(vec![1.0, 0.5]));
    }

    fn call(arm: &mut Arm, service: &str, args: &str) -> ServiceResult {
        handle(arm, service, &parse(args).unwrap()).unwrap()
    }

    fn numbers(values: &Json, field: &str) -> Vec<f64> {
        values.get(field).unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect()
    }

    #[test]
    fn set_params_applies_fields_independently_and_always_echoes_current_values() {
        let mut arm = Arm::new(3);
        let query = call(&mut arm, "/arm_sim/set_params", "{}");
        assert!(query.result);
        assert_eq!(query.values.get("gravity").unwrap().as_f64(), Some(9.81));
        assert_eq!(numbers(&query.values, "masses").len(), 3);

        // Wrong-length lengths and a non-numeric gravity are each rejected,
        // but the valid masses in the same request still apply.
        let mixed = call(&mut arm, "/arm_sim/set_params", r#"{"gravity":"heavy","masses":[2,3,4],"lengths":[1,1]}"#);
        assert!(!mixed.result && !mixed.status.is_empty());
        assert_eq!(numbers(&mixed.values, "masses"), vec![2.0, 3.0, 4.0]);
        assert_eq!(numbers(&mixed.values, "lengths"), vec![1.0, 1.0, 1.0]);
        assert_eq!(mixed.values.get("gravity").unwrap().as_f64(), Some(9.81));

        for bad in [r#"{"gravity":-1}"#, r#"{"masses":[1,0,1]}"#, r#"{"lengths":[1,-2,1]}"#] {
            let response = call(&mut arm, "/arm_sim/set_params", bad);
            assert!(!response.result, "{bad} should be rejected");
        }
        let zero_gravity = call(&mut arm, "/arm_sim/set_params", r#"{"gravity":0,"lengths":[0.5,0.4,0.3]}"#);
        assert!(zero_gravity.result);
        assert_eq!(arm.params.gravity, 0.0);
        assert_eq!(arm.params.lengths, vec![0.5, 0.4, 0.3]);
        assert_eq!(arm.params.masses, vec![2.0, 3.0, 4.0]);
    }

    #[test]
    fn set_integrator_and_set_gains_reject_invalid_fields_without_falling_back() {
        let mut arm = Arm::new(2);
        let response = call(&mut arm, "/arm_sim/set_integrator", r#"{"method":"verlet","timestep":0.002}"#);
        assert!(response.result);
        assert_eq!((arm.integrator, arm.timestep), (Integrator::Verlet, 0.002));
        for bad in [r#"{"method":"leapfrog"}"#, r#"{"method":3}"#, r#"{"timestep":0}"#, r#"{"timestep":-0.1}"#] {
            let response = call(&mut arm, "/arm_sim/set_integrator", bad);
            assert!(!response.result, "{bad} should be rejected");
            assert_eq!(response.values.get("method").unwrap().as_str(), Some("verlet"));
            assert_eq!(response.values.get("timestep").unwrap().as_f64(), Some(0.002));
        }
        let partial = call(&mut arm, "/arm_sim/set_integrator", r#"{"method":"bogus","timestep":0.01}"#);
        assert!(!partial.result);
        assert_eq!((arm.integrator, arm.timestep), (Integrator::Verlet, 0.01));

        let gains = call(&mut arm, "/pid_controller/set_gains", r#"{"kp":[1,2],"ki":[3,4],"kd":[5,6]}"#);
        assert!(gains.result);
        let partial = call(&mut arm, "/pid_controller/set_gains", r#"{"kp":[7],"ki":[-1,1],"kd":[8,9]}"#);
        assert!(!partial.result && !partial.status.is_empty());
        assert_eq!(numbers(&partial.values, "kp"), vec![1.0, 2.0]);
        assert_eq!(numbers(&partial.values, "ki"), vec![3.0, 4.0]);
        assert_eq!(numbers(&partial.values, "kd"), vec![8.0, 9.0]);
        assert!(call(&mut arm, "/pid_controller/set_gains", "{}").result);

        // Visualizer-only torque limit: unlimited by default, saturates effort.
        assert_eq!(call(&mut arm, "/arm_sim/set_effort_limit", "{}").values.get("max_effort").unwrap(), &parse("[null,null]").unwrap());
        for bad in [r#"{"max_effort":[5]}"#, r#"{"max_effort":[5,0]}"#, r#"{"max_effort":"x"}"#] {
            assert!(!call(&mut arm, "/arm_sim/set_effort_limit", bad).result, "{bad}");
        }
        assert!(call(&mut arm, "/arm_sim/set_effort_limit", r#"{"max_effort":[2.5,null]}"#).result);
        arm.set_setpoint(&[3.0, 3.0], &[]).unwrap();
        arm.pid.set_enabled(true);
        arm.advance();
        assert_eq!(arm.effort[0], 2.5, "joint 1 saturates at its limit");
        assert!(arm.effort[1].abs() > 2.5, "joint 2 stays unlimited");
        assert!(call(&mut arm, "/arm_sim/set_effort_limit", r#"{"max_effort":null}"#).result);
        assert_eq!(arm.effort_limit, vec![None, None]);
    }

    #[test]
    fn enable_pause_and_reset_report_state_and_joint_states_carry_simulation_time() {
        let mut arm = Arm::new(3);
        let fresh = joint_states_message(&arm);
        assert_eq!(numbers(&fresh, "effort"), vec![0.0; 3], "PID starts disabled");
        for field in ["position", "velocity", "effort"] {
            assert_eq!(numbers(&fresh, field).len(), 3);
        }
        assert_eq!(fresh.get("name").unwrap().as_array().unwrap().len(), 3);

        let enabled = call(&mut arm, "/pid_controller/enable", r#"{"data":true}"#);
        assert_eq!(enabled.values.get("enabled").unwrap().as_bool(), Some(true));
        assert!(!call(&mut arm, "/pid_controller/enable", r#"{"data":"yes"}"#).result);
        assert!(arm.pid.enabled);

        arm.run_for(1.25);
        let stamp = joint_states_message(&arm).get("header").unwrap().get("stamp").unwrap().clone();
        assert_eq!(stamp.get("sec").unwrap().as_f64(), Some(1.0));
        assert!((stamp.get("nanosec").unwrap().as_f64().unwrap() - 2.5e8).abs() < 1e7);

        let paused = call(&mut arm, "/arm_sim/pause", r#"{"data":true}"#);
        assert_eq!(paused.values.get("paused").unwrap().as_bool(), Some(true));
        let frozen = joint_states_message(&arm);
        arm.run_for(1.0);
        assert_eq!(joint_states_message(&arm), frozen, "a paused arm publishes a frozen snapshot");
        assert_eq!(call(&mut arm, "/arm_sim/pause", "{}").values.get("paused").unwrap().as_bool(), Some(true));

        let reset = call(&mut arm, "/arm_sim/reset", "{}");
        assert_eq!(numbers(&reset.values, "position"), vec![0.0; 3]);
        assert_eq!(numbers(&reset.values, "velocity"), vec![0.0; 3]);
        assert_eq!(joint_states_message(&arm).get("header").unwrap().get("stamp").unwrap().get("sec").unwrap().as_f64(), Some(0.0));
    }

    #[test]
    fn joint_trajectory_holds_only_the_final_point_and_ignores_malformed_messages() {
        let mut arm = Arm::new(2);
        apply_joint_trajectory(&mut arm, &parse(r#"{"joint_names":["joint1","joint2"],"points":[{"positions":[9,9],"velocities":[9,9]},{"positions":[0.3,-0.5],"velocities":[0.1,0.2]}]}"#).unwrap());
        assert_eq!((arm.setpoint.clone(), arm.setpoint_velocity.clone()), (vec![0.3, -0.5], vec![0.1, 0.2]));

        for message in [r#"{"points":[{"positions":[1,2]}]}"#, r#"{"points":[{"positions":[1,2],"velocities":[1]}]}"#] {
            apply_joint_trajectory(&mut arm, &parse(message).unwrap());
            assert_eq!(arm.setpoint_velocity, vec![0.0, 0.0], "{message}: velocities default to zero");
        }
        for message in ["{}", r#"{"points":[]}"#, r#"{"points":[{"positions":[5]}]}"#, r#"{"points":[{"positions":["a","b"]}]}"#] {
            apply_joint_trajectory(&mut arm, &parse(message).unwrap());
            assert_eq!(arm.setpoint, vec![1.0, 2.0], "{message} must not change the held setpoint");
        }
    }
}
