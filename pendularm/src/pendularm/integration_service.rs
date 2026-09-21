//! JSON-facing contract for `/arm_sim/integration_step`.
//!
//! This thin adapter owns request validation and response shape. The parser
//! and solvers remain in `integration`, where they can be used without JSON.

use crate::json::Json;
use crate::pendularm::integration::{step, Expression, Integrator, State};

#[derive(Debug, Clone)]
pub struct Response {
    pub result: bool,
    pub status: String,
    pub values: Json,
}

fn failure(message: impl Into<String>) -> Response {
    Response { result: false, status: message.into(), values: Json::Object(vec![]) }
}

fn number(args: &Json, field: &str) -> Result<f64, Response> {
    args.get(field)
        .and_then(Json::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| failure(format!("'{}' must be a finite number", field)))
}

/// Implements the standalone checkpoint service without touching live-arm state.
pub fn handle(args: &Json) -> Response {
    let function_text = match args.get("function").and_then(Json::as_str) {
        Some(text) => text,
        None => return failure("'function' must be a string"),
    };
    let function = match Expression::parse(function_text) {
        Ok(expression) => expression,
        Err(error) => return failure(format!("invalid function: {}", error)),
    };
    let x0 = match number(args, "x0") { Ok(value) => value, Err(error) => return error };
    let xdot0 = match args.get("xdot0") {
        None => 0.0,
        Some(_) => match number(args, "xdot0") { Ok(value) => value, Err(error) => return error },
    };
    let dt = match number(args, "dt") { Ok(value) if value > 0.0 => value, Ok(_) => return failure("'dt' must be positive"), Err(error) => return error };
    let steps = match args.get("steps").and_then(Json::as_f64) {
        Some(value) if value.is_finite() && value > 0.0 && value.fract() == 0.0 && value <= u64::MAX as f64 => value as u64,
        _ => return failure("'steps' must be a positive integer"),
    };
    let integrator = match args.get("integrator").and_then(Json::as_str).and_then(Integrator::parse) {
        Some(method) => method,
        None => return failure("'integrator' must be one of euler, midpoint, verlet, or rk4"),
    };

    let mut time = 0.0;
    let mut state = State { position: x0, velocity: xdot0 };
    let mut times = Vec::with_capacity(steps as usize + 1);
    let mut positions = Vec::with_capacity(steps as usize + 1);
    let mut velocities = Vec::with_capacity(steps as usize + 1);
    times.push(Json::Number(time));
    positions.push(Json::Number(state.position));
    velocities.push(Json::Number(state.velocity));
    for _ in 0..steps {
        state = step(integrator, time, state, dt, |t, _, _| function.evaluate(t));
        time += dt;
        times.push(Json::Number(time));
        positions.push(Json::Number(state.position));
        velocities.push(Json::Number(state.velocity));
    }
    Response {
        result: true,
        status: String::new(),
        values: Json::obj(vec![
            ("times", Json::Array(times)),
            ("positions", Json::Array(positions)),
            ("velocities", Json::Array(velocities)),
        ]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn success_includes_the_initial_state_and_every_requested_step() {
        let response = handle(&parse(r#"{"function":"1", "x0":2, "xdot0":3, "dt":0.5, "steps":2, "integrator":"euler"}"#).unwrap());
        assert!(response.result);
        assert_eq!(response.status, "");
        let positions = response.values.get("positions").unwrap().as_array().unwrap();
        let velocities = response.values.get("velocities").unwrap().as_array().unwrap();
        assert_eq!(positions.len(), 3);
        assert_eq!(positions[0].as_f64(), Some(2.0));
        assert_eq!(velocities[0].as_f64(), Some(3.0));
        assert_eq!(positions[1].as_f64(), Some(3.5));
        assert_eq!(velocities[2].as_f64(), Some(4.0));
    }

    #[test]
    fn bad_requests_fail_with_status_and_no_values() {
        for request in [
            r#"{"function":"wat(t)","x0":0,"dt":1,"steps":1,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":0,"steps":1,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":1,"steps":0,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":1,"steps":1,"integrator":"bogus"}"#,
        ] {
            let response = handle(&parse(request).unwrap());
            assert!(!response.result);
            assert!(!response.status.is_empty());
            assert_eq!(response.values, Json::Object(vec![]));
        }
    }

    #[test]
    fn omitted_initial_velocity_defaults_to_zero() {
        let response = handle(&parse(r#"{"function":"0","x0":4,"dt":0.1,"steps":1,"integrator":"rk4"}"#).unwrap());
        assert!(response.result);
        assert_eq!(response.values.get("velocities").unwrap().as_array().unwrap()[0].as_f64(), Some(0.0));
    }
}
