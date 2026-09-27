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
    let x0 = match args.get("x0") {
        None => 0.0,
        Some(_) => match number(args, "x0") { Ok(value) => value, Err(error) => return error },
    };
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

    fn numbers(response: &Response, field: &str) -> Vec<f64> {
        response.values.get(field).unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect()
    }

    #[test]
    fn returns_steps_plus_one_samples_starting_from_the_initial_state() {
        let response = handle(&parse(r#"{"function":"1","x0":2,"xdot0":3,"dt":0.5,"steps":4,"integrator":"euler"}"#).unwrap());
        assert!(response.result && response.status.is_empty());
        assert_eq!(numbers(&response, "times"), vec![0.0, 0.5, 1.0, 1.5, 2.0]);
        assert_eq!(numbers(&response, "positions"), vec![2.0, 3.5, 5.25, 7.25, 9.5]);
        assert_eq!(numbers(&response, "velocities"), vec![3.0, 3.5, 4.0, 4.5, 5.0]);

        let defaulted = handle(&parse(r#"{"function":"t","x0":4,"dt":0.1,"steps":1,"integrator":"rk4"}"#).unwrap());
        assert_eq!(numbers(&defaulted, "velocities")[0], 0.0, "xdot0 defaults to 0");
    }

    #[test]
    fn rejects_bad_requests_with_a_status_and_stays_usable() {
        for request in [
            r#"{"function":"wat(t)","x0":0,"dt":1,"steps":1,"integrator":"euler"}"#,
            r#"{"function":"(t","x0":0,"dt":1,"steps":1,"integrator":"euler"}"#,
            r#"{"function":"","x0":0,"dt":1,"steps":1,"integrator":"euler"}"#,
            r#"{"x0":0,"dt":1,"steps":1,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":0,"steps":1,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":-0.1,"steps":1,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":1,"steps":0,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":1,"steps":1.5,"integrator":"euler"}"#,
            r#"{"function":"t","x0":0,"dt":1,"steps":1,"integrator":"bogus"}"#,
            r#"{"function":"t","x0":0,"dt":1,"steps":1}"#,
        ] {
            let response = handle(&parse(request).unwrap());
            assert!(!response.result && !response.status.is_empty(), "{request} was accepted");
        }
        assert!(handle(&parse(r#"{"function":"t","x0":0,"dt":1,"steps":1,"integrator":"verlet"}"#).unwrap()).result);
    }
}
