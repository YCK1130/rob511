//! rosbridge service-contract adapter for `/ik/solve`.
//!
//! Fetches `arm.params.lengths` fresh on every call (never cached here or in
//! [`ik`]), so a concurrent `/arm_sim/set_params` is always reflected.

use crate::json::Json;
use crate::pendularm::arm::Arm;
use crate::pendularm::ik;
use crate::pendularm::integration_service::Response;

fn failure(message: impl Into<String>) -> Response {
    Response { result: false, status: message.into(), values: Json::Object(vec![]) }
}

fn number(args: &Json, field: &str) -> Result<f64, String> {
    args.get(field)
        .and_then(Json::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| format!("'{}' must be a finite number", field))
}

pub fn handle(arm: &Arm, args: &Json) -> Response {
    let x = match number(args, "x") { Ok(value) => value, Err(error) => return failure(error) };
    let y = match number(args, "y") { Ok(value) => value, Err(error) => return failure(error) };
    let phi = match args.get("phi") {
        None => None,
        Some(_) => match number(args, "phi") { Ok(value) => Some(value), Err(error) => return failure(error) },
    };
    match ik::solve(&arm.params.lengths, x, y, phi) {
        Ok(positions) => Response {
            result: true,
            status: String::new(),
            values: Json::obj(vec![("positions", Json::Array(positions.into_iter().map(Json::Number).collect()))]),
        },
        Err(error) => failure(error),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn solves_with_fresh_link_lengths_and_rejects_bad_requests() {
        let mut arm = Arm::new(3);
        let solved = handle(&arm, &parse(r#"{"x":1.2,"y":1.4,"phi":0.5}"#).unwrap());
        assert!(solved.result && solved.status.is_empty());
        let q: Vec<f64> = solved.values.get("positions").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        let (x, y) = ik::forward_kinematics(&arm.params.lengths, &q);
        assert!((x - 1.2).abs() < 1e-9 && (y - 1.4).abs() < 1e-9 && (q.iter().sum::<f64>() - 0.5).abs() < 1e-9);

        arm.params.lengths = vec![0.5, 0.5, 0.5];
        assert!(!handle(&arm, &parse(r#"{"x":1.2,"y":1.4,"phi":0.5}"#).unwrap()).result, "shrunk links must be used on the next call");

        for request in [r#"{"y":1}"#, r#"{"x":1}"#, r#"{"x":"1","y":0}"#, r#"{"x":1,"y":0,"phi":"up"}"#, r#"{"x":9,"y":0}"#] {
            let response = handle(&arm, &parse(request).unwrap());
            assert!(!response.result && !response.status.is_empty(), "{request} accepted");
        }
    }
}
