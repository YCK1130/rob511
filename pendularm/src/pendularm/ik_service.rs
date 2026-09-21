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
    fn solves_a_reachable_2_link_target() {
        let arm = Arm::new(2);
        let response = handle(&arm, &parse(r#"{"x":1.0,"y":1.0}"#).unwrap());
        assert!(response.result);
        assert_eq!(response.values.get("positions").unwrap().as_array().unwrap().len(), 2);
    }

    #[test]
    fn rejects_missing_coordinates_with_empty_values() {
        let arm = Arm::new(2);
        let response = handle(&arm, &parse(r#"{"y":1.0}"#).unwrap());
        assert!(!response.result);
        assert!(!response.status.is_empty());
        assert_eq!(response.values, Json::Object(vec![]));
    }

    #[test]
    fn rejects_unreachable_target() {
        let arm = Arm::new(2);
        let response = handle(&arm, &parse(r#"{"x":5.0,"y":5.0}"#).unwrap());
        assert!(!response.result);
    }

    #[test]
    fn fetches_link_lengths_fresh_instead_of_caching_them() {
        let mut arm = Arm::new(2);
        arm.params.lengths = vec![3.0, 3.0];
        let first = handle(&arm, &parse(r#"{"x":5.0,"y":0.0}"#).unwrap());
        assert!(first.result, "should reach with the current 3.0/3.0 lengths");
        arm.params.lengths = vec![1.0, 1.0];
        let second = handle(&arm, &parse(r#"{"x":5.0,"y":0.0}"#).unwrap());
        assert!(!second.result, "an unchanged, stale lengths cache would still report this reachable");
    }
}
