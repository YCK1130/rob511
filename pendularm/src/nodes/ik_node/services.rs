//! The `ik` node's JSON contract for `/ik/solve`: the server-side handler,
//! and the request/response helpers other nodes use to call it.
//!
//! Takes the link lengths as an argument rather than caching them: the node
//! fetches them fresh from `/arm_sim/set_params` on every call, so a
//! concurrent parameter change is always reflected.

use crate::ik;
use crate::json::Json;
use crate::services::{err, number, numbers_json, ok, optional_number, parse_numbers, ServiceResult};

pub fn handle(lengths: &[f64], args: &Json) -> ServiceResult {
    let parsed = number(args, "x").and_then(|x| Ok((x, number(args, "y")?, optional_number(args, "phi")?)));
    let (x, y, phi) = match parsed {
        Ok(request) => request,
        Err(error) => return err(error),
    };
    match ik::solve(lengths, x, y, phi) {
        Ok(positions) => ok(Json::obj(vec![("positions", numbers_json(&positions))])),
        Err(error) => err(error),
    }
}

/// An `/ik/solve` request; `phi` only when given.
pub fn solve_request(x: f64, y: f64, phi: Option<f64>) -> Json {
    let mut fields = vec![("x", Json::Number(x)), ("y", Json::Number(y))];
    if let Some(phi) = phi {
        fields.push(("phi", Json::Number(phi)));
    }
    Json::obj(fields)
}

/// The joint positions from a successful `/ik/solve` response.
pub fn parse_solution(values: &Json) -> Option<Vec<f64>> {
    parse_numbers(values.get("positions")?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn solves_with_given_link_lengths_and_rejects_bad_requests() {
        let mut lengths = vec![1.0, 1.0, 1.0];
        let solved = handle(&lengths, &parse(r#"{"x":1.2,"y":1.4,"phi":0.5}"#).unwrap());
        assert!(solved.result && solved.status.is_empty());
        let q: Vec<f64> = solved.values.get("positions").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        let (x, y) = ik::forward_kinematics(&lengths, &q);
        assert!((x - 1.2).abs() < 1e-9 && (y - 1.4).abs() < 1e-9 && (q.iter().sum::<f64>() - 0.5).abs() < 1e-9);

        lengths = vec![0.5, 0.5, 0.5];
        assert!(!handle(&lengths, &parse(r#"{"x":1.2,"y":1.4,"phi":0.5}"#).unwrap()).result, "shrunk links must be used on the next call");

        for request in [r#"{"y":1}"#, r#"{"x":1}"#, r#"{"x":"1","y":0}"#, r#"{"x":1,"y":0,"phi":"up"}"#, r#"{"x":9,"y":0}"#] {
            let response = handle(&lengths, &parse(request).unwrap());
            assert!(!response.result && !response.status.is_empty(), "{request} accepted");
        }
    }
}
