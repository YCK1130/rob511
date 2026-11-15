use super::requests::{chain_request, step_settings, target, tolerances, ChainRequest};
use crate::chain::Chain;
use crate::ik::{solve, step, Solution};
use crate::json::Json;
use crate::services::{numbers_json, ok, rejected, ServiceResult};
use crate::urdf::{parse_robot, Robot};

pub const ROBOT_JACOBIAN: &str = "/ik/robot_jacobian";
pub const SOLVE_ROBOT_STEP: &str = "/ik/solve_robot_step";
pub const SOLVE_ROBOT: &str = "/ik/solve_robot";

pub struct LoadedDescription {
    pub version: u64,
    pub robot: Result<Robot, String>,
}

impl Default for LoadedDescription {
    fn default() -> Self {
        LoadedDescription { version: 0, robot: Err("robot_description has never been set".into()) }
    }
}

impl LoadedDescription {
    pub fn parse(value: &Json, version: u64) -> LoadedDescription {
        let robot = value.as_str().ok_or_else(|| "robot_description is not a JSON string".to_string()).and_then(parse_robot);
        LoadedDescription { version, robot }
    }

    pub fn handle(&self, service: &str, args: &Json) -> Option<ServiceResult> {
        let handler: fn(&Robot, &Json) -> Result<ServiceResult, String> = match service {
            ROBOT_JACOBIAN => robot_jacobian,
            SOLVE_ROBOT_STEP => solve_robot_step,
            SOLVE_ROBOT => solve_robot,
            _ => return None,
        };
        let outcome = match &self.robot {
            Ok(robot) => handler(robot, args).unwrap_or_else(|error| rejected(error, Json::Object(vec![]))),
            Err(error) => rejected(format!("no valid robot loaded: {}", error), Json::Object(vec![])),
        };
        Some(self.stamped(outcome))
    }

    fn stamped(&self, mut outcome: ServiceResult) -> ServiceResult {
        if let Json::Object(fields) = &mut outcome.values {
            fields.push(("description_version".into(), Json::Number(self.version as f64)));
        }
        outcome
    }
}

fn robot_jacobian(robot: &Robot, args: &Json) -> Result<ServiceResult, String> {
    let ChainRequest { chain, q } = chain_request(robot, args)?;
    let rows = chain.jacobian(&q).iter().map(|row| numbers_json(row)).collect();
    Ok(ok(Json::obj(vec![
        ("joint_names", names_json(&chain)),
        ("jacobian", Json::Array(rows)),
        ("endeffector_frame", Json::String(chain.endeffector.clone())),
    ])))
}

fn solve_robot_step(robot: &Robot, args: &Json) -> Result<ServiceResult, String> {
    let ChainRequest { chain, q } = chain_request(robot, args)?;
    let settings = step_settings(args)?;
    let goal = target(args, settings.position_only)?;
    let next = step(&chain, &q, &goal, &settings);
    Ok(ok(Json::obj(vec![
        ("configuration_solution", configuration_json(&chain, &next)),
        ("endeffector_frame", Json::String(chain.endeffector.clone())),
    ])))
}

fn solve_robot(robot: &Robot, args: &Json) -> Result<ServiceResult, String> {
    let ChainRequest { chain, q } = chain_request(robot, args)?;
    let settings = step_settings(args)?;
    let goal = target(args, settings.position_only)?;
    let limits = tolerances(args, settings.position_only)?;
    let solution = solve(&chain, &q, &goal, &settings, &limits);
    Ok(solution_result(&chain, &solution))
}

fn solution_result(chain: &Chain, solution: &Solution) -> ServiceResult {
    let status = if solution.converged {
        "converged".to_string()
    } else {
        format!("did not converge after {} iterations", solution.iterations)
    };
    let values = Json::obj(vec![
        ("configuration_solution", configuration_json(chain, &solution.configuration)),
        ("converged", Json::Bool(solution.converged)),
        (
            "final_error",
            Json::obj(vec![
                ("position", Json::Number(solution.error.position)),
                ("orientation", solution.error.orientation.map_or(Json::Null, Json::Number)),
            ]),
        ),
        ("iterations", Json::Number(solution.iterations as f64)),
        ("endeffector_frame", Json::String(chain.endeffector.clone())),
    ]);
    ServiceResult { result: solution.converged, status, values, publishes: vec![] }
}

fn names_json(chain: &Chain) -> Json {
    Json::Array(chain.joint_names().into_iter().map(Json::String).collect())
}

fn configuration_json(chain: &Chain, q: &[f64]) -> Json {
    Json::obj(vec![("name", names_json(chain)), ("position", numbers_json(q))])
}
