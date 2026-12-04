use super::requests::{configuration, names_base, scene};
use crate::configuration_space::ConfigurationSpace;
use crate::json::Json;
use crate::random::{Xorshift, DEFAULT_SEED};
use crate::robot_model::{RobotModel, Validity};
use crate::rrt_connect::{rrt_connect, Budget, Outcome, State};
use crate::services::{iteration_limit, numbers_json, ok, positive_number, rejected, seed, ServiceResult};
use crate::urdf::parse_robot;
use std::time::{Duration, Instant};

pub const PLAN_MOTION: &str = "/plan_motion";
pub const CHECK_STATE_VALIDITY: &str = "/check_state_validity";
pub const TIME_LIMIT: Duration = Duration::from_secs(15);
const DEFAULT_STEP_SIZE: f64 = 0.2;
const DEFAULT_MAX_ITERATIONS: u64 = 2000;

pub struct LoadedDescription {
    pub version: u64,
    pub model: Result<RobotModel, String>,
}

impl Default for LoadedDescription {
    fn default() -> Self {
        LoadedDescription { version: 0, model: Err("robot_description has never been set".into()) }
    }
}

impl LoadedDescription {
    pub fn parse(value: &Json, version: u64) -> LoadedDescription {
        let robot = value.as_str().ok_or_else(|| "robot_description is not a JSON string".to_string()).and_then(parse_robot);
        LoadedDescription { version, model: robot.map(RobotModel::new) }
    }

    pub fn handle(&self, service: &str, args: &Json) -> Option<ServiceResult> {
        let handler: fn(&RobotModel, &Json) -> Result<ServiceResult, String> = match service {
            PLAN_MOTION => plan_motion,
            CHECK_STATE_VALIDITY => check_state_validity,
            _ => return None,
        };
        let outcome = match &self.model {
            Ok(model) => handler(model, args).unwrap_or_else(|error| rejected(error, Json::Object(vec![]))),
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

fn check_state_validity(model: &RobotModel, args: &Json) -> Result<ServiceResult, String> {
    let scene = scene(args.get("scene"))?;
    let space = ConfigurationSpace::new(model, &scene, names_base(args.get("configuration")));
    let state = configuration(&space, args.get("configuration"), "'configuration'")?;
    let validity = space.validity(&state);
    Ok(ok(Json::obj(vec![("valid", Json::Bool(validity == Validity::Valid)), ("reason", Json::String(validity.reason().into()))])))
}

fn plan_motion(model: &RobotModel, args: &Json) -> Result<ServiceResult, String> {
    let scene = scene(args.get("scene"))?;
    let base_dofs = match args.get("base_dofs") {
        None => false,
        Some(value) => value.as_bool().ok_or("'base_dofs' must be a boolean")?,
    };
    let space = ConfigurationSpace::new(model, &scene, base_dofs);
    let start = configuration(&space, args.get("start"), "'start'")?;
    let goal = configuration(&space, args.get("goal"), "'goal'")?;
    let budget = Budget {
        max_iterations: iteration_limit(args, DEFAULT_MAX_ITERATIONS)?,
        step_size: positive_number(args, "step_size", DEFAULT_STEP_SIZE)?,
        deadline: Instant::now() + TIME_LIMIT,
    };
    for (label, state) in [("start", &start), ("goal", &goal)] {
        let validity = space.validity(state);
        if validity != Validity::Valid {
            return Ok(not_found(format!("{} configuration is invalid: {}", label, validity.reason())));
        }
    }
    let search = rrt_connect(&space, &start, &goal, &budget, &mut Xorshift::seeded(seed(args, DEFAULT_SEED)));
    Ok(match search.outcome {
        Outcome::Found(path) => ok(Json::obj(vec![("found", Json::Bool(true)), ("trajectory", trajectory_json(&space.names(), &space.densify(&path)))])),
        Outcome::NoPath(reason) => not_found(reason),
    })
}

pub fn trajectory_json(names: &[String], points: &[State]) -> Json {
    Json::obj(vec![
        ("joint_names", Json::Array(names.iter().cloned().map(Json::String).collect())),
        ("points", Json::Array(points.iter().map(|point| Json::obj(vec![("positions", numbers_json(point))])).collect())),
    ])
}

fn not_found(reason: String) -> ServiceResult {
    ServiceResult { result: true, status: reason, values: Json::obj(vec![("found", Json::Bool(false))]), publishes: vec![] }
}
