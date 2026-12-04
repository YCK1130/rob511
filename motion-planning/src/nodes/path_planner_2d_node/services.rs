use super::requests::{path_request, PathRequest};
use crate::json::Json;
use crate::random::Xorshift;
use crate::rrt_connect::{rrt_connect, Budget, Outcome};
use crate::services::{err, numbers_json, ok, ServiceResult};
use std::time::{Duration, Instant};

pub const PLAN_PATH_2D: &str = "/plan_path_2d";
pub const TIME_LIMIT: Duration = Duration::from_secs(15);

pub fn plan_path_2d(args: &Json) -> ServiceResult {
    match path_request(args) {
        Ok(request) => plan(&request),
        Err(error) => err(error),
    }
}

fn plan(request: &PathRequest) -> ServiceResult {
    if !request.world.point_valid(request.start) {
        return not_found("start is outside the boundary or inside an obstacle");
    }
    if !request.world.point_valid(request.goal) {
        return not_found("goal is outside the boundary or inside an obstacle");
    }
    let budget = Budget { max_iterations: request.max_iterations, step_size: request.step_size, deadline: Instant::now() + TIME_LIMIT };
    let search = rrt_connect(&request.world, &request.start, &request.goal, &budget, &mut Xorshift::seeded(request.seed));
    match search.outcome {
        Outcome::Found(path) => ok(Json::obj(vec![
            ("found", Json::Bool(true)),
            ("path", Json::Array(path.iter().map(|point| numbers_json(point)).collect())),
        ])),
        Outcome::NoPath(reason) => not_found(&reason),
    }
}

fn not_found(reason: &str) -> ServiceResult {
    ServiceResult { result: true, status: reason.to_string(), values: Json::obj(vec![("found", Json::Bool(false))]), publishes: vec![] }
}
