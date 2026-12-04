use crate::json::Json;
use crate::plane::{Circle, Point, Rectangle, World};
use crate::random::DEFAULT_SEED;
use crate::services::{iteration_limit, number, number_list, positive_number, seed};

const DEFAULT_STEP_SIZE: f64 = 0.25;
const DEFAULT_MAX_ITERATIONS: u64 = 5000;

pub struct PathRequest {
    pub world: World,
    pub start: Point,
    pub goal: Point,
    pub step_size: f64,
    pub max_iterations: u64,
    pub seed: u64,
}

pub fn path_request(args: &Json) -> Result<PathRequest, String> {
    Ok(PathRequest {
        start: point(args.get("start"), "'start'")?,
        goal: point(args.get("goal"), "'goal'")?,
        world: World { boundary: boundary(args.get("boundary"))?, obstacles: obstacles(args.get("obstacles"))? },
        step_size: positive_number(args, "step_size", DEFAULT_STEP_SIZE)?,
        max_iterations: iteration_limit(args, DEFAULT_MAX_ITERATIONS)?,
        seed: seed(args, DEFAULT_SEED),
    })
}

fn point(value: Option<&Json>, what: &str) -> Result<Point, String> {
    let numbers = number_list(value, 2, what)?;
    Ok([numbers[0], numbers[1]])
}

fn boundary(value: Option<&Json>) -> Result<Rectangle, String> {
    let boundary = value.filter(|value| matches!(value, Json::Object(_))).ok_or("'boundary' must be an object with 'min' and 'max'")?;
    Ok(Rectangle { min: point(boundary.get("min"), "'boundary.min'")?, max: point(boundary.get("max"), "'boundary.max'")? })
}

fn obstacles(value: Option<&Json>) -> Result<Vec<Circle>, String> {
    let entries = value.and_then(Json::as_array).ok_or("'obstacles' must be a list")?;
    entries
        .iter()
        .enumerate()
        .map(|(index, entry)| {
            let what = format!("obstacles[{}]", index);
            if !matches!(entry, Json::Object(_)) {
                return Err(format!("{} must be an object", what));
            }
            let center = point(entry.get("center"), &format!("{}.center", what))?;
            let radius = number(entry, "radius").map_err(|error| format!("{}: {}", what, error))?;
            Ok(Circle { center, radius })
        })
        .collect()
}
