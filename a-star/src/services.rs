use crate::astar;
use crate::grid::OccupancyGrid;
use crate::heap;
use crate::json::Json;

pub struct ServiceResult {
    pub result: bool,
    pub values: Json,
    pub status: String,
    /// Set when a successful /plan_path call should also publish on /path.
    pub publish: Option<(&'static str, Json)>,
}

fn ok(values: Json) -> ServiceResult {
    ServiceResult {
        result: true,
        values,
        status: String::new(),
        publish: None,
    }
}

fn err(status: &str) -> ServiceResult {
    ServiceResult {
        result: false,
        values: Json::Object(vec![]),
        status: status.to_string(),
        publish: None,
    }
}

pub fn heapify(args: &Json) -> ServiceResult {
    let values = match args.get("values").and_then(|v| v.as_array()) {
        Some(a) => a,
        None => return err("missing 'values' array"),
    };
    let nums: Vec<f64> = values.iter().filter_map(|v| v.as_f64()).collect();
    if nums.len() != values.len() {
        return err("'values' must be an array of numbers");
    }
    let heap = heap::heapify(nums);
    ok(Json::obj(vec![(
        "heap",
        Json::Array(heap.into_iter().map(Json::Number).collect()),
    )]))
}

pub fn heap_sort(args: &Json) -> ServiceResult {
    let numbers = match args.get("numbers").and_then(|v| v.as_array()) {
        Some(a) => a,
        None => return err("missing 'numbers' array"),
    };
    let nums: Vec<f64> = numbers.iter().filter_map(|v| v.as_f64()).collect();
    if nums.len() != numbers.len() {
        return err("'numbers' must be an array of numbers");
    }
    let sorted = heap::heap_sort(nums);
    ok(Json::obj(vec![(
        "sorted",
        Json::Array(sorted.into_iter().map(Json::Number).collect()),
    )]))
}

fn pose_xy(pose_stamped: &Json) -> Option<(f64, f64)> {
    let pose = pose_stamped.get("pose")?;
    let position = pose.get("position")?;
    let x = position.get("x")?.as_f64()?;
    let y = position.get("y")?.as_f64()?;
    Some((x, y))
}

fn pose_stamped_json(x: f64, y: f64) -> Json {
    Json::obj(vec![
        ("header", Json::obj(vec![("frame_id", Json::String("map".into()))])),
        (
            "pose",
            Json::obj(vec![
                (
                    "position",
                    Json::obj(vec![
                        ("x", Json::Number(x)),
                        ("y", Json::Number(y)),
                        ("z", Json::Number(0.0)),
                    ]),
                ),
                (
                    "orientation",
                    Json::obj(vec![
                        ("x", Json::Number(0.0)),
                        ("y", Json::Number(0.0)),
                        ("z", Json::Number(0.0)),
                        ("w", Json::Number(1.0)),
                    ]),
                ),
            ]),
        ),
    ])
}

/// Finds the closest free cell to `goal` within `tolerance` world units,
/// preferring `goal` itself. Used so a goal pose that doesn't land exactly
/// on a free cell center can still be planned to.
fn snap_to_free(grid: &OccupancyGrid, cell: (i64, i64), tolerance: f64) -> Option<(i64, i64)> {
    if grid.is_free(cell.0, cell.1) {
        return Some(cell);
    }
    let radius = (tolerance / grid.resolution).ceil() as i64;
    if radius <= 0 {
        return None;
    }
    let mut best: Option<((i64, i64), i64)> = None;
    for dy in -radius..=radius {
        for dx in -radius..=radius {
            let candidate = (cell.0 + dx, cell.1 + dy);
            if !grid.is_free(candidate.0, candidate.1) {
                continue;
            }
            let dist2 = dx * dx + dy * dy;
            if radius * radius < dist2 {
                continue;
            }
            if best.map(|(_, d)| dist2 < d).unwrap_or(true) {
                best = Some((candidate, dist2));
            }
        }
    }
    best.map(|(c, _)| c)
}

pub fn plan_path(args: &Json, map: Option<&OccupancyGrid>) -> ServiceResult {
    let grid = match map {
        Some(g) => g,
        None => return err("no map received yet"),
    };

    let (start_json, goal_json) = match (args.get("start"), args.get("goal")) {
        (Some(s), Some(g)) => (s, g),
        _ => return err("missing 'start' or 'goal'"),
    };
    let (start_x, start_y) = match pose_xy(start_json) {
        Some(p) => p,
        None => return err("malformed 'start' pose"),
    };
    let (goal_x, goal_y) = match pose_xy(goal_json) {
        Some(p) => p,
        None => return err("malformed 'goal' pose"),
    };
    let tolerance = args.get("tolerance").and_then(|v| v.as_f64()).unwrap_or(0.0);

    let start_cell = grid.world_to_cell(start_x, start_y);
    let goal_cell_raw = grid.world_to_cell(goal_x, goal_y);

    if !grid.in_bounds(start_cell.0, start_cell.1) {
        return err("start is outside the map");
    }
    if !grid.in_bounds(goal_cell_raw.0, goal_cell_raw.1) {
        return err("goal is outside the map");
    }
    if !grid.is_free(start_cell.0, start_cell.1) {
        return err("start is blocked");
    }
    let goal_cell = match snap_to_free(grid, goal_cell_raw, tolerance) {
        Some(c) => c,
        None => return err("goal is blocked"),
    };

    let path = match astar::plan(grid, start_cell, goal_cell) {
        Some(p) => p,
        None => return err("goal is unreachable"),
    };

    let poses: Vec<Json> = path
        .iter()
        .map(|&(cx, cy)| {
            let (wx, wy) = grid.cell_to_world(cx, cy);
            pose_stamped_json(wx, wy)
        })
        .collect();

    let plan_json = Json::obj(vec![
        ("header", Json::obj(vec![("frame_id", Json::String("map".into()))])),
        ("poses", Json::Array(poses.clone())),
    ]);

    let mut result = ok(Json::obj(vec![("plan", plan_json.clone())]));
    result.publish = Some(("/path", plan_json));
    result
}

pub fn dispatch(service: &str, args: &Json, map: Option<&OccupancyGrid>) -> ServiceResult {
    match service {
        "/heapify" => heapify(args),
        "/heap_sort" => heap_sort(args),
        "/plan_path" => plan_path(args, map),
        _ => err(&format!("unknown service '{}'", service)),
    }
}
