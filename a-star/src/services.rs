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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    fn is_min_heap(values: &[f64]) -> bool {
        for i in 0..values.len() {
            let l = 2 * i + 1;
            let r = 2 * i + 2;
            if l < values.len() && values[i] > values[l] {
                return false;
            }
            if r < values.len() && values[i] > values[r] {
                return false;
            }
        }
        true
    }

    #[test]
    fn heapify_happy_path() {
        let args = parse(r#"{"values":[3.0,1.0,2.0]}"#).unwrap();
        let r = heapify(&args);
        assert!(r.result);
        let heap: Vec<f64> = r
            .values
            .get("heap")
            .unwrap()
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        assert!(is_min_heap(&heap));
    }

    #[test]
    fn heapify_missing_values_field_fails_cleanly() {
        let args = parse(r#"{}"#).unwrap();
        let r = heapify(&args);
        assert!(!r.result);
        assert!(!r.status.is_empty());
    }

    #[test]
    fn heapify_rejects_non_numeric_entries() {
        let args = parse(r#"{"values":[1.0,"oops",3.0]}"#).unwrap();
        let r = heapify(&args);
        assert!(!r.result);
    }

    #[test]
    fn heap_sort_happy_path_with_duplicates_and_negatives() {
        let args = parse(r#"{"numbers":[3.0,1.0,2.0,-5.5,0.0,2.0]}"#).unwrap();
        let r = heap_sort(&args);
        assert!(r.result);
        let sorted: Vec<f64> = r
            .values
            .get("sorted")
            .unwrap()
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_f64().unwrap())
            .collect();
        assert_eq!(sorted, vec![-5.5, 0.0, 1.0, 2.0, 2.0, 3.0]);
    }

    #[test]
    fn dispatch_unknown_service_fails_cleanly() {
        let args = parse("{}").unwrap();
        let r = dispatch("/does_not_exist", &args, None);
        assert!(!r.result);
    }

    fn corridor_grid() -> OccupancyGrid {
        // 5x5, resolution 1.0, origin (0,0); obstacle column at x=2 except a
        // gap at y=2, mirroring the demo map shape used elsewhere.
        let rows: [[i64; 5]; 5] = [
            [0, 0, 0, 0, 0],
            [0, 0, 100, 0, 0],
            [0, 0, 0, 0, 0],
            [0, 0, 100, 0, 0],
            [0, 0, 0, 0, 0],
        ];
        let mut data = Vec::new();
        for row in rows.iter() {
            data.extend_from_slice(row);
        }
        OccupancyGrid {
            resolution: 1.0,
            width: 5,
            height: 5,
            origin_x: 0.0,
            origin_y: 0.0,
            data,
        }
    }

    fn pose(x: f64, y: f64) -> Json {
        Json::obj(vec![(
            "pose",
            Json::obj(vec![("position", Json::obj(vec![("x", Json::Number(x)), ("y", Json::Number(y))]))]),
        )])
    }

    #[test]
    fn plan_path_no_map_yet() {
        let args = Json::obj(vec![("start", pose(0.5, 0.5)), ("goal", pose(0.5, 0.5)), ("tolerance", Json::Number(0.0))]);
        let r = plan_path(&args, None);
        assert!(!r.result);
        assert_eq!(r.status, "no map received yet");
    }

    #[test]
    fn plan_path_start_equals_goal_single_cell() {
        let grid = corridor_grid();
        let args = Json::obj(vec![("start", pose(0.5, 0.5)), ("goal", pose(0.5, 0.5)), ("tolerance", Json::Number(0.0))]);
        let r = plan_path(&args, Some(&grid));
        assert!(r.result);
        assert_eq!(r.values.get("plan").unwrap().get("poses").unwrap().as_array().unwrap().len(), 1);
        // start == goal must not trigger a /path publish per spec silence on redundant publishes... actually
        // the spec only forbids publishing on *failure*; a degenerate success still publishes.
        assert!(r.publish.is_some());
    }

    #[test]
    fn plan_path_blocked_start_fails_without_publish() {
        let grid = corridor_grid();
        let args = Json::obj(vec![("start", pose(2.5, 1.5)), ("goal", pose(0.5, 0.5)), ("tolerance", Json::Number(0.0))]);
        let r = plan_path(&args, Some(&grid));
        assert!(!r.result);
        assert!(r.publish.is_none());
    }

    #[test]
    fn plan_path_goal_outside_map_fails() {
        let grid = corridor_grid();
        let args = Json::obj(vec![("start", pose(0.5, 0.5)), ("goal", pose(500.0, 500.0)), ("tolerance", Json::Number(0.0))]);
        let r = plan_path(&args, Some(&grid));
        assert!(!r.result);
        assert_eq!(r.status, "goal is outside the map");
    }

    #[test]
    fn plan_path_blocked_goal_without_tolerance_fails() {
        let grid = corridor_grid();
        let args = Json::obj(vec![("start", pose(0.5, 0.5)), ("goal", pose(2.5, 1.5)), ("tolerance", Json::Number(0.0))]);
        let r = plan_path(&args, Some(&grid));
        assert!(!r.result);
        assert_eq!(r.status, "goal is blocked");
    }

    #[test]
    fn plan_path_blocked_goal_with_tolerance_snaps_to_free_cell() {
        let grid = corridor_grid();
        let args = Json::obj(vec![("start", pose(0.5, 0.5)), ("goal", pose(2.5, 1.5)), ("tolerance", Json::Number(1.0))]);
        let r = plan_path(&args, Some(&grid));
        assert!(r.result);
    }

    #[test]
    fn plan_path_success_publishes_path_matching_plan() {
        let grid = corridor_grid();
        let args = Json::obj(vec![("start", pose(0.5, 0.5)), ("goal", pose(3.5, 3.5)), ("tolerance", Json::Number(0.0))]);
        let r = plan_path(&args, Some(&grid));
        assert!(r.result);
        let (topic, payload) = r.publish.unwrap();
        assert_eq!(topic, "/path");
        assert_eq!(&payload, r.values.get("plan").unwrap());
    }

    #[test]
    fn plan_path_malformed_pose_fails_cleanly() {
        let grid = corridor_grid();
        let args = Json::obj(vec![
            ("start", Json::obj(vec![("nope", Json::Null)])),
            ("goal", pose(0.5, 0.5)),
            ("tolerance", Json::Number(0.0)),
        ]);
        let r = plan_path(&args, Some(&grid));
        assert!(!r.result);
    }
}
