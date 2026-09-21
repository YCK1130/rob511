use crate::json::Json;

#[derive(Debug, Clone)]
pub struct OccupancyGrid {
    pub resolution: f64,
    pub width: i64,
    pub height: i64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub data: Vec<i64>,
}

impl OccupancyGrid {
    pub fn from_json(msg: &Json) -> Option<OccupancyGrid> {
        let info = msg.get("info")?;
        let resolution = info.get("resolution")?.as_f64()?;
        let width = info.get("width")?.as_f64()? as i64;
        let height = info.get("height")?.as_f64()? as i64;
        let origin = info.get("origin")?;
        let position = origin.get("position")?;
        let origin_x = position.get("x")?.as_f64()?;
        let origin_y = position.get("y")?.as_f64()?;

        let data_json = msg.get("data")?.as_array()?;
        if data_json.len() as i64 != width * height {
            return None;
        }
        let data: Vec<i64> = data_json
            .iter()
            .map(|v| v.as_f64().unwrap_or(0.0) as i64)
            .collect();

        Some(OccupancyGrid {
            resolution,
            width,
            height,
            origin_x,
            origin_y,
            data,
        })
    }

    pub fn in_bounds(&self, x: i64, y: i64) -> bool {
        x >= 0 && y >= 0 && x < self.width && y < self.height
    }

    /// Free: 0 <= occupancy < 50. Blocked: negative values or >= 50.
    pub fn is_free(&self, x: i64, y: i64) -> bool {
        if !self.in_bounds(x, y) {
            return false;
        }
        let v = self.data[(y * self.width + x) as usize];
        (0..50).contains(&v)
    }

    pub fn world_to_cell(&self, wx: f64, wy: f64) -> (i64, i64) {
        (
            ((wx - self.origin_x) / self.resolution).floor() as i64,
            ((wy - self.origin_y) / self.resolution).floor() as i64,
        )
    }

    pub fn cell_to_world(&self, cx: i64, cy: i64) -> (f64, f64) {
        (
            self.origin_x + (cx as f64 + 0.5) * self.resolution,
            self.origin_y + (cy as f64 + 0.5) * self.resolution,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::{parse, Json};

    fn sample_json(
        resolution: f64,
        width: i64,
        height: i64,
        origin_x: f64,
        origin_y: f64,
        data: &[i64],
    ) -> Json {
        Json::obj(vec![
            (
                "header",
                Json::obj(vec![("frame_id", Json::String("map".into()))]),
            ),
            (
                "info",
                Json::obj(vec![
                    ("resolution", Json::Number(resolution)),
                    ("width", Json::Number(width as f64)),
                    ("height", Json::Number(height as f64)),
                    (
                        "origin",
                        Json::obj(vec![(
                            "position",
                            Json::obj(vec![
                                ("x", Json::Number(origin_x)),
                                ("y", Json::Number(origin_y)),
                                ("z", Json::Number(0.0)),
                            ]),
                        )]),
                    ),
                ]),
            ),
            (
                "data",
                Json::Array(data.iter().map(|&v| Json::Number(v as f64)).collect()),
            ),
        ])
    }

    #[test]
    fn free_blocked_boundary_values() {
        let grid = sample_json(1.0, 4, 1, 0.0, 0.0, &[-1, 0, 49, 50]).clone();
        let grid = OccupancyGrid::from_json(&grid).unwrap();
        assert!(!grid.is_free(0, 0), "-1 (unknown) must be blocked");
        assert!(grid.is_free(1, 0), "0 must be free");
        assert!(grid.is_free(2, 0), "49 must be free");
        assert!(!grid.is_free(3, 0), "50 must be blocked");
    }

    #[test]
    fn out_of_bounds_is_blocked_not_panicking() {
        let grid =
            OccupancyGrid::from_json(&sample_json(1.0, 2, 2, 0.0, 0.0, &[0, 0, 0, 0])).unwrap();
        assert!(!grid.is_free(-1, 0));
        assert!(!grid.is_free(0, -1));
        assert!(!grid.is_free(2, 0));
        assert!(!grid.is_free(0, 2));
        assert!(!grid.is_free(1000, 1000));
        assert!(!grid.is_free(-1000, -1000));
    }

    #[test]
    fn world_to_cell_matches_spec_formula() {
        // resolution 0.5, origin (-1.0, -1.0): world -0.75 -> (0.25/0.5).floor() = 0
        let grid = OccupancyGrid::from_json(&sample_json(0.5, 5, 5, -1.0, -1.0, &[0; 25])).unwrap();
        assert_eq!(grid.world_to_cell(-0.75, -0.75), (0, 0));
        assert_eq!(grid.world_to_cell(0.75, 0.75), (3, 3));
        // Exactly on a cell boundary floors down into the next cell.
        assert_eq!(grid.world_to_cell(-1.0, -1.0), (0, 0));
        assert_eq!(grid.world_to_cell(-0.5, -0.5), (1, 1));
    }

    #[test]
    fn cell_to_world_is_cell_center() {
        let grid = OccupancyGrid::from_json(&sample_json(0.5, 5, 5, -1.0, -1.0, &[0; 25])).unwrap();
        assert_eq!(grid.cell_to_world(0, 0), (-0.75, -0.75));
        assert_eq!(grid.cell_to_world(3, 3), (0.75, 0.75));
    }

    #[test]
    fn world_to_cell_round_trips_through_cell_to_world() {
        let grid =
            OccupancyGrid::from_json(&sample_json(0.37, 10, 10, -2.1, 5.3, &[0; 100])).unwrap();
        for cx in 0..10 {
            for cy in 0..10 {
                let (wx, wy) = grid.cell_to_world(cx, cy);
                assert_eq!(grid.world_to_cell(wx, wy), (cx, cy));
            }
        }
    }

    #[test]
    fn from_json_rejects_missing_fields() {
        assert!(OccupancyGrid::from_json(&parse("{}").unwrap()).is_none());
        assert!(OccupancyGrid::from_json(&parse(r#"{"info":{}}"#).unwrap()).is_none());
    }

    #[test]
    fn from_json_rejects_data_length_mismatch() {
        // width*height = 4 but only 3 data entries supplied.
        let bad = sample_json(1.0, 2, 2, 0.0, 0.0, &[0, 0, 0]);
        assert!(OccupancyGrid::from_json(&bad).is_none());
    }

    #[test]
    fn accepts_zero_width_or_height_without_panicking() {
        let empty = sample_json(1.0, 0, 0, 0.0, 0.0, &[]);
        let grid = OccupancyGrid::from_json(&empty).unwrap();
        assert!(!grid.is_free(0, 0));
    }
}
