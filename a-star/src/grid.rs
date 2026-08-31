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
