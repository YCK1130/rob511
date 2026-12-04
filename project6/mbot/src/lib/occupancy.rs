use crate::base64;
use crate::json::Json;

pub type Cell = (usize, usize);

#[derive(Debug, Clone, PartialEq)]
pub struct OccupancyGrid {
    pub origin_x: f64,
    pub origin_y: f64,
    pub meters_per_cell: f64,
    pub width: usize,
    pub height: usize,
    pub cells: Vec<i8>,
}

impl OccupancyGrid {
    pub fn from_json(data: &Json) -> Result<OccupancyGrid, String> {
        let number = |name: &str| data.get(name).and_then(Json::as_f64).filter(|value| value.is_finite()).ok_or_else(|| format!("map has no finite '{name}'"));
        let count = |name: &str| number(name).and_then(|value| if value >= 0.0 && value.fract() == 0.0 { Ok(value as usize) } else { Err(format!("map '{name}' must be a whole number")) });
        let (width, height, num_cells) = (count("width")?, count("height")?, count("num_cells")?);
        let meters_per_cell = number("meters_per_cell")?;
        if meters_per_cell <= 0.0 {
            return Err("map 'meters_per_cell' must be positive".into());
        }
        if width.checked_mul(height) != Some(num_cells) {
            return Err(format!("map is {width}x{height} but num_cells is {num_cells}"));
        }
        let text = data.get("cells").and_then(Json::as_str).ok_or("map 'cells' must be a base64 string")?;
        let bytes = base64::decode(text).ok_or("map 'cells' is not valid base64")?;
        if bytes.len() != num_cells {
            return Err(format!("map 'cells' decodes to {} bytes, expected {num_cells}", bytes.len()));
        }
        Ok(OccupancyGrid {
            origin_x: number("origin_x")?,
            origin_y: number("origin_y")?,
            meters_per_cell,
            width,
            height,
            cells: bytes.into_iter().map(|byte| byte as i8).collect(),
        })
    }

    pub fn cell_at(&self, x: f64, y: f64) -> Option<Cell> {
        let column = ((x - self.origin_x) / self.meters_per_cell).floor();
        let row = ((y - self.origin_y) / self.meters_per_cell).floor();
        let inside = column >= 0.0 && row >= 0.0 && column < self.width as f64 && row < self.height as f64;
        inside.then_some((column as usize, row as usize))
    }

    pub fn center_of(&self, (column, row): Cell) -> (f64, f64) {
        (self.origin_x + (column as f64 + 0.5) * self.meters_per_cell, self.origin_y + (row as f64 + 0.5) * self.meters_per_cell)
    }

    pub fn value(&self, (column, row): Cell) -> i8 {
        self.cells[row * self.width + column]
    }

    pub fn is_free(&self, cell: Cell) -> bool {
        self.value(cell) < 0
    }

    pub fn is_occupied(&self, cell: Cell) -> bool {
        self.value(cell) > 0
    }

    pub fn check_free(&self, x: f64, y: f64) -> Result<(), String> {
        let cell = self.cell_at(x, y).ok_or_else(|| format!("({x:.3}, {y:.3}) is outside the map"))?;
        match self.value(cell) {
            value if value < 0 => Ok(()),
            0 => Err(format!("({x:.3}, {y:.3}) is in unknown space")),
            _ => Err(format!("({x:.3}, {y:.3}) is occupied")),
        }
    }
}

#[cfg(test)]
pub fn grid_from_rows(rows: &[&str], meters_per_cell: f64) -> OccupancyGrid {
    let height = rows.len();
    let width = rows[0].len();
    let mut cells = Vec::with_capacity(width * height);
    for row in rows.iter().rev() {
        cells.extend(row.bytes().map(|symbol| match symbol {
            b'#' => 100,
            b'?' => 0,
            _ => -100,
        }));
    }
    OccupancyGrid { origin_x: 0.0, origin_y: 0.0, meters_per_cell, width, height, cells }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    fn map_json(cells: &[i8], width: usize, height: usize, num_cells: usize) -> Json {
        let bytes: Vec<u8> = cells.iter().map(|cell| *cell as u8).collect();
        parse(&format!(
            r#"{{"utime":0,"origin_x":-1,"origin_y":-0.5,"meters_per_cell":0.5,"width":{width},"height":{height},"num_cells":{num_cells},"cells":"{}"}}"#,
            base64::encode(&bytes)
        ))
        .unwrap()
    }

    #[test]
    fn cells_are_signed_row_major_with_rows_along_y() {
        let grid = OccupancyGrid::from_json(&map_json(&[-1, 0, 5, -128, 127, -2], 3, 2, 6)).unwrap();
        assert_eq!(grid.cells, vec![-1, 0, 5, -128, 127, -2]);
        assert_eq!(grid.cell_at(-1.0, -0.5), Some((0, 0)));
        assert_eq!(grid.cell_at(0.49, 0.0), Some((2, 1)));
        assert_eq!(grid.value((2, 1)), -2);
        assert_eq!(grid.value((2, 0)), 5);
        assert_eq!(grid.cell_at(0.5, 0.0), None);
        assert_eq!(grid.cell_at(-1.01, 0.0), None);
        assert_eq!(grid.center_of((1, 1)), (-0.25, 0.25));
    }

    #[test]
    fn free_means_negative() {
        let grid = OccupancyGrid::from_json(&map_json(&[-1, 0, 5, -128, 127, -2], 3, 2, 6)).unwrap();
        assert_eq!(grid.check_free(-0.9, -0.4), Ok(()));
        assert_eq!(grid.check_free(-0.4, -0.4), Err("(-0.400, -0.400) is in unknown space".into()));
        assert_eq!(grid.check_free(0.1, -0.4), Err("(0.100, -0.400) is occupied".into()));
        assert_eq!(grid.check_free(5.0, 0.0), Err("(5.000, 0.000) is outside the map".into()));
    }

    #[test]
    fn inconsistent_maps_are_rejected() {
        assert!(OccupancyGrid::from_json(&map_json(&[-1, -1], 3, 2, 6)).is_err());
        assert!(OccupancyGrid::from_json(&map_json(&[-1; 6], 3, 2, 5)).is_err());
        let mut zero_resolution = map_json(&[-1; 6], 3, 2, 6);
        if let Json::Object(fields) = &mut zero_resolution {
            fields.iter_mut().find(|(name, _)| name == "meters_per_cell").unwrap().1 = Json::Number(0.0);
        }
        assert!(OccupancyGrid::from_json(&zero_resolution).is_err());
    }
}
