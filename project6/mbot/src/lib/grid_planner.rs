use crate::occupancy::{Cell, OccupancyGrid};
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::f64::consts::SQRT_2;

pub const DEFAULT_CLEARANCE: f64 = 0.15;

const NEIGHBORS: [(isize, isize); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)];

pub fn plan(grid: &OccupancyGrid, start: (f64, f64), goal: (f64, f64), clearance: f64) -> Result<Vec<(f64, f64)>, String> {
    let start_cell = grid.cell_at(start.0, start.1).ok_or("the robot is outside the map")?;
    let goal_cell = grid.cell_at(goal.0, goal.1).ok_or("the goal is outside the map")?;
    grid.check_free(goal.0, goal.1).map_err(|reason| format!("goal {reason}"))?;
    let mut passable = traversable(grid, clearance);
    if !passable[index(grid, goal_cell)] {
        return Err(format!("the goal is closer than {clearance:.2} m to an obstacle"));
    }
    if !grid.is_free(start_cell) {
        return Err("the robot's own cell is not free on the map".into());
    }
    passable[index(grid, start_cell)] = true;
    let cells = search(grid, &passable, start_cell, goal_cell).ok_or("no collision-free path reaches the goal")?;
    let corners = shortcut(grid, &passable, &cells);
    let mut points: Vec<(f64, f64)> = corners.iter().map(|cell| grid.center_of(*cell)).collect();
    points[0] = start;
    if corners.len() == 1 {
        points.push(goal);
    } else {
        *points.last_mut().unwrap() = goal;
    }
    Ok(points)
}

fn index(grid: &OccupancyGrid, (column, row): Cell) -> usize {
    row * grid.width + column
}

fn traversable(grid: &OccupancyGrid, clearance: f64) -> Vec<bool> {
    let reach = (clearance.max(0.0) / grid.meters_per_cell).ceil() as isize;
    let offsets: Vec<(isize, isize)> = (-reach..=reach)
        .flat_map(|dy| (-reach..=reach).map(move |dx| (dx, dy)))
        .filter(|(dx, dy)| ((dx * dx + dy * dy) as f64).sqrt() * grid.meters_per_cell <= clearance)
        .collect();
    let mut passable: Vec<bool> = grid.cells.iter().map(|value| *value < 0).collect();
    for row in 0..grid.height {
        for column in 0..grid.width {
            if !grid.is_occupied((column, row)) {
                continue;
            }
            for (dx, dy) in &offsets {
                if let Some(cell) = offset(grid, (column, row), *dx, *dy) {
                    passable[index(grid, cell)] = false;
                }
            }
        }
    }
    passable
}

fn offset(grid: &OccupancyGrid, (column, row): Cell, dx: isize, dy: isize) -> Option<Cell> {
    let column = column.checked_add_signed(dx).filter(|column| *column < grid.width)?;
    let row = row.checked_add_signed(dy).filter(|row| *row < grid.height)?;
    Some((column, row))
}

#[derive(PartialEq)]
struct Frontier {
    estimate: f64,
    cell: Cell,
}

impl Eq for Frontier {}

impl Ord for Frontier {
    fn cmp(&self, other: &Self) -> Ordering {
        other.estimate.total_cmp(&self.estimate).then_with(|| other.cell.cmp(&self.cell))
    }
}

impl PartialOrd for Frontier {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn octile((ax, ay): Cell, (bx, by): Cell) -> f64 {
    let dx = ax.abs_diff(bx) as f64;
    let dy = ay.abs_diff(by) as f64;
    dx.max(dy) + (SQRT_2 - 1.0) * dx.min(dy)
}

fn search(grid: &OccupancyGrid, passable: &[bool], start: Cell, goal: Cell) -> Option<Vec<Cell>> {
    let mut cost = vec![f64::INFINITY; passable.len()];
    let mut came_from: Vec<Option<Cell>> = vec![None; passable.len()];
    let mut open = BinaryHeap::new();
    cost[index(grid, start)] = 0.0;
    open.push(Frontier { estimate: octile(start, goal), cell: start });
    while let Some(Frontier { estimate, cell }) = open.pop() {
        if cell == goal {
            return Some(trace(grid, &came_from, goal));
        }
        let here = cost[index(grid, cell)];
        if estimate > here + octile(cell, goal) + 1e-9 {
            continue;
        }
        for (dx, dy) in NEIGHBORS {
            let Some(next) = offset(grid, cell, dx, dy) else { continue };
            let diagonal = dx != 0 && dy != 0;
            let blocked = !passable[index(grid, next)]
                || (diagonal && !(offset(grid, cell, dx, 0).is_some_and(|side| passable[index(grid, side)]) && offset(grid, cell, 0, dy).is_some_and(|side| passable[index(grid, side)])));
            if blocked {
                continue;
            }
            let candidate = here + if diagonal { SQRT_2 } else { 1.0 };
            if candidate < cost[index(grid, next)] {
                cost[index(grid, next)] = candidate;
                came_from[index(grid, next)] = Some(cell);
                open.push(Frontier { estimate: candidate + octile(next, goal), cell: next });
            }
        }
    }
    None
}

fn trace(grid: &OccupancyGrid, came_from: &[Option<Cell>], goal: Cell) -> Vec<Cell> {
    let mut cells = vec![goal];
    while let Some(previous) = came_from[index(grid, *cells.last().unwrap())] {
        cells.push(previous);
    }
    cells.reverse();
    cells
}

fn shortcut(grid: &OccupancyGrid, passable: &[bool], cells: &[Cell]) -> Vec<Cell> {
    let mut corners = vec![cells[0]];
    let mut from = 0;
    while from + 1 < cells.len() {
        let mut to = from + 1;
        while to + 1 < cells.len() && visible(grid, passable, cells[from], cells[to + 1]) {
            to += 1;
        }
        corners.push(cells[to]);
        from = to;
    }
    corners
}

fn visible(grid: &OccupancyGrid, passable: &[bool], from: Cell, to: Cell) -> bool {
    let (x0, y0) = (from.0 as f64 + 0.5, from.1 as f64 + 0.5);
    let (x1, y1) = (to.0 as f64 + 0.5, to.1 as f64 + 0.5);
    let steps = ((x1 - x0).abs().max((y1 - y0).abs()) * 4.0).ceil().max(1.0) as usize;
    let touched = |x: f64, y: f64| {
        [(-1e-6, -1e-6), (-1e-6, 1e-6), (1e-6, -1e-6), (1e-6, 1e-6)]
            .map(|(ex, ey)| ((x + ex).floor().clamp(0.0, grid.width as f64 - 1.0) as usize, (y + ey).floor().clamp(0.0, grid.height as f64 - 1.0) as usize))
    };
    (0..=steps).all(|step| {
        let t = step as f64 / steps as f64;
        touched(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t).iter().all(|cell| passable[index(grid, *cell)])
    })
}

pub fn headings(points: &[(f64, f64)], start_theta: f64) -> Vec<f64> {
    let mut theta = start_theta;
    let mut result = vec![start_theta];
    for pair in points.windows(2) {
        let (dx, dy) = (pair[1].0 - pair[0].0, pair[1].1 - pair[0].1);
        if dx != 0.0 || dy != 0.0 {
            theta = dy.atan2(dx);
        }
        result.push(theta);
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::occupancy::grid_from_rows;

    const ROOM: [&str; 7] = ["..........", "..........", "....#.....", "....#.....", "....#.....", "..........", ".........."];

    fn clear_of_walls(grid: &OccupancyGrid, points: &[(f64, f64)]) -> bool {
        let passable = traversable(grid, 0.0);
        points.windows(2).all(|pair| visible(grid, &passable, grid.cell_at(pair[0].0, pair[0].1).unwrap(), grid.cell_at(pair[1].0, pair[1].1).unwrap()))
    }

    #[test]
    fn a_straight_shot_needs_only_the_endpoints() {
        let grid = grid_from_rows(&ROOM, 1.0);
        assert_eq!(plan(&grid, (0.5, 0.5), (9.5, 0.5), 0.0), Ok(vec![(0.5, 0.5), (9.5, 0.5)]));
        assert_eq!(plan(&grid, (0.2, 0.5), (0.7, 0.5), 0.0), Ok(vec![(0.2, 0.5), (0.7, 0.5)]));
    }

    #[test]
    fn paths_bend_around_walls_and_keep_their_endpoints() {
        let grid = grid_from_rows(&ROOM, 1.0);
        let path = plan(&grid, (2.5, 3.5), (7.5, 3.5), 0.0).unwrap();
        assert_eq!((path[0], *path.last().unwrap()), ((2.5, 3.5), (7.5, 3.5)));
        assert!(path.len() >= 3);
        assert!(clear_of_walls(&grid, &path));
    }

    #[test]
    fn clearance_inflates_obstacles() {
        let grid = grid_from_rows(&ROOM, 1.0);
        assert_eq!(plan(&grid, (0.5, 0.5), (5.5, 3.5), 1.0), Err("the goal is closer than 1.00 m to an obstacle".into()));
        let path = plan(&grid, (2.5, 3.5), (7.5, 3.5), 1.0).unwrap();
        let passable = traversable(&grid, 1.0);
        assert!(path[1..].iter().all(|point| passable[index(&grid, grid.cell_at(point.0, point.1).unwrap())]));
    }

    #[test]
    fn unreachable_unknown_or_occupied_goals_fail() {
        let walled = grid_from_rows(&["..#..", "..#..", "..#.."], 1.0);
        assert_eq!(plan(&walled, (0.5, 0.5), (4.5, 0.5), 0.0), Err("no collision-free path reaches the goal".into()));
        let unknown = grid_from_rows(&["...?."], 1.0);
        assert_eq!(plan(&unknown, (0.5, 0.5), (3.5, 0.5), 0.0), Err("goal (3.500, 0.500) is in unknown space".into()));
        assert_eq!(plan(&walled, (0.5, 0.5), (2.5, 0.5), 0.0), Err("goal (2.500, 0.500) is occupied".into()));
        assert_eq!(plan(&walled, (0.5, 0.5), (9.0, 0.5), 0.0), Err("the goal is outside the map".into()));
    }

    #[test]
    fn diagonals_never_cut_corners() {
        let grid = grid_from_rows(&[".#", "#."], 1.0);
        assert_eq!(plan(&grid, (0.5, 0.5), (1.5, 1.5), 0.0), Err("goal (1.500, 1.500) is occupied".into()));
        let grid = grid_from_rows(&["..", "#."], 1.0);
        let path = plan(&grid, (1.5, 0.5), (0.5, 1.5), 0.0).unwrap();
        assert_eq!(path, vec![(1.5, 0.5), (1.5, 1.5), (0.5, 1.5)]);
    }

    #[test]
    fn headings_follow_each_segment() {
        let thetas = headings(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (1.0, 1.0)], 0.3);
        assert_eq!(thetas, vec![0.3, 0.0, std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2]);
    }
}
