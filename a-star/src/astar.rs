use crate::grid::OccupancyGrid;
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

pub type Cell = (i64, i64);

#[derive(Copy, Clone, Eq, PartialEq)]
struct QueueEntry {
    f_score: i64,
    cell: Cell,
}

impl Ord for QueueEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse so BinaryHeap (a max-heap) behaves as a min-heap on f_score.
        other.f_score.cmp(&self.f_score)
    }
}

impl PartialOrd for QueueEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn manhattan(a: Cell, b: Cell) -> i64 {
    (a.0 - b.0).abs() + (a.1 - b.1).abs()
}

/// 4-connected A* search with unit move cost. Returns the ordered list of
/// cells from `start` to `goal` inclusive, or None if unreachable.
pub fn plan(grid: &OccupancyGrid, start: Cell, goal: Cell) -> Option<Vec<Cell>> {
    if !grid.is_free(start.0, start.1) || !grid.is_free(goal.0, goal.1) {
        return None;
    }
    if start == goal {
        return Some(vec![start]);
    }

    let mut open = BinaryHeap::new();
    let mut g_score: HashMap<Cell, i64> = HashMap::new();
    let mut came_from: HashMap<Cell, Cell> = HashMap::new();
    let mut closed: HashMap<Cell, bool> = HashMap::new();

    g_score.insert(start, 0);
    open.push(QueueEntry {
        f_score: manhattan(start, goal),
        cell: start,
    });

    const NEIGHBORS: [(i64, i64); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];

    while let Some(QueueEntry { cell: current, .. }) = open.pop() {
        if *closed.get(&current).unwrap_or(&false) {
            continue;
        }
        if current == goal {
            let mut path = vec![current];
            let mut cursor = current;
            while let Some(&prev) = came_from.get(&cursor) {
                path.push(prev);
                cursor = prev;
            }
            path.reverse();
            return Some(path);
        }
        closed.insert(current, true);

        let g_current = *g_score.get(&current).unwrap();
        for (dx, dy) in NEIGHBORS {
            let next = (current.0 + dx, current.1 + dy);
            if !grid.is_free(next.0, next.1) {
                continue;
            }
            let tentative_g = g_current + 1;
            if tentative_g < *g_score.get(&next).unwrap_or(&i64::MAX) {
                g_score.insert(next, tentative_g);
                came_from.insert(next, current);
                open.push(QueueEntry {
                    f_score: tentative_g + manhattan(next, goal),
                    cell: next,
                });
            }
        }
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn grid_from(width: i64, height: i64, rows: &[&str]) -> OccupancyGrid {
        let mut data = Vec::new();
        for row in rows {
            for c in row.chars() {
                data.push(if c == '#' { 100 } else { 0 });
            }
        }
        OccupancyGrid {
            resolution: 1.0,
            width,
            height,
            origin_x: 0.0,
            origin_y: 0.0,
            data,
        }
    }

    #[test]
    fn finds_shortest_path_around_wall() {
        let grid = grid_from(
            5,
            5,
            &[".....", ".#...", ".#.#.", ".#.#.", "....."],
        );
        let path = plan(&grid, (0, 0), (4, 4)).unwrap();
        assert_eq!(path.first(), Some(&(0, 0)));
        assert_eq!(path.last(), Some(&(4, 4)));
        // Manhattan distance is 8; the wall forces no extra length here.
        assert_eq!(path.len(), 9);
    }

    #[test]
    fn unreachable_goal_returns_none() {
        let grid = grid_from(3, 3, &["###", "#.#", "###"]);
        assert!(plan(&grid, (1, 1), (0, 0)).is_none());
    }

    #[test]
    fn start_equals_goal_is_single_cell() {
        let grid = grid_from(3, 3, &["...", "...", "..."]);
        assert_eq!(plan(&grid, (1, 1), (1, 1)), Some(vec![(1, 1)]));
    }

    #[test]
    fn blocked_start_or_goal_fails() {
        let grid = grid_from(3, 3, &["#..", "...", "..."]);
        assert!(plan(&grid, (0, 0), (2, 2)).is_none());
    }
}
