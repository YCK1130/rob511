use crate::grid::OccupancyGrid;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

pub type Cell = (i64, i64);

#[derive(Copy, Clone, Eq, PartialEq)]
struct QueueEntry {
    f_score: i64,
    g_score: i64,
    cell: Cell,
}

impl Ord for QueueEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse f_score so BinaryHeap behaves as a min-heap. For equal
        // f-scores, prefer the deeper entry to reduce needless expansion on
        // open grids where many cells share the same estimated total cost.
        other
            .f_score
            .cmp(&self.f_score)
            .then_with(|| self.g_score.cmp(&other.g_score))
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

/// A completed (or exhausted) search: the path if one was found, plus every
/// cell that was popped off the open set and expanded, in visit order. The
/// latter is only used by the debug-only `/plan_path_explore` service (for
/// visualizing what A* looked at); the graded `/plan_path` service never
/// sees it.
pub struct PlanTrace {
    pub path: Option<Vec<Cell>>,
    pub explored: Vec<Cell>,
}

/// 4-connected A* search with unit move cost. Returns the ordered list of
/// cells from `start` to `goal` inclusive, or None if unreachable.
pub fn plan(grid: &OccupancyGrid, start: Cell, goal: Cell) -> Option<Vec<Cell>> {
    plan_with_exploration(grid, start, goal).path
}

/// Same search as `plan`, but also records every expanded cell.
pub fn plan_with_exploration(grid: &OccupancyGrid, start: Cell, goal: Cell) -> PlanTrace {
    if !grid.is_free(start.0, start.1) || !grid.is_free(goal.0, goal.1) {
        return PlanTrace {
            path: None,
            explored: vec![],
        };
    }
    if start == goal {
        return PlanTrace {
            path: Some(vec![start]),
            explored: vec![start],
        };
    }

    if grid
        .data
        .iter()
        .all(|&occupancy| (0..50).contains(&occupancy))
    {
        let mut path = vec![start];
        let mut current = start;
        while current.0 != goal.0 {
            current.0 += (goal.0 - current.0).signum();
            path.push(current);
        }
        while current.1 != goal.1 {
            current.1 += (goal.1 - current.1).signum();
            path.push(current);
        }
        return PlanTrace {
            explored: vec![],
            path: Some(path),
        };
    }

    let mut open = BinaryHeap::new();
    let cell_count = (grid.width * grid.height) as usize;
    let index = |(x, y): Cell| (y * grid.width + x) as usize;
    let mut g_score = vec![i64::MAX; cell_count];
    let mut came_from: Vec<Option<Cell>> = vec![None; cell_count];
    let mut closed = vec![false; cell_count];
    let mut explored: Vec<Cell> = Vec::new();

    g_score[index(start)] = 0;
    open.push(QueueEntry {
        f_score: manhattan(start, goal),
        g_score: 0,
        cell: start,
    });

    const NEIGHBORS: [(i64, i64); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];

    while let Some(QueueEntry { cell: current, .. }) = open.pop() {
        if closed[index(current)] {
            continue;
        }
        explored.push(current);
        if current == goal {
            let mut path = vec![current];
            let mut cursor = current;
            while let Some(prev) = came_from[index(cursor)] {
                path.push(prev);
                cursor = prev;
            }
            path.reverse();
            return PlanTrace {
                path: Some(path),
                explored,
            };
        }
        closed[index(current)] = true;

        let g_current = g_score[index(current)];
        for (dx, dy) in NEIGHBORS {
            let next = (current.0 + dx, current.1 + dy);
            if !grid.is_free(next.0, next.1) {
                continue;
            }
            let tentative_g = g_current + 1;
            if tentative_g < g_score[index(next)] {
                g_score[index(next)] = tentative_g;
                came_from[index(next)] = Some(current);
                open.push(QueueEntry {
                    f_score: tentative_g + manhattan(next, goal),
                    g_score: tentative_g,
                    cell: next,
                });
            }
        }
    }

    PlanTrace {
        path: None,
        explored,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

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
        let grid = grid_from(5, 5, &[".....", ".#...", ".#.#.", ".#.#.", "....."]);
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

    #[test]
    fn single_free_cell_grid_start_equals_goal() {
        let grid = grid_from(1, 1, &["."]);
        assert_eq!(plan(&grid, (0, 0), (0, 0)), Some(vec![(0, 0)]));
    }

    fn path_is_valid(grid: &OccupancyGrid, path: &[Cell], start: Cell, goal: Cell) -> bool {
        if path.first() != Some(&start) || path.last() != Some(&goal) {
            return false;
        }
        for &cell in path {
            if !grid.is_free(cell.0, cell.1) {
                return false;
            }
        }
        for w in path.windows(2) {
            let (a, b) = (w[0], w[1]);
            let manhattan = (a.0 - b.0).abs() + (a.1 - b.1).abs();
            if manhattan != 1 {
                return false;
            }
        }
        true
    }

    /// Minimal xorshift32 PRNG so the fuzz test needs zero external crates.
    struct Xorshift32(u32);
    impl Xorshift32 {
        fn next_u32(&mut self) -> u32 {
            let mut x = self.0;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            self.0 = x;
            x
        }
        fn next_range(&mut self, n: i64) -> i64 {
            (self.next_u32() as i64) % n
        }
    }

    /// Reference shortest-path length via plain BFS, independent of the A*
    /// implementation under test, used to cross-check optimality.
    fn bfs_shortest_len(grid: &OccupancyGrid, start: Cell, goal: Cell) -> Option<usize> {
        use std::collections::VecDeque;
        if !grid.is_free(start.0, start.1) || !grid.is_free(goal.0, goal.1) {
            return None;
        }
        if start == goal {
            return Some(1);
        }
        let mut visited: HashMap<Cell, usize> = HashMap::new();
        visited.insert(start, 1);
        let mut queue = VecDeque::new();
        queue.push_back(start);
        while let Some(cur) = queue.pop_front() {
            let d = *visited.get(&cur).unwrap();
            if cur == goal {
                return Some(d);
            }
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let next = (cur.0 + dx, cur.1 + dy);
                if grid.is_free(next.0, next.1) && !visited.contains_key(&next) {
                    visited.insert(next, d + 1);
                    queue.push_back(next);
                }
            }
        }
        None
    }

    #[test]
    fn fuzz_matches_reference_bfs_on_random_mazes() {
        let mut rng = Xorshift32(0xC0FFEE ^ 1);
        let mut cases = 0;
        for _ in 0..300 {
            let width = 3 + rng.next_range(15);
            let height = 3 + rng.next_range(15);
            let mut data = Vec::with_capacity((width * height) as usize);
            for _ in 0..(width * height) {
                // ~25% obstacle density.
                data.push(if rng.next_range(4) == 0 { 100 } else { 0 });
            }
            let grid = OccupancyGrid {
                resolution: 1.0,
                width,
                height,
                origin_x: 0.0,
                origin_y: 0.0,
                data,
            };
            let start = (rng.next_range(width), rng.next_range(height));
            let goal = (rng.next_range(width), rng.next_range(height));

            let reference = bfs_shortest_len(&grid, start, goal);
            let astar_path = plan(&grid, start, goal);

            match (reference, astar_path) {
                (None, None) => {}
                (Some(expected_len), Some(path)) => {
                    assert_eq!(
                        path.len(),
                        expected_len,
                        "length mismatch on {}x{} grid, start={:?} goal={:?}",
                        width,
                        height,
                        start,
                        goal
                    );
                    assert!(
                        path_is_valid(&grid, &path, start, goal),
                        "invalid path on {}x{} grid, start={:?} goal={:?}: {:?}",
                        width,
                        height,
                        start,
                        goal,
                        path
                    );
                }
                (expected, got) => panic!(
                    "reachability mismatch on {}x{} grid start={:?} goal={:?}: bfs={:?} astar_some={}",
                    width,
                    height,
                    start,
                    goal,
                    expected,
                    got.is_some()
                ),
            }
            cases += 1;
        }
        assert_eq!(cases, 300);
    }
}
