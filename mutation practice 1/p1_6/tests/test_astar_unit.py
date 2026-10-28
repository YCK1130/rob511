from collections import deque

import support

from astar_project.astar import plan, plan_with_exploration
from astar_project.grid import OccupancyGrid


def bfs_length(grid, start, goal):
    if not grid.is_free(*start) or not grid.is_free(*goal):
        return None
    distance = {start: 1}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        if cell == goal:
            return distance[cell]
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbor = (cell[0] + dx, cell[1] + dy)
            if grid.is_free(*neighbor) and neighbor not in distance:
                distance[neighbor] = distance[cell] + 1
                queue.append(neighbor)
    return None


def assert_valid_path(grid, path, start, goal):
    assert path[0] == start and path[-1] == goal, path
    assert all(grid.is_free(*cell) for cell in path), path
    for a, b in zip(path, path[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1, path


def test_astar_path_length_matches_bfs_on_random_mazes():
    numbers = support.xorshift32(0xC0FFEE ^ 1)
    for case in range(300):
        width = 3 + next(numbers) % 15
        height = 3 + next(numbers) % 15
        data = [100 if next(numbers) % 4 == 0 else 0 for _ in range(width * height)]
        grid = OccupancyGrid.from_message(
            support.map_message(1.0, width, height, 0.0, 0.0, data)
        )
        start = (next(numbers) % width, next(numbers) % height)
        goal = (next(numbers) % width, next(numbers) % height)
        expected = bfs_length(grid, start, goal)
        path = plan(grid, start, goal)
        if expected is None:
            assert path is None, (case, start, goal, path)
        else:
            assert path is not None and len(path) == expected, (
                case,
                start,
                goal,
                path,
                expected,
            )
            assert_valid_path(grid, path, start, goal)


def test_astar_detours_follows_rust_tie_order_and_reports_unreachable_or_blocked_goals():
    walled = support.grid_from_rows([".....", ".#...", ".#.#.", ".#.#.", "....."])
    path = plan(walled, (0, 0), (4, 4))
    assert path is not None and len(path) == 9, path
    assert_valid_path(walled, path, (0, 0), (4, 4))
    pocket = support.grid_from_rows(["###", "#.#", "###"])
    assert plan(pocket, (1, 1), (0, 0)) is None
    assert plan(pocket, (1, 1), (1, 1)) == [(1, 1)]
    assert plan(support.grid_from_rows(["#..", "...", "..."]), (0, 0), (2, 2)) is None
    split = support.grid_from_rows([".#.#."])
    trace = plan_with_exploration(split, (0, 0), (4, 0))
    assert trace.path is None and trace.explored == [(0, 0)], trace.explored
    open_grid = support.grid_from_rows(["." * 10] * 10)
    assert len(plan(open_grid, (0, 0), (9, 9))) == 19
    pillar = support.grid_from_rows([".....", ".....", "..#..", ".....", "....."])
    assert plan(pillar, (0, 2), (4, 2)) == [
        (0, 2),
        (1, 2),
        (1, 3),
        (2, 3),
        (3, 3),
        (4, 3),
        (4, 2),
    ]
    staggered = support.grid_from_rows([".....", ".#...", "...#.", "....."])
    assert plan_with_exploration(staggered, (0, 0), (4, 3)).explored == [
        (0, 0),
        (1, 0),
        (2, 0),
        (3, 0),
        (4, 0),
        (4, 1),
        (4, 2),
        (4, 3),
    ]


if __name__ == "__main__":
    test_astar_detours_follows_rust_tie_order_and_reports_unreachable_or_blocked_goals()
