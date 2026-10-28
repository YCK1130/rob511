import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

from astar_project import astar
from astar_project.lib import wire

PATH_TOPIC = "/path"


@dataclass
class ServiceResult:
    result: bool
    values: dict
    status: str = ""
    publish: Optional[Tuple[str, dict]] = field(default=None)


def ok(values):
    return ServiceResult(True, values)


def err(status):
    return ServiceResult(False, {}, status)


def pose_xy(pose_stamped):
    position = wire.field(wire.field(pose_stamped, "pose"), "position")
    x = wire.number(wire.field(position, "x"))
    y = wire.number(wire.field(position, "y"))
    if x is None or y is None:
        return None
    return x, y


def pose_stamped_message(x, y):
    return {
        "header": {"frame_id": "map"},
        "pose": {
            "position": {"x": x, "y": y, "z": 0},
            "orientation": {"x": 0, "y": 0, "z": 0, "w": 1},
        },
    }


def snap_to_free(grid, cell, tolerance):
    if grid.is_free(*cell):
        return cell
    radius = _search_radius(tolerance, grid)
    if radius <= 0:
        return None
    best = None
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            candidate = (cell[0] + dx, cell[1] + dy)
            if not grid.is_free(*candidate):
                continue
            distance_squared = dx * dx + dy * dy
            if distance_squared > radius * radius:
                continue
            if best is None or distance_squared < best[1]:
                best = (candidate, distance_squared)
    return None if best is None else best[0]


def _search_radius(tolerance, grid):
    if grid.resolution == 0:
        return 0
    cells = tolerance / grid.resolution
    if cells != cells or cells <= 0:
        return 0
    return min(math.ceil(min(cells, 1e18)), grid.width + grid.height)


def resolve_endpoints(args, grid):
    if not isinstance(args, dict) or "start" not in args or "goal" not in args:
        return err("missing 'start' or 'goal'")
    start = pose_xy(args["start"])
    if start is None:
        return err("malformed 'start' pose")
    goal = pose_xy(args["goal"])
    if goal is None:
        return err("malformed 'goal' pose")
    tolerance = wire.number(wire.field(args, "tolerance"))
    if tolerance is None:
        tolerance = 0.0

    start_cell = grid.world_to_cell(*start)
    raw_goal_cell = grid.world_to_cell(*goal)
    if not grid.in_bounds(*start_cell):
        return err("start is outside the map")
    if not grid.in_bounds(*raw_goal_cell):
        return err("goal is outside the map")
    if not grid.is_free(*start_cell):
        return err("start is blocked")
    goal_cell = snap_to_free(grid, raw_goal_cell, tolerance)
    if goal_cell is None:
        return err("goal is blocked")
    return start_cell, goal_cell


def plan_message(grid, path):
    return {
        "header": {"frame_id": "map"},
        "poses": [pose_stamped_message(*grid.cell_to_world(*cell)) for cell in path],
    }


def cell_message(cell):
    return {"x": cell[0], "y": cell[1]}


def plan_path(args, grid):
    if grid is None:
        return err("no map received yet")
    endpoints = resolve_endpoints(args, grid)
    if isinstance(endpoints, ServiceResult):
        return endpoints
    path = astar.plan(grid, *endpoints)
    if path is None:
        return err("goal is unreachable")
    plan = plan_message(grid, path)
    return ServiceResult(True, {"plan": plan}, "", (PATH_TOPIC, plan))


def plan_path_explore(args, grid):
    if grid is None:
        return err("no map received yet")
    endpoints = resolve_endpoints(args, grid)
    if isinstance(endpoints, ServiceResult):
        endpoints.values = {"explored": []}
        return endpoints
    trace = astar.plan_with_exploration(grid, *endpoints)
    explored = [cell_message(cell) for cell in trace.explored]
    if trace.path is None:
        failure = err("goal is unreachable")
        failure.values = {"explored": explored}
        return failure
    return ok({"plan": plan_message(grid, trace.path), "explored": explored})


PLANNER_SERVICES = {
    "/plan_path": plan_path,
    "/plan_path_explore": plan_path_explore,
}


def dispatch(service, args, grid):
    handler = PLANNER_SERVICES.get(service)
    if handler is None:
        return err("unknown service '{}'".format(service))
    return handler(args, grid)
