import time

from motion_planning.lib.errors import Rejected
from motion_planning.lib.services import ServiceResult, err, ok
from motion_planning.nodes.path_planner_2d_node.requests import path_request
from motion_planning.random import Xorshift
from motion_planning.rrt_connect import Budget, Found, rrt_connect

PLAN_PATH_2D = "/plan_path_2d"
TIME_LIMIT = 15.0


def plan_path_2d(args):
    try:
        request = path_request(args)
    except Rejected as error:
        return err(str(error))
    return plan(request)


def plan(request):
    if not request.world.point_valid(request.start):
        return not_found("start is outside the boundary or inside an obstacle")
    if not request.world.point_valid(request.goal):
        return not_found("goal is outside the boundary or inside an obstacle")
    budget = Budget(request.max_iterations, request.step_size, time.monotonic() + TIME_LIMIT)
    search = rrt_connect(request.world, list(request.start), list(request.goal), budget, Xorshift(request.seed))
    if isinstance(search.outcome, Found):
        return ok({"found": True, "path": [list(point) for point in search.outcome.path]})
    return not_found(search.outcome.reason)


def not_found(reason):
    return ServiceResult(True, reason, {"found": False})
