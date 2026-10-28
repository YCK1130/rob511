import support
from astar_project.services import dispatch, plan_path, plan_path_explore

CORRIDOR = support.grid_from_rows(support.CORRIDOR)


def test_plan_path_rejects_bad_requests_with_specific_status():
    cases = [
        (support.plan_request((0.5, 0.5), (0.5, 0.5)), None, "no map received yet"),
        ({"goal": support.pose(0.5, 0.5)}, CORRIDOR, "missing 'start' or 'goal'"),
        ({"start": {"nope": None}, "goal": support.pose(0.5, 0.5)}, CORRIDOR, "malformed 'start' pose"),
        ({"start": None, "goal": support.pose(0.5, 0.5)}, CORRIDOR, "malformed 'start' pose"),
        ({"start": support.pose(0.5, 0.5), "goal": {"pose": {}}}, CORRIDOR, "malformed 'goal' pose"),
        (support.plan_request((500.0, 500.0), (0.5, 0.5)), CORRIDOR, "start is outside the map"),
        (support.plan_request((0.5, 0.5), (-500.0, -500.0)), CORRIDOR, "goal is outside the map"),
        (support.plan_request((2.5, 1.5), (0.5, 0.5)), CORRIDOR, "start is blocked"),
        (support.plan_request((0.5, 0.5), (2.5, 1.5)), CORRIDOR, "goal is blocked"),
    ]
    for args, grid, status in cases:
        outcome = plan_path(args, grid)
        assert outcome.result is False and outcome.status == status, (args, outcome)
        assert outcome.publish is None, outcome
    unreachable = plan_path(support.plan_request((0.5, 0.5), (4.5, 0.5)), support.grid_from_rows([".#.#."]))
    assert unreachable.status == "goal is unreachable", unreachable
    assert dispatch("/does_not_exist", {}, CORRIDOR).result is False


def test_plan_path_tolerance_snaps_blocked_goal_to_nearest_free_cell():
    outcome = plan_path(support.plan_request((0.5, 0.5), (2.5, 1.5), tolerance=1.0), CORRIDOR)
    assert outcome.result is True, outcome
    end = support.poses_xy(outcome.values["plan"])[-1]
    assert abs(end[0] - 2.5) + abs(end[1] - 1.5) == 1.0, end
    walled = support.grid_from_rows(["...", ".#.", "..."])
    assert plan_path(support.plan_request((0.5, 0.5), (1.5, 1.5), tolerance=0.4), walled).result is True
    assert plan_path(support.plan_request((0.5, 0.5), (1.5, 1.5), tolerance=0.0), walled).result is False


def test_plan_path_success_publishes_path_equal_to_plan():
    outcome = plan_path(support.plan_request((0.5, 0.5), (3.5, 3.5)), CORRIDOR)
    assert outcome.result is True and outcome.status == "", outcome
    topic, payload = outcome.publish
    assert topic == "/path" and payload == outcome.values["plan"], outcome
    path = support.poses_xy(payload)
    assert path[0] == (0.5, 0.5) and path[-1] == (3.5, 3.5) and len(path) == 7, path
    assert payload["header"]["frame_id"] == "map"
    assert payload["poses"][0]["pose"]["orientation"] == {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
    scaled = support.grid_from_rows(support.CORRIDOR, resolution=0.5, origin=(-1.0, -1.0))
    centers = support.poses_xy(plan_path(support.plan_request((-0.9, -0.9), (0.9, 0.9)), scaled).values["plan"])
    assert centers[0] == (-0.75, -0.75) and centers[-1] == (0.75, 0.75), centers
    single = plan_path(support.plan_request((0.5, 0.5), (0.5, 0.5)), CORRIDOR)
    assert support.poses_xy(single.values["plan"]) == [(0.5, 0.5)] and single.publish is not None


def test_plan_path_explore_reports_explored_cells():
    explored = plan_path_explore(support.plan_request((0.5, 0.5), (3.5, 3.5)), CORRIDOR)
    assert explored.result is True and explored.publish is None, explored
    cells = [(cell["x"], cell["y"]) for cell in explored.values["explored"]]
    assert cells and all(CORRIDOR.is_free(*cell) for cell in cells), cells
    assert len(cells) >= len(explored.values["plan"]["poses"])
    blocked = plan_path_explore(support.plan_request((0.5, 0.5), (2.5, 1.5)), CORRIDOR)
    assert blocked.status == "goal is blocked" and blocked.values == {"explored": []}, blocked
    same = dispatch("/plan_path_explore", support.plan_request((0.5, 0.5), (0.5, 0.5)), CORRIDOR)
    assert same.values["explored"] == [{"x": 0, "y": 0}], same
