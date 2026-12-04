import math
import time

import support


def request(start, goal, obstacles, boundary=((-1.0, -2.0), (5.0, 2.0)), **extra):
    args = {"start": list(start), "goal": list(goal),
            "boundary": {"min": list(boundary[0]), "max": list(boundary[1])},
            "obstacles": [{"center": list(center), "radius": radius} for center, radius in obstacles],
            "step_size": 0.25, "max_iterations": 5000}
    args.update(extra)
    return args


def solve(ros, args):
    reply = ros.call_service(support.PLAN_2D, args, timeout=30.0)
    assert reply["result"] is True and reply["values"]["found"] is True, reply
    support.check_2d_path(reply["values"]["path"], args)
    return reply["values"]["path"]


def test_open_space_and_an_obstacle_on_the_line_give_exact_valid_paths():
    with support.connect() as ros:
        assert len(solve(ros, request((0, 0), (4, 0), []))) >= 2
        detour = solve(ros, request((0, 0), (4, 0), [((2, 0), 0.5)]))
        assert len(detour) > 2, detour
        overlapping = [((2, 0), 0.5), ((2, 0.6), 0.4), ((2.4, -0.4), 0.3)]
        solve(ros, request((0, 0), (4, 0), overlapping, seed=11))


def test_wall_with_one_gap_and_obstacles_past_the_boundary():
    wall = [((2.0, y / 10.0), 0.15) for y in range(-40, 41) if not -6 <= y <= 6]
    beyond = [((-1.0, 2.0), 0.6), ((5.0, -2.0), 0.6)]
    with support.connect() as ros:
        path = solve(ros, request((0.0, 0.0), (4.0, 1.5), wall + beyond))
    assert any(abs(point[0] - 2.0) < 0.3 for point in path) or len(path) > 2, path


def test_invalid_start_or_goal_is_never_found():
    cases = [request((2.0, 0.0), (4.0, 0.0), [((2.0, 0.0), 0.5)]),
             request((0.0, 0.0), (6.0, 0.0), []),
             request((0.0, 0.0), (2.4, 0.0), [((2.0, 0.0), 0.5)])]
    with support.connect() as ros:
        for args in cases:
            reply = ros.call_service(support.PLAN_2D, args, timeout=30.0)
            assert reply["values"].get("found") is not True, reply


def test_sealed_goal_reports_not_found_in_time():
    ring = [((2.0 + 1.0 * math.cos(k * math.pi / 18), 1.0 * math.sin(k * math.pi / 18)), 0.2) for k in range(36)]
    with support.connect() as ros:
        began = time.monotonic()
        reply = ros.call_service(support.PLAN_2D, request((-0.5, 0.0), (2.0, 0.0), ring, boundary=((-1.0, -2.0), (5.0, 2.0))), timeout=30.0)
        elapsed = time.monotonic() - began
    assert reply["result"] is True and reply["values"]["found"] is False and reply["status"], reply
    assert elapsed < 20.0, elapsed


def test_malformed_requests_are_rejected_and_the_service_keeps_answering():
    good = request((0, 0), (4, 0), [((2, 0), 0.5)])
    broken = []
    for field, value in [("start", [0]), ("goal", None), ("goal", [0, "1"]), ("obstacles", {"center": [1, 1]}),
                         ("boundary", {"min": [0, 0], "max": [1, True]})]:
        args = dict(good)
        if value is None:
            del args[field]
        else:
            args[field] = value
        broken.append(args)
    broken.append(dict(good, obstacles=[{"center": [2, 0]}]))
    broken.append(dict(good, obstacles=[{"center": [2, 0, 0], "radius": 0.5}]))
    with support.connect() as ros:
        for args in broken:
            reply = ros.call_service(support.PLAN_2D, args)
            assert reply["result"] is False and reply["status"], (args, reply)
        solve(ros, good)
