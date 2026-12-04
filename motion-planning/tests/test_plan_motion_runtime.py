import math
import time

import support

BLOCKER = support.scene([((1.5, 0.0, 0.0), 0.2), ((-0.5, 1.6, 0.0), 0.2)])


def test_arm_plan_around_spheres_is_dense_exact_and_valid():
    model = support.ReferenceModel(support.PLANAR_ARM)
    start, goal = {"shoulder": -1.2, "elbow": 0.0}, {"shoulder": 1.2, "elbow": 0.1}
    assert model.reason({"shoulder": 0.0, "elbow": 0.0}, BLOCKER) == "collision"
    with support.connect() as ros:
        support.load(ros, support.PLANAR_ARM)
        reply = support.plan(ros, start, goal, BLOCKER)
        names, points = support.check_trajectory(model, reply, start, goal, BLOCKER)
        assert sorted(names) == ["elbow", "shoulder"], names
        assert any(abs(point[names.index("elbow")]) > 0.3 for point in points), "must fold the elbow"
        seeded = support.plan(ros, start, goal, BLOCKER, seed=99, step_size=0.3)
        support.check_trajectory(model, seeded, start, goal, BLOCKER)


def test_mobile_base_plan_lists_and_moves_base_coordinates():
    model = support.ReferenceModel(support.ROVER)
    world = support.scene([((0.0, y / 2.0, 0.0), 0.3) for y in range(-6, 4)], boundary=((-2.0, -3.0), (2.0, 3.0)))
    start = {"base/x": -1.5, "base/y": 0.0, "base/yaw": 3.0, "mast_turn": 0.0}
    goal = {"base/x": 1.5, "base/y": 0.0, "base/yaw": -3.0, "mast_turn": 1.0}
    with support.connect() as ros:
        support.load(ros, support.ROVER)
        reply = support.plan(ros, start, goal, world, base_dofs=True)
        names, points = support.check_trajectory(model, reply, start, goal, world, base_free=True)
    assert sorted(names) == ["base/x", "base/y", "base/yaw", "mast_turn"], names
    assert max(point[names.index("base/y")] for point in points) > 1.5, "must drive around the wall"


def test_continuous_joint_wraps_the_short_way_and_revolute_does_not():
    spinner = support.ReferenceModel(support.SPINNER)
    world = support.scene([((1.0, 0.0, 0.0), 0.2)])
    with support.connect() as ros:
        support.load(ros, support.SPINNER)
        reply = support.plan(ros, {"spin": 3.0}, {"spin": -3.0}, world)
        names, points = support.check_trajectory(spinner, reply, {"spin": 3.0}, {"spin": -3.0}, world, circular=("spin",))
        assert all(abs(support.wrap(point[0])) > 2.9 for point in points), "took the long way"
        assert points[-1][0] == -3.0
        arm = support.ReferenceModel(support.PLANAR_ARM)
        support.load(ros, support.PLANAR_ARM)
        open_world = support.scene()
        reply = support.plan(ros, {"shoulder": 2.9}, {"shoulder": -2.9}, open_world)
        names, points = support.check_trajectory(arm, reply, {"shoulder": 2.9}, {"shoulder": -2.9}, open_world)
        assert len(points) > 100 and any(abs(point[names.index("shoulder")]) < 0.05 for point in points)


def test_disconnected_and_invalid_problems_are_not_found_in_time():
    world = support.scene([((0.7, 0.0, 0.0), 0.1)])
    with support.connect() as ros:
        support.load(ros, support.ONE_JOINT)
        began = time.monotonic()
        blocked = support.plan(ros, {"swing": -0.8}, {"swing": 0.8}, world)
        assert time.monotonic() - began < 20.0
        assert blocked["result"] is True and blocked["values"]["found"] is False and blocked["status"], blocked
        inside = support.plan(ros, {"swing": 0.0}, {"swing": 0.8}, world)
        assert inside["values"].get("found") is not True, inside
        beyond = support.plan(ros, {"swing": -0.8}, {"swing": 1.2}, support.scene())
        assert beyond["values"].get("found") is not True, beyond


def test_malformed_motion_requests_are_rejected_with_the_description_version():
    good = {"start": support.configuration({"swing": -0.5}), "goal": support.configuration({"swing": 0.5}),
            "scene": support.scene(), "base_dofs": False, "max_iterations": 2000}
    broken = [dict(good, base_dofs="no"), dict(good, start={"name": ["swing"], "position": []}),
              dict(good, goal={"name": ["swing"], "position": ["0.5"]}), dict(good, goal={"name": ["swing"], "position": [True]}),
              dict(good, scene={"boundary": {"min": [0, 0], "max": [1, 1, 1]}, "spheres": []}),
              dict(good, scene={"boundary": {"min": [0, 0, 0], "max": [1, 1, 1]}, "spheres": [{"center": [0, 0, 0], "radius": "1"}]}),
              {key: value for key, value in good.items() if key != "start"}]
    with support.connect() as ros:
        version = support.load(ros, support.ONE_JOINT)
        for args in broken:
            reply = ros.call_service(support.PLAN_MOTION, args)
            assert reply["result"] is False and reply["status"], (args, reply)
            assert reply["values"]["description_version"] >= version, reply
        ignored = dict(good, start={"name": ["ghost", "swing"], "position": ["x", -0.5]})
        reply = ros.call_service(support.PLAN_MOTION, ignored)
    assert reply["result"] is True and reply["values"]["found"] is True, reply
