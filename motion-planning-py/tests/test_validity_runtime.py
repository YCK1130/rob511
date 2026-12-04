import math

import support

BOX = "".join(['<robot name="box">', support.link("root"),
               support.link("cube", "1 1 1", xyz="2 0 0"),
               support.joint("turn", "revolute", "root", "cube", limits=(-3.0, 3.0)), "</robot>"])

TILTED = """<robot name="tilted"><link name="root"/>
  <link name="rod"><collision><origin xyz="0 0 0.5" rpy="0 1.5707963267948966 0"/><geometry><cylinder radius="0.05" length="1"/></geometry></collision>
    <visual><geometry><box size="9 9 9"/></geometry></visual></link>
  <joint name="lift" type="prismatic"><parent link="root"/><child link="rod"/><axis xyz="0 0 2"/><limit lower="0" upper="1"/></joint>
</robot>"""


def check(ros, positions, world):
    reply = ros.call_service(support.CHECK, {"configuration": support.configuration(positions), "scene": world})
    assert reply["result"] is True, reply
    return reply["values"]["reason"]


def test_hit_flips_at_half_size_plus_radius_and_follows_the_joint():
    with support.connect() as ros:
        support.load(ros, BOX)
        for offset, expected in ((0.79, "collision"), (0.81, "valid")):
            world = support.scene([((2.0, 0.5 + 0.3 + offset - 0.8, 0.0), 0.3)])
            assert check(ros, {}, world) == expected, (offset, expected)
        quarter = support.scene([((0.0, 2.0, 0.0), 0.1)])
        assert check(ros, {}, quarter) == "valid"
        assert check(ros, {"turn": math.pi / 2}, quarter) == "collision"
        assert check(ros, {"turn": 3.5}, quarter) == "joint_limit"
        assert check(ros, {"base/x": -2.0}, quarter) == "valid"


def test_collision_geometry_wins_and_rotated_origins_are_re_boxed():
    model = support.ReferenceModel(TILTED)
    with support.connect() as ros:
        support.load(ros, TILTED)
        for positions, sphere in [({}, ((0.6, 0.0, 0.5), 0.12)), ({}, ((0.0, 0.3, 0.5), 0.2)),
                                  ({"lift": 0.25}, ((0.0, 0.0, 1.2), 0.15)), ({"lift": 0.25}, ((0.0, 0.0, 1.0), 0.0)),
                                  ({}, ((3.0, 3.0, 0.0), 0.1))]:
            world = support.scene([sphere])
            assert check(ros, positions, world) == model.reason(positions, world), (positions, sphere)
        assert check(ros, {}, support.scene([((0.0, 0.0, 0.5), 0.01)])) == "collision"
        assert check(ros, {}, support.scene([((0.0, 0.2, 0.5), 0.1)])) == "valid"


def test_boundary_applies_to_base_link_boxes_and_base_position_only():
    model = support.ReferenceModel(support.ROVER)
    tight = ((-1.0, -1.0), (1.0, 1.0))
    with support.connect() as ros:
        support.load(ros, support.ROVER)
        cases = [{"base/x": 0.75}, {"base/x": 0.85}, {"base/x": 0.6, "mast_turn": 0.0}, {"base/yaw": math.pi / 4, "base/x": 0.75},
                 {"base/x": 0.8, "base/yaw": math.pi / 2}]
        for positions in cases:
            world = support.scene(boundary=tight)
            assert check(ros, positions, world) == model.reason(positions, world, True), positions
        assert check(ros, {"base/x": 0.6}, support.scene(boundary=tight)) == "valid"
        assert check(ros, {"base/x": 0.9}, support.scene(boundary=tight)) == "outside_boundary"
