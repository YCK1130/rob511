import math

import support

from urdf_fk.kinematics import (
    Edge,
    edge_tree_poses,
    edge_tree_root,
    joint_edges,
    joint_transform,
    link_poses,
)
from urdf_fk.transform import IDENTITY, UNIT_X, Vec3
from urdf_fk.urdf import parse_robot


def single_joint(joint_type, origin, axis):
    return parse_robot(
        """<robot><link name="a"/><link name="b"/><joint name="j" type="{}"><parent link="a"/><child link="b"/>
        <origin {}/><axis xyz="{}"/><limit lower="-10" upper="10"/></joint></robot>""".format(
            joint_type, origin, axis
        )
    )


def test_joint_types_move_their_child_links():
    assert support.close_vectors(
        link_poses(single_joint("fixed", 'xyz="1 2 3"', "1 0 0"), {})[1].translation,
        Vec3(1.0, 2.0, 3.0),
    )
    for rpy, probe, expected in [
        ("1.5707963267948966 0 0", Vec3(0.0, 1.0, 0.0), Vec3(0.0, 0.0, 1.0)),
        ("0 1.5707963267948966 0", Vec3(0.0, 0.0, 1.0), Vec3(1.0, 0.0, 0.0)),
        ("0 0 1.5707963267948966", Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0)),
    ]:
        rotated = single_joint("fixed", 'rpy="{}"'.format(rpy), "1 0 0")
        assert support.close_vectors(
            link_poses(rotated, {})[1].apply(probe), expected
        ), rpy
    arm = parse_robot(
        """<robot><link name="base"/><link name="l1"/><link name="l2"/><link name="tool"/>
        <joint name="q1" type="revolute"><parent link="base"/><child link="l1"/><axis xyz="0 0 1"/><limit/></joint>
        <joint name="q2" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit/></joint>
        <joint name="t" type="fixed"><parent link="l2"/><child link="tool"/><origin xyz="0.5 0 0"/></joint></robot>"""
    )
    for q1, q2 in [(0.0, 0.0), (math.pi / 2, 0.0), (0.3, -1.1), (-2.0, 2.5)]:
        tool = link_poses(arm, {"q1": q1, "q2": q2})[arm.link_id("tool")]
        expected = Vec3(
            math.cos(q1) + 0.5 * math.cos(q1 + q2),
            math.sin(q1) + 0.5 * math.sin(q1 + q2),
            0.0,
        )
        assert support.close_vectors(tool.translation, expected), (q1, q2)
    doubled = single_joint("revolute", "", "0 0 2")
    assert support.close_vectors(
        joint_transform(doubled.joints[0], math.pi / 2).rotation.rotate(UNIT_X),
        Vec3(0.0, 1.0, 0.0),
    )
    diagonal = single_joint("revolute", "", "1 1 0")
    assert support.close_vectors(
        joint_transform(diagonal.joints[0], math.pi).rotation.rotate(UNIT_X),
        Vec3(0.0, 1.0, 0.0),
    )
    slider = single_joint(
        "prismatic", 'xyz="1 0 0" rpy="0 0 1.5707963267948966"', "2 0 0"
    )
    assert support.close_vectors(
        joint_transform(slider.joints[0], 0.7).translation, Vec3(1.0, 1.4, 0.0)
    )
    elbow = single_joint("revolute", 'xyz="1 0 0"', "0 0 1")
    pivot = joint_transform(elbow.joints[0], math.pi / 2)
    assert support.close_vectors(
        pivot.translation, Vec3(1.0, 0.0, 0.0)
    ) and support.close_vectors(pivot.apply(UNIT_X), Vec3(1.0, 1.0, 0.0))
    wheel = single_joint("continuous", "", "0 0 1")
    wrapped = joint_transform(wheel.joints[0], 5.5 - 2.0 * math.pi)
    assert support.close_vectors(
        link_poses(wheel, {"j": 5.5})[1].rotation.rotate(UNIT_X),
        wrapped.rotation.rotate(UNIT_X),
    )
    assert link_poses(wheel, {"other": 1.0})[1] == IDENTITY
    assert link_poses(single_joint("fixed", "", "0 0 1"), {"j": 1.0})[1] == IDENTITY


def test_edge_tree_matches_robot_fk_and_survives_malformed_edges():
    tree = parse_robot(
        """<robot><link name="arm_r"/><link name="torso"/><link name="arm_l"/><link name="base"/><link name="hand"/>
        <joint name="lift" type="prismatic"><parent link="base"/><child link="torso"/><origin xyz="0 0 0.5"/><axis xyz="0 0 1"/><limit/></joint>
        <joint name="left" type="revolute"><parent link="torso"/><child link="arm_l"/><origin xyz="0 0.2 0" rpy="0.3 0 0"/><axis xyz="1 0 0"/><limit/></joint>
        <joint name="right" type="continuous"><parent link="torso"/><child link="arm_r"/><origin xyz="0 -0.2 0" rpy="0 0.4 0.1"/><axis xyz="0 1 1"/></joint>
        <joint name="wrist" type="fixed"><parent link="arm_l"/><child link="hand"/><origin xyz="0.3 0 0" rpy="0 0 1"/></joint></robot>"""
    )
    positions = {"lift": 0.25, "left": -0.8, "right": 2.2}
    expected = link_poses(tree, positions)
    edges = joint_edges(tree, positions)
    assert edge_tree_root(edges) == "base"
    poses = edge_tree_poses(edges)
    assert len(poses) == len(tree.links) and poses[0][0] == "base", poses
    probe = Vec3(0.3, -0.5, 0.9)
    for name, pose in poses:
        wanted = expected[tree.link_id(name)]
        assert support.close_vectors(pose.translation, wanted.translation), name
        assert support.close_vectors(
            pose.rotation.rotate(probe), wanted.rotation.rotate(probe)
        ), name

    def edge(parent, child):
        return Edge(parent, child, IDENTITY)

    assert edge_tree_poses([]) is None
    assert edge_tree_poses([edge("a", "b"), edge("b", "a")]) is None
    assert edge_tree_poses([edge("a", "b"), edge("c", "d")]) is None
    assert len(edge_tree_poses([edge("r", "a"), edge("a", "b"), edge("b", "a")])) == 3


if __name__ == "__main__":
    test_joint_types_move_their_child_links()
