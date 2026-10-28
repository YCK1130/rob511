from collections import deque
from dataclasses import dataclass

from urdf_fk.transform import IDENTITY, Quat, Transform


@dataclass
class Edge:
    parent: str
    child: str
    transform: Transform


def joint_motion(joint, q):
    if joint.kind in ("revolute", "continuous"):
        unit_axis = joint.axis.normalized()
        if unit_axis is None:
            return IDENTITY
        return Transform(rotation=Quat.from_axis_angle(unit_axis, q))
    if joint.kind == "prismatic":
        return Transform(translation=joint.axis * q)
    return IDENTITY


def joint_transform(joint, q):
    return joint.origin.compose(joint_motion(joint, q))


def position_of(joint, positions):
    if joint.is_movable():
        return positions.get(joint.name, 0.0)
    return 0.0


def joint_edges(robot, positions):
    return [
        Edge(
            robot.link_name(joint.parent),
            robot.link_name(joint.child),
            joint_transform(joint, position_of(joint, positions)),
        )
        for joint in robot.joints
    ]


def link_poses(robot, positions):
    poses = [IDENTITY] * len(robot.links)
    for joint in robot.joints:
        poses[joint.child] = poses[joint.parent].compose(
            joint_transform(joint, position_of(joint, positions))
        )
    return poses


def edge_tree_root(edges):
    children = {edge.child for edge in edges}
    roots = {edge.parent for edge in edges if edge.parent not in children}
    if len(roots) != 1:
        return None
    return next(iter(roots))


def edge_tree_poses(edges):
    root = edge_tree_root(edges)
    if root is None:
        return None
    children_of = {}
    for edge in edges:
        children_of.setdefault(edge.parent, []).append(edge)
    poses = [(root, IDENTITY)]
    visited = {root}
    queue = deque([(root, IDENTITY)])
    while queue:
        link, pose = queue.popleft()
        for edge in children_of.get(link, []):
            if edge.child in visited:
                continue
            visited.add(edge.child)
            child_pose = pose.compose(edge.transform)
            poses.append((edge.child, child_pose))
            queue.append((edge.child, child_pose))
    return poses
