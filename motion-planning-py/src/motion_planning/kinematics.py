from motion_planning.transform import IDENTITY, Quat, Transform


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


def link_poses(robot, positions):
    poses = [IDENTITY] * len(robot.links)
    for joint in robot.joints:
        poses[joint.child] = poses[joint.parent].compose(joint_transform(joint, position_of(joint, positions)))
    return poses
