from dataclasses import dataclass
from typing import List

from robot_ik.kinematics import joint_motion
from robot_ik.transform import IDENTITY, ZERO, Transform


@dataclass
class ChainPose:
    end: Transform
    joint_frames: List[Transform]


class Chain:
    def __init__(self, endeffector, joints):
        self.endeffector = endeffector
        self.joints = joints
        self.movable = [joint for joint in joints if joint.is_movable()]

    def __repr__(self):
        return "Chain(endeffector={!r}, joints={})".format(self.endeffector, self.joint_names())

    @classmethod
    def to_link(cls, robot, endeffector):
        parent_joint = [None] * len(robot.links)
        for joint in robot.joints:
            parent_joint[joint.child] = joint
        joints = []
        link = endeffector
        while parent_joint[link] is not None:
            joints.append(parent_joint[link])
            link = parent_joint[link].parent
        joints.reverse()
        return cls(robot.link_name(endeffector), joints)

    def joint_names(self):
        return [joint.name for joint in self.movable]

    def dof(self):
        return len(self.movable)

    def pose(self, q):
        end = IDENTITY
        joint_frames = []
        index = 0
        for joint in self.joints:
            frame = end.compose(joint.origin)
            if joint.is_movable():
                joint_frames.append(frame)
                value = q[index] if index < len(q) else 0.0
                index += 1
                end = frame.compose(joint_motion(joint, value))
            else:
                end = frame
        return ChainPose(end, joint_frames)

    def jacobian(self, q):
        pose = self.pose(q)
        end_point = pose.end.translation
        return [jacobian_column(joint, frame, end_point) for joint, frame in zip(self.movable, pose.joint_frames)]

    def clamp(self, q):
        for index, joint in enumerate(self.movable):
            if joint.limit is not None:
                q[index] = min(max(q[index], joint.limit.lower), joint.limit.upper)


def jacobian_column(joint, frame, end_point):
    if joint.kind == "prismatic":
        direction = frame.rotation.rotate(joint.axis)
        return [direction.x, direction.y, direction.z, 0.0, 0.0, 0.0]
    axis = frame.rotation.rotate(joint.axis.normalized() or ZERO)
    linear = axis.cross(end_point - frame.translation)
    return [linear.x, linear.y, linear.z, axis.x, axis.y, axis.z]
