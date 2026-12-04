from dataclasses import dataclass

from motion_planning.collision import box_inside_boundary, link_box, sphere_hits_link
from motion_planning.kinematics import joint_transform
from motion_planning.transform import IDENTITY, UNIT_Z, Quat, Transform, Vec3

VALID, JOINT_LIMIT, OUTSIDE_BOUNDARY, COLLISION = "valid", "joint_limit", "outside_boundary", "collision"


@dataclass
class BasePose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def transform(self):
        return Transform(Vec3(self.x, self.y, 0.0), Quat.from_axis_angle(UNIT_Z, self.yaw))


@dataclass
class RobotState:
    joints: list
    base: BasePose
    base_free: bool


class RobotModel:
    def __init__(self, robot):
        self.robot = robot
        self.boxes = []
        for link in robot.links:
            placed = link.collision_shape()
            self.boxes.append(None if placed is None else link_box(placed))
        self.base_links = [False] * len(robot.links)
        self.base_links[robot.root] = True
        for joint in robot.joints:
            if joint.kind == "fixed" and self.base_links[joint.parent]:
                self.base_links[joint.child] = True
        self.boxed = [link for link, box in enumerate(self.boxes) if box is not None]

    def link_poses(self, joints, base):
        poses = [IDENTITY] * len(self.robot.links)
        poses[self.robot.root] = base.transform()
        for joint, q in zip(self.robot.joints, joints):
            poses[joint.child] = poses[joint.parent].compose(joint_transform(joint, q))
        return poses

    def validity(self, state, scene):
        for joint, q in zip(self.robot.joints, state.joints):
            if joint.is_movable() and joint.limit is not None and (q < joint.limit.lower or q > joint.limit.upper):
                return JOINT_LIMIT
        if state.base_free and not scene.boundary.contains((state.base.x, state.base.y)):
            return OUTSIDE_BOUNDARY
        poses = self.link_poses(state.joints, state.base)
        for link in self.boxed:
            if self.base_links[link] and not box_inside_boundary(poses[link], self.boxes[link], scene.boundary):
                return OUTSIDE_BOUNDARY
        for link in self.boxed:
            for sphere in scene.spheres:
                if sphere_hits_link(poses[link], self.boxes[link], sphere):
                    return COLLISION
        return VALID
