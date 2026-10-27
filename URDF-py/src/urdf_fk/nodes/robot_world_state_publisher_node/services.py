from urdf_fk.kinematics import edge_tree_poses
from urdf_fk.msgs import parse_pose, parse_tf, xform_world_message
from urdf_fk.transform import IDENTITY


class WorldState:
    def __init__(self):
        self.latest_tf = None
        self.global_pose = IDENTITY

    def __repr__(self):
        edges = None if self.latest_tf is None else len(self.latest_tf[1])
        return "WorldState(edges={}, global_pose={!r})".format(edges, self.global_pose)

    def apply_tf(self, message):
        parsed = parse_tf(message)
        if parsed is not None:
            self.latest_tf = parsed

    def apply_global_pose(self, message):
        pose = parse_pose(message)
        if pose is not None:
            self.global_pose = pose

    def xform_world_message(self):
        if self.latest_tf is None:
            return None
        stamp, edges = self.latest_tf
        poses = edge_tree_poses(edges)
        if poses is None:
            return None
        return xform_world_message(stamp, [(link, self.global_pose.compose(pose)) for link, pose in poses])
