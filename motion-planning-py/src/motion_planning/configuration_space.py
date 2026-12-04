import math
from dataclasses import dataclass

from motion_planning.robot_model import VALID, BasePose, RobotState
from motion_planning.rrt_connect import norm

BASE_X = "base/x"
BASE_Y = "base/y"
BASE_YAW = "base/yaw"
BASE_NAMES = (BASE_X, BASE_Y, BASE_YAW)
RESOLUTION = 0.049
CIRCULAR = None


@dataclass
class Coordinate:
    name: str
    role: object
    bounds: object


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class ConfigurationSpace:
    def __init__(self, model, scene, base_free):
        self.model = model
        self.scene = scene
        self.base_free = base_free
        self.coordinates = []
        for index, joint in enumerate(model.robot.joints):
            if not joint.is_movable():
                continue
            bounds = CIRCULAR if joint.kind == "continuous" or joint.limit is None else (joint.limit.lower, joint.limit.upper)
            self.coordinates.append(Coordinate(joint.name, index, bounds))
        if base_free:
            boundary = scene.boundary
            self.coordinates.append(Coordinate(BASE_X, BASE_X, (boundary.min[0], boundary.max[0])))
            self.coordinates.append(Coordinate(BASE_Y, BASE_Y, (boundary.min[1], boundary.max[1])))
            self.coordinates.append(Coordinate(BASE_YAW, BASE_YAW, CIRCULAR))

    def names(self):
        return [coordinate.name for coordinate in self.coordinates]

    def robot_state(self, state):
        joints = [0.0] * len(self.model.robot.joints)
        base = BasePose()
        for coordinate, value in zip(self.coordinates, state):
            if coordinate.role == BASE_X:
                base.x = value
            elif coordinate.role == BASE_Y:
                base.y = value
            elif coordinate.role == BASE_YAW:
                base.yaw = value
            else:
                joints[coordinate.role] = value
        return RobotState(joints, base, self.base_free)

    def validity(self, state):
        return self.model.validity(self.robot_state(state), self.scene)

    def sample(self, rng):
        return [rng.uniform(-math.pi, math.pi) if c.bounds is CIRCULAR else rng.uniform(c.bounds[0], c.bounds[1]) for c in self.coordinates]

    def difference(self, origin, target):
        return [wrap(b - a) if c.bounds is CIRCULAR else b - a for c, a, b in zip(self.coordinates, origin, target)]

    def distance(self, origin, target):
        return norm(self.difference(origin, target))

    def interpolate(self, origin, target):
        delta = self.difference(origin, target)
        largest = max((abs(change) for change in delta), default=0.0)
        count = max(int(math.ceil(largest / RESOLUTION)), 1)
        points = [[value + change * k / count for value, change in zip(origin, delta)] for k in range(1, count)]
        points.append(list(target))
        return points

    def densify(self, path):
        dense = [list(path[0])]
        for origin, target in zip(path, path[1:]):
            dense.extend(self.interpolate(origin, target))
        return dense

    def motion_valid(self, origin, target):
        return all(self.validity(state) == VALID for state in self.interpolate(origin, target))
