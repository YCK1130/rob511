import math
from dataclasses import dataclass
from typing import List, Tuple

Point = Tuple[float, float]


@dataclass
class Circle:
    center: Point
    radius: float

    def contains(self, p):
        return distance(p, self.center) <= self.radius

    def touches_segment(self, a, b):
        d = (b[0] - a[0], b[1] - a[1])
        length_squared = d[0] * d[0] + d[1] * d[1]
        if length_squared == 0.0:
            t = 0.0
        else:
            t = min(max(((self.center[0] - a[0]) * d[0] + (self.center[1] - a[1]) * d[1]) / length_squared, 0.0), 1.0)
        return distance(self.center, (a[0] + t * d[0], a[1] + t * d[1])) <= self.radius


@dataclass
class Rectangle:
    min: Point
    max: Point

    def contains(self, p):
        return self.min[0] <= p[0] <= self.max[0] and self.min[1] <= p[1] <= self.max[1]


@dataclass
class World:
    boundary: Rectangle
    obstacles: List[Circle]

    def point_valid(self, p):
        return self.boundary.contains(p) and not any(circle.contains(p) for circle in self.obstacles)

    def segment_valid(self, a, b):
        if not (self.boundary.contains(a) and self.boundary.contains(b)):
            return False
        return not any(circle.touches_segment(a, b) for circle in self.obstacles)

    def sample(self, rng):
        return [rng.uniform(self.boundary.min[0], self.boundary.max[0]), rng.uniform(self.boundary.min[1], self.boundary.max[1])]

    def difference(self, origin, target):
        return [target[0] - origin[0], target[1] - origin[1]]

    def distance(self, origin, target):
        return math.hypot(target[0] - origin[0], target[1] - origin[1])

    def motion_valid(self, origin, target):
        return self.segment_valid(origin, target)


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])
