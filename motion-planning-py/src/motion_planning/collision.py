from dataclasses import dataclass
from typing import List

from motion_planning.plane import Rectangle
from motion_planning.transform import Vec3
from motion_planning.urdf import Box, Cylinder, Sphere as SphereShape


@dataclass
class Aabb:
    min: Vec3
    max: Vec3

    @classmethod
    def centered(cls, half):
        return cls(half * -1.0, half)

    @classmethod
    def enclosing(cls, points):
        return cls(
            Vec3(min(p.x for p in points), min(p.y for p in points), min(p.z for p in points)),
            Vec3(max(p.x for p in points), max(p.y for p in points), max(p.z for p in points)),
        )

    def corners(self):
        return [
            Vec3(self.max.x if bits & 1 else self.min.x, self.max.y if bits & 2 else self.min.y, self.max.z if bits & 4 else self.min.z)
            for bits in range(8)
        ]

    def hit_by(self, center, radius):
        return (self.min.x - radius <= center.x <= self.max.x + radius
                and self.min.y - radius <= center.y <= self.max.y + radius
                and self.min.z - radius <= center.z <= self.max.z + radius)


@dataclass
class Sphere:
    center: Vec3
    radius: float


@dataclass
class Scene:
    boundary: Rectangle
    spheres: List[Sphere]


def link_box(placed):
    geometry = placed.geometry
    if isinstance(geometry, Box):
        own = Aabb.centered(geometry.size * 0.5)
    elif isinstance(geometry, Cylinder):
        own = Aabb.centered(Vec3(geometry.radius, geometry.radius, geometry.length / 2.0))
    elif isinstance(geometry, SphereShape):
        own = Aabb.centered(Vec3(geometry.radius, geometry.radius, geometry.radius))
    else:
        return None
    return Aabb.enclosing([placed.origin.apply(corner) for corner in own.corners()])


def sphere_hits_link(link_pose, box, sphere):
    return box.hit_by(link_pose.inverse().apply(sphere.center), sphere.radius)


def box_inside_boundary(link_pose, box, boundary):
    for corner in box.corners():
        world = link_pose.apply(corner)
        if not boundary.contains((world.x, world.y)):
            return False
    return True
