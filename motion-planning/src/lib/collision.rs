use crate::plane::Rectangle;
use crate::transform::{Transform, Vec3};
use crate::urdf::{Geometry, PlacedGeometry};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sphere {
    pub center: Vec3,
    pub radius: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Scene {
    pub boundary: Rectangle,
    pub spheres: Vec<Sphere>,
}

impl Aabb {
    fn centered(half: Vec3) -> Aabb {
        Aabb { min: half * -1.0, max: half }
    }

    pub fn corners(&self) -> [Vec3; 8] {
        let pick = |bits: usize| {
            Vec3::new(
                if bits & 1 == 0 { self.min.x } else { self.max.x },
                if bits & 2 == 0 { self.min.y } else { self.max.y },
                if bits & 4 == 0 { self.min.z } else { self.max.z },
            )
        };
        [pick(0), pick(1), pick(2), pick(3), pick(4), pick(5), pick(6), pick(7)]
    }

    fn enclosing(points: &[Vec3]) -> Aabb {
        let fold = |pick: fn(f64, f64) -> f64, start: f64| {
            points.iter().fold(Vec3::new(start, start, start), |acc, p| Vec3::new(pick(acc.x, p.x), pick(acc.y, p.y), pick(acc.z, p.z)))
        };
        Aabb { min: fold(f64::min, f64::INFINITY), max: fold(f64::max, f64::NEG_INFINITY) }
    }

    pub fn hit_by(&self, center_in_link: Vec3, radius: f64) -> bool {
        let within = |low: f64, value: f64, high: f64| low - radius <= value && value <= high + radius;
        within(self.min.x, center_in_link.x, self.max.x)
            && within(self.min.y, center_in_link.y, self.max.y)
            && within(self.min.z, center_in_link.z, self.max.z)
    }
}

pub fn link_box(placed: &PlacedGeometry) -> Option<Aabb> {
    let own = match placed.geometry {
        Geometry::Box { size } => Aabb::centered(size * 0.5),
        Geometry::Cylinder { radius, length } => Aabb::centered(Vec3::new(radius, radius, length / 2.0)),
        Geometry::Sphere { radius } => Aabb::centered(Vec3::new(radius, radius, radius)),
        Geometry::Mesh { .. } => return None,
    };
    let moved: Vec<Vec3> = own.corners().iter().map(|corner| placed.origin.apply(*corner)).collect();
    Some(Aabb::enclosing(&moved))
}

pub fn sphere_hits_link(link_pose: &Transform, link_box: &Aabb, sphere: &Sphere) -> bool {
    link_box.hit_by(link_pose.inverse().apply(sphere.center), sphere.radius)
}

pub fn box_inside_boundary(link_pose: &Transform, link_box: &Aabb, boundary: &Rectangle) -> bool {
    link_box.corners().iter().all(|corner| {
        let world = link_pose.apply(*corner);
        boundary.contains([world.x, world.y])
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn placed(geometry: Geometry, xyz: Vec3, rpy: Vec3) -> PlacedGeometry {
        PlacedGeometry { origin: Transform::from_xyz_rpy(xyz, rpy), geometry }
    }

    fn assert_close(actual: Vec3, expected: Vec3) {
        assert!((actual - expected).norm() < 1e-9, "{actual:?} != {expected:?}");
    }

    #[test]
    fn shapes_become_centered_boxes_shifted_by_their_origin() {
        let cylinder = link_box(&placed(Geometry::Cylinder { radius: 0.05, length: 0.5 }, Vec3::new(0.25, 0.0, 0.0), Vec3::ZERO)).unwrap();
        assert_close(cylinder.min, Vec3::new(0.2, -0.05, -0.25));
        assert_close(cylinder.max, Vec3::new(0.3, 0.05, 0.25));
        let sphere = link_box(&placed(Geometry::Sphere { radius: 0.1 }, Vec3::ZERO, Vec3::ZERO)).unwrap();
        assert_close(sphere.max, Vec3::new(0.1, 0.1, 0.1));
    }

    #[test]
    fn rotated_origin_grows_the_box_to_enclose_the_corners() {
        let quarter = std::f64::consts::FRAC_PI_4;
        let turned = link_box(&placed(Geometry::Box { size: Vec3::new(2.0, 2.0, 1.0) }, Vec3::ZERO, Vec3::new(0.0, 0.0, quarter))).unwrap();
        assert_close(turned.max, Vec3::new(2f64.sqrt(), 2f64.sqrt(), 0.5));
        let tipped = link_box(&placed(Geometry::Cylinder { radius: 0.05, length: 0.5 }, Vec3::ZERO, Vec3::new(0.0, std::f64::consts::FRAC_PI_2, 0.0))).unwrap();
        assert_close(tipped.max, Vec3::new(0.25, 0.05, 0.05));
    }

    #[test]
    fn hit_flips_at_half_size_plus_radius_in_the_link_frame() {
        let unit = Aabb::centered(Vec3::new(0.5, 0.5, 0.5));
        let pose = Transform::from_xyz_rpy(Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 0.0, std::f64::consts::FRAC_PI_2));
        let touching = Sphere { center: Vec3::new(2.0, 0.7 - 1e-6, 0.0), radius: 0.2 };
        let clear = Sphere { center: Vec3::new(2.0, 0.7 + 1e-6, 0.0), radius: 0.2 };
        assert!(sphere_hits_link(&pose, &unit, &touching));
        assert!(!sphere_hits_link(&pose, &unit, &clear));
        let corner = Sphere { center: Vec3::new(2.59, 0.59, 0.59), radius: 0.1 };
        assert!(sphere_hits_link(&pose, &unit, &corner));
    }

    #[test]
    fn boundary_checks_every_corner_in_x_and_y_only() {
        let unit = Aabb::centered(Vec3::new(0.5, 0.5, 0.5));
        let boundary = Rectangle { min: [-1.0, -1.0], max: [1.0, 1.0] };
        assert!(box_inside_boundary(&Transform::from_translation(Vec3::new(0.5, 0.0, 9.0)), &unit, &boundary));
        assert!(!box_inside_boundary(&Transform::from_translation(Vec3::new(0.51, 0.0, 0.0)), &unit, &boundary));
    }
}
