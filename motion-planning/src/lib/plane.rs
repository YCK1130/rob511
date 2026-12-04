use crate::random::Xorshift;
use crate::rrt_connect::{Space, State};

pub type Point = [f64; 2];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Circle {
    pub center: Point,
    pub radius: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rectangle {
    pub min: Point,
    pub max: Point,
}

#[derive(Debug, Clone, PartialEq)]
pub struct World {
    pub boundary: Rectangle,
    pub obstacles: Vec<Circle>,
}

impl Rectangle {
    pub fn contains(&self, p: Point) -> bool {
        self.min[0] <= p[0] && p[0] <= self.max[0] && self.min[1] <= p[1] && p[1] <= self.max[1]
    }
}

impl Circle {
    pub fn contains(&self, p: Point) -> bool {
        distance(p, self.center) <= self.radius
    }

    pub fn touches_segment(&self, a: Point, b: Point) -> bool {
        let d = [b[0] - a[0], b[1] - a[1]];
        let length_squared = d[0] * d[0] + d[1] * d[1];
        let t = if length_squared == 0.0 {
            0.0
        } else {
            (((self.center[0] - a[0]) * d[0] + (self.center[1] - a[1]) * d[1]) / length_squared).clamp(0.0, 1.0)
        };
        distance(self.center, [a[0] + t * d[0], a[1] + t * d[1]]) <= self.radius
    }
}

impl World {
    pub fn point_valid(&self, p: Point) -> bool {
        self.boundary.contains(p) && !self.obstacles.iter().any(|circle| circle.contains(p))
    }

    pub fn segment_valid(&self, a: Point, b: Point) -> bool {
        self.boundary.contains(a) && self.boundary.contains(b) && !self.obstacles.iter().any(|circle| circle.touches_segment(a, b))
    }
}

impl Space for World {
    fn sample(&self, rng: &mut Xorshift) -> State {
        vec![rng.uniform(self.boundary.min[0], self.boundary.max[0]), rng.uniform(self.boundary.min[1], self.boundary.max[1])]
    }

    fn difference(&self, from: &[f64], to: &[f64]) -> State {
        vec![to[0] - from[0], to[1] - from[1]]
    }

    fn motion_valid(&self, from: &[f64], to: &[f64]) -> bool {
        self.segment_valid([from[0], from[1]], [to[0], to[1]])
    }
}

fn distance(a: Point, b: Point) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn world(obstacles: Vec<Circle>) -> World {
        World { boundary: Rectangle { min: [-1.0, -2.0], max: [5.0, 2.0] }, obstacles }
    }

    #[test]
    fn segment_test_uses_the_closest_point_not_samples() {
        let circle = Circle { center: [2.0, 0.0], radius: 0.5 };
        assert!(circle.touches_segment([0.0, 0.0], [4.0, 0.0]));
        assert!(circle.touches_segment([0.0, 0.5], [4.0, 0.5]));
        assert!(!circle.touches_segment([0.0, 0.5000001], [4.0, 0.5000001]));
        assert!(!circle.touches_segment([0.0, 0.0], [1.4, 0.0]));
        assert!(circle.touches_segment([2.2, 0.1], [2.2, 0.1]));
    }

    #[test]
    fn points_on_a_circle_or_outside_the_boundary_are_invalid() {
        let w = world(vec![Circle { center: [2.0, 0.0], radius: 0.5 }]);
        assert!(!w.point_valid([2.5, 0.0]));
        assert!(w.point_valid([2.50001, 0.0]));
        assert!(w.point_valid([5.0, 2.0]));
        assert!(!w.point_valid([5.00001, 0.0]));
        assert!(!w.segment_valid([4.0, 0.0], [6.0, 0.0]));
    }
}
