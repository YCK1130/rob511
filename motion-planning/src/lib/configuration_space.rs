use crate::collision::Scene;
use crate::random::Xorshift;
use crate::robot_model::{BasePose, RobotModel, RobotState, Validity};
use crate::rrt_connect::{Space, State};
use crate::urdf::JointKind;
use std::f64::consts::PI;

pub const BASE_X: &str = "base/x";
pub const BASE_Y: &str = "base/y";
pub const BASE_YAW: &str = "base/yaw";
pub const RESOLUTION: f64 = 0.049;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Range {
    Bounded(f64, f64),
    Circular,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Role {
    Joint(usize),
    BaseX,
    BaseY,
    BaseYaw,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Coordinate {
    pub name: String,
    pub role: Role,
    pub range: Range,
}

pub struct ConfigurationSpace<'a> {
    pub model: &'a RobotModel,
    pub scene: &'a Scene,
    pub coordinates: Vec<Coordinate>,
    pub base_free: bool,
}

pub fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

impl<'a> ConfigurationSpace<'a> {
    pub fn new(model: &'a RobotModel, scene: &'a Scene, base_free: bool) -> ConfigurationSpace<'a> {
        let mut coordinates: Vec<Coordinate> = model
            .robot
            .joints
            .iter()
            .enumerate()
            .filter(|(_, joint)| joint.kind.is_movable())
            .map(|(index, joint)| Coordinate {
                name: joint.name.clone(),
                role: Role::Joint(index),
                range: match (joint.kind, joint.limit) {
                    (JointKind::Continuous, _) | (_, None) => Range::Circular,
                    (_, Some(limit)) => Range::Bounded(limit.lower, limit.upper),
                },
            })
            .collect();
        if base_free {
            let boundary = scene.boundary;
            coordinates.push(Coordinate { name: BASE_X.into(), role: Role::BaseX, range: Range::Bounded(boundary.min[0], boundary.max[0]) });
            coordinates.push(Coordinate { name: BASE_Y.into(), role: Role::BaseY, range: Range::Bounded(boundary.min[1], boundary.max[1]) });
            coordinates.push(Coordinate { name: BASE_YAW.into(), role: Role::BaseYaw, range: Range::Circular });
        }
        ConfigurationSpace { model, scene, coordinates, base_free }
    }

    pub fn names(&self) -> Vec<String> {
        self.coordinates.iter().map(|coordinate| coordinate.name.clone()).collect()
    }

    pub fn robot_state(&self, state: &[f64]) -> RobotState {
        let mut joints = vec![0.0; self.model.robot.joints.len()];
        let mut base = BasePose::ORIGIN;
        for (coordinate, value) in self.coordinates.iter().zip(state) {
            match coordinate.role {
                Role::Joint(index) => joints[index] = *value,
                Role::BaseX => base.x = *value,
                Role::BaseY => base.y = *value,
                Role::BaseYaw => base.yaw = *value,
            }
        }
        RobotState { joints, base, base_free: self.base_free }
    }

    pub fn validity(&self, state: &[f64]) -> Validity {
        self.model.validity(&self.robot_state(state), self.scene)
    }

    pub fn interpolate(&self, from: &[f64], to: &[f64]) -> Vec<State> {
        let delta = self.difference(from, to);
        let largest = delta.iter().fold(0.0f64, |acc, change| acc.max(change.abs()));
        let count = (largest / RESOLUTION).ceil().max(1.0) as usize;
        (1..=count)
            .map(|k| if k == count { to.to_vec() } else { from.iter().zip(&delta).map(|(value, change)| value + change * k as f64 / count as f64).collect() })
            .collect()
    }

    pub fn densify(&self, path: &[State]) -> Vec<State> {
        let mut dense = vec![path[0].clone()];
        for pair in path.windows(2) {
            dense.extend(self.interpolate(&pair[0], &pair[1]));
        }
        dense
    }
}

impl<'a> Space for ConfigurationSpace<'a> {
    fn sample(&self, rng: &mut Xorshift) -> State {
        self.coordinates
            .iter()
            .map(|coordinate| match coordinate.range {
                Range::Bounded(lower, upper) => rng.uniform(lower, upper),
                Range::Circular => rng.uniform(-PI, PI),
            })
            .collect()
    }

    fn difference(&self, from: &[f64], to: &[f64]) -> State {
        self.coordinates
            .iter()
            .zip(from.iter().zip(to))
            .map(|(coordinate, (a, b))| match coordinate.range {
                Range::Circular => wrap(b - a),
                Range::Bounded(..) => b - a,
            })
            .collect()
    }

    fn motion_valid(&self, from: &[f64], to: &[f64]) -> bool {
        self.interpolate(from, to).iter().all(|state| self.validity(state) == Validity::Valid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plane::Rectangle;
    use crate::robot_model::RobotModel;
    use crate::urdf::parse_robot;

    fn model() -> RobotModel {
        RobotModel::new(
            parse_robot(
                r#"<robot><link name="a"/><link name="b"/><link name="c"/>
                <joint name="hinge" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
                <joint name="wheel" type="continuous"><parent link="b"/><child link="c"/><axis xyz="0 0 1"/></joint></robot>"#,
            )
            .unwrap(),
        )
    }

    fn open_scene() -> Scene {
        Scene { boundary: Rectangle { min: [-2.0, -1.0], max: [2.0, 1.0] }, spheres: vec![] }
    }

    #[test]
    fn coordinates_list_joints_then_base_with_ranges() {
        let model = model();
        let scene = open_scene();
        let space = ConfigurationSpace::new(&model, &scene, true);
        assert_eq!(space.names(), vec!["hinge", "wheel", BASE_X, BASE_Y, BASE_YAW]);
        assert_eq!(space.coordinates[0].range, Range::Bounded(-3.0, 3.0));
        assert_eq!(space.coordinates[1].range, Range::Circular);
        assert_eq!(space.coordinates[2].range, Range::Bounded(-2.0, 2.0));
    }

    #[test]
    fn circular_coordinates_take_the_short_way_and_end_on_the_goal_value() {
        let model = model();
        let scene = open_scene();
        let space = ConfigurationSpace::new(&model, &scene, false);
        let path = space.densify(&[vec![2.9, 3.0], vec![-2.9, -3.0]]);
        let last = path.last().unwrap();
        assert_eq!(last, &vec![-2.9, -3.0]);
        for pair in path.windows(2) {
            assert!((pair[1][0] - pair[0][0]).abs() <= 0.05);
            assert!(wrap(pair[1][1] - pair[0][1]).abs() <= 0.05);
        }
        assert!(path.iter().all(|state| state[1].abs() >= 2.9));
        assert!(path.iter().any(|state| state[0].abs() < 0.05));
    }
}
