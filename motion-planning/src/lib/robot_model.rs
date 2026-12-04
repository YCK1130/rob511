use crate::collision::{box_inside_boundary, link_box, sphere_hits_link, Aabb, Scene};
use crate::kinematics::joint_transform;
use crate::transform::{Quat, Transform, Vec3};
use crate::urdf::{JointKind, Robot};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Validity {
    Valid,
    JointLimit,
    OutsideBoundary,
    Collision,
}

impl Validity {
    pub fn reason(self) -> &'static str {
        match self {
            Validity::Valid => "valid",
            Validity::JointLimit => "joint_limit",
            Validity::OutsideBoundary => "outside_boundary",
            Validity::Collision => "collision",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BasePose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl BasePose {
    pub const ORIGIN: BasePose = BasePose { x: 0.0, y: 0.0, yaw: 0.0 };

    pub fn transform(&self) -> Transform {
        Transform::new(Vec3::new(self.x, self.y, 0.0), Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), self.yaw))
    }
}

pub struct RobotState {
    pub joints: Vec<f64>,
    pub base: BasePose,
    pub base_free: bool,
}

pub struct RobotModel {
    pub robot: Robot,
    pub boxes: Vec<Option<Aabb>>,
    pub base_links: Vec<bool>,
}

impl RobotModel {
    pub fn new(robot: Robot) -> RobotModel {
        let boxes = robot.links.iter().map(|link| link.collision_shape().and_then(link_box)).collect();
        let mut base_links = vec![false; robot.links.len()];
        base_links[robot.root] = true;
        for joint in &robot.joints {
            if joint.kind == JointKind::Fixed && base_links[joint.parent] {
                base_links[joint.child] = true;
            }
        }
        RobotModel { robot, boxes, base_links }
    }

    pub fn joint_index(&self, name: &str) -> Option<usize> {
        self.robot.joints.iter().position(|joint| joint.kind.is_movable() && joint.name == name)
    }

    pub fn link_poses(&self, joints: &[f64], base: &BasePose) -> Vec<Transform> {
        let mut poses = vec![Transform::IDENTITY; self.robot.links.len()];
        poses[self.robot.root] = base.transform();
        for (joint, q) in self.robot.joints.iter().zip(joints) {
            poses[joint.child] = poses[joint.parent].compose(&joint_transform(joint, *q));
        }
        poses
    }

    pub fn validity(&self, state: &RobotState, scene: &Scene) -> Validity {
        let outside_limits = self.robot.joints.iter().zip(&state.joints).any(|(joint, q)| match joint.limit {
            Some(limit) if joint.kind.is_movable() => *q < limit.lower || *q > limit.upper,
            _ => false,
        });
        if outside_limits {
            return Validity::JointLimit;
        }
        if state.base_free && !scene.boundary.contains([state.base.x, state.base.y]) {
            return Validity::OutsideBoundary;
        }
        let poses = self.link_poses(&state.joints, &state.base);
        let boxed = || self.boxes.iter().enumerate().filter_map(|(link, aabb)| aabb.as_ref().map(|aabb| (link, aabb)));
        if boxed().any(|(link, aabb)| self.base_links[link] && !box_inside_boundary(&poses[link], aabb, &scene.boundary)) {
            return Validity::OutsideBoundary;
        }
        if boxed().any(|(link, aabb)| scene.spheres.iter().any(|sphere| sphere_hits_link(&poses[link], aabb, sphere))) {
            return Validity::Collision;
        }
        Validity::Valid
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::collision::Sphere;
    use crate::plane::Rectangle;
    use crate::urdf::parse_robot;

    const ARM: &str = r#"<robot>
        <link name="base"><collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision></link>
        <link name="plate"><visual><geometry><box size="0.4 0.4 0.02"/></geometry></visual></link>
        <link name="upper"><visual><origin xyz="0.5 0 0"/><geometry><box size="1 0.1 0.1"/></geometry></visual></link>
        <joint name="mount" type="fixed"><parent link="base"/><child link="plate"/></joint>
        <joint name="shoulder" type="revolute"><parent link="plate"/><child link="upper"/><axis xyz="0 0 1"/><limit lower="-2" upper="2"/></joint>
    </robot>"#;

    fn scene(spheres: Vec<Sphere>) -> Scene {
        Scene { boundary: Rectangle { min: [-3.0, -3.0], max: [3.0, 3.0] }, spheres }
    }

    fn state(shoulder: f64, base: BasePose) -> RobotState {
        RobotState { joints: vec![0.0, shoulder], base, base_free: true }
    }

    #[test]
    fn base_links_follow_fixed_joints_only() {
        let model = RobotModel::new(parse_robot(ARM).unwrap());
        assert_eq!(model.base_links, vec![true, true, false]);
    }

    #[test]
    fn validity_reports_limits_then_boundary_then_collision() {
        let model = RobotModel::new(parse_robot(ARM).unwrap());
        let obstacle = scene(vec![Sphere { center: Vec3::new(0.0, 0.8, 0.0), radius: 0.1 }]);
        assert_eq!(model.validity(&state(0.0, BasePose::ORIGIN), &obstacle), Validity::Valid);
        assert_eq!(model.validity(&state(std::f64::consts::FRAC_PI_2, BasePose::ORIGIN), &obstacle), Validity::Collision);
        assert_eq!(model.validity(&state(2.5, BasePose::ORIGIN), &obstacle), Validity::JointLimit);
        assert_eq!(model.validity(&state(0.0, BasePose { x: 2.85, y: 0.0, yaw: 0.0 }), &obstacle), Validity::OutsideBoundary);
        assert_eq!(model.validity(&state(0.0, BasePose { x: 0.0, y: -0.8, yaw: std::f64::consts::PI }), &scene(vec![Sphere { center: Vec3::new(-0.5, -0.8, 0.0), radius: 0.05 }])), Validity::Collision);
    }
}
