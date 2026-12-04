use crate::urdf::{Joint, JointKind, Limit, Robot};
use std::collections::HashMap;

pub const SERVO_GAIN: f64 = 6.0;

#[derive(Debug, Clone, PartialEq)]
struct ServoJoint {
    name: String,
    limit: Option<Limit>,
    position: f64,
}

impl ServoJoint {
    fn clamp(&self, q: f64) -> f64 {
        match self.limit {
            Some(limit) => q.clamp(limit.lower, limit.upper),
            None => q,
        }
    }

    fn rest(&self) -> f64 {
        match self.limit {
            Some(limit) => (limit.lower + limit.upper) / 2.0,
            None => 0.0,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct Servo {
    joints: Vec<ServoJoint>,
    setpoints: HashMap<String, f64>,
}

fn limit_of(joint: &Joint) -> Option<Limit> {
    match joint.kind {
        JointKind::Continuous => None,
        _ => joint.limit,
    }
}

impl Servo {
    pub fn load(&mut self, robot: &Robot) {
        let previous: HashMap<String, f64> = self.positions().into_iter().collect();
        self.joints = robot
            .movable_joints()
            .map(|joint| {
                let mut servo_joint = ServoJoint { name: joint.name.clone(), limit: limit_of(joint), position: 0.0 };
                servo_joint.position = servo_joint.clamp(previous.get(&joint.name).copied().unwrap_or(0.0));
                servo_joint
            })
            .collect();
    }

    pub fn set_targets(&mut self, targets: &[(String, f64)]) {
        for (name, q) in targets {
            self.setpoints.insert(name.clone(), *q);
        }
    }

    pub fn reset(&mut self) {
        let rests: Vec<(String, f64)> = self.joints.iter().map(|joint| (joint.name.clone(), joint.rest())).collect();
        self.set_targets(&rests);
    }

    pub fn step(&mut self, dt: f64, gain: f64) {
        let fraction = (gain * dt).clamp(0.0, 1.0);
        for joint in &mut self.joints {
            if let Some(&target) = self.setpoints.get(&joint.name) {
                let target = joint.clamp(target);
                joint.position = joint.clamp(joint.position + (target - joint.position) * fraction);
            }
        }
    }

    pub fn positions(&self) -> Vec<(String, f64)> {
        self.joints.iter().map(|joint| (joint.name.clone(), joint.position)).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::urdf::parse_robot;

    const ARM: &str = r#"<robot><link name="base"/><link name="a"/><link name="b"/><link name="c"/>
        <joint name="lift" type="revolute"><parent link="base"/><child link="a"/><axis xyz="0 1 0"/><limit lower="-1" upper="2"/></joint>
        <joint name="spin" type="continuous"><parent link="a"/><child link="b"/></joint>
        <joint name="mount" type="fixed"><parent link="b"/><child link="c"/></joint></robot>"#;

    fn loaded() -> Servo {
        let mut servo = Servo::default();
        servo.load(&parse_robot(ARM).unwrap());
        servo
    }

    fn position(servo: &Servo, name: &str) -> f64 {
        servo.positions().into_iter().find(|(joint, _)| joint == name).unwrap().1
    }

    #[test]
    fn publishes_every_movable_joint_from_zero() {
        assert_eq!(loaded().positions(), vec![("lift".to_string(), 0.0), ("spin".to_string(), 0.0)]);
    }

    #[test]
    fn moves_toward_setpoints_without_overshoot_and_clamps_to_limits() {
        let mut servo = loaded();
        servo.set_targets(&[("lift".into(), 5.0), ("spin".into(), 10.0)]);
        servo.step(0.1, SERVO_GAIN);
        assert!((position(&servo, "lift") - 1.2).abs() < 1e-12);
        servo.step(1.0, 50.0);
        assert_eq!(position(&servo, "lift"), 2.0);
        assert_eq!(position(&servo, "spin"), 10.0);
    }

    #[test]
    fn keeps_setpoints_for_joints_loaded_later() {
        let mut servo = Servo::default();
        servo.set_targets(&[("lift".into(), -0.5)]);
        servo.step(0.1, SERVO_GAIN);
        assert!(servo.positions().is_empty());
        servo.load(&parse_robot(ARM).unwrap());
        servo.step(1.0, 50.0);
        assert_eq!(position(&servo, "lift"), -0.5);
    }

    #[test]
    fn reloading_keeps_shared_positions_clamped_to_new_limits() {
        let mut servo = loaded();
        servo.set_targets(&[("lift".into(), 2.0)]);
        servo.step(1.0, 50.0);
        servo.load(&parse_robot(&ARM.replace(r#"upper="2""#, r#"upper="0.5""#)).unwrap());
        assert_eq!(position(&servo, "lift"), 0.5);
    }

    #[test]
    fn reset_targets_the_middle_of_limits_or_zero() {
        let mut servo = loaded();
        servo.set_targets(&[("spin".into(), 3.0)]);
        servo.step(1.0, 50.0);
        servo.reset();
        servo.step(1.0, 50.0);
        assert_eq!(servo.positions(), vec![("lift".to_string(), 0.5), ("spin".to_string(), 0.0)]);
    }
}
