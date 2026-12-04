use crate::json::Json;
use crate::msgs::{joint_state_message, parse_joint_trajectory, JointState, Stamp};
use crate::nodes::robot_state_publisher_node::services::parse_description;
use crate::services::{ok, ServiceResult};
use crate::servo::{Servo, SERVO_GAIN};

pub const JOINT_STATES: &str = "/joint_states";
pub const JOINT_TRAJECTORY: &str = "/joint_trajectory";
pub const RESET: &str = "/joint_state_publisher/reset";

#[derive(Default)]
pub struct JointStatePublisher {
    servo: Servo,
    loaded: bool,
}

impl JointStatePublisher {
    pub fn load_description(&mut self, value: &Json) {
        if let Ok(robot) = parse_description(value) {
            self.servo.load(&robot);
            self.loaded = true;
        }
    }

    pub fn apply_trajectory(&mut self, message: &Json) {
        if let Some(targets) = parse_joint_trajectory(message) {
            self.servo.set_targets(&targets);
        }
    }

    pub fn handle(&mut self, service: &str, _args: &Json) -> Option<ServiceResult> {
        match service {
            RESET => {
                self.servo.reset();
                Some(ok(Json::Object(vec![])))
            }
            _ => None,
        }
    }

    pub fn tick(&mut self, dt: f64, now: f64) -> Option<Json> {
        if !self.loaded {
            return None;
        }
        self.servo.step(dt, SERVO_GAIN);
        let stamp = Stamp { sec: now.trunc(), nanosec: (now.fract() * 1e9).round() };
        Some(joint_state_message(&JointState { stamp, positions: self.servo.positions() }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::msgs::parse_joint_state;

    const ARM: &str = r#"<robot><link name="base"/><link name="a"/><joint name="lift" type="revolute"><parent link="base"/><child link="a"/><limit lower="-1" upper="1"/></joint></robot>"#;

    #[test]
    fn publishes_nothing_until_a_valid_robot_loads() {
        let mut node = JointStatePublisher::default();
        assert_eq!(node.tick(0.1, 0.0), None);
        node.load_description(&Json::String("<robot>".into()));
        assert_eq!(node.tick(0.1, 0.0), None);
        node.load_description(&Json::String(ARM.into()));
        let state = parse_joint_state(&node.tick(0.1, 12.5).unwrap()).unwrap();
        assert_eq!(state.stamp, Stamp { sec: 12.0, nanosec: 5e8 });
        assert_eq!(state.positions, vec![("lift".to_string(), 0.0)]);
    }

    #[test]
    fn trajectories_and_reset_move_the_joints() {
        let mut node = JointStatePublisher::default();
        node.load_description(&Json::String(ARM.into()));
        node.apply_trajectory(&parse(r#"{"joint_names":["lift"],"points":[{"positions":[0.9]}]}"#).unwrap());
        let moved = parse_joint_state(&node.tick(10.0, 0.0).unwrap()).unwrap();
        assert_eq!(moved.positions, vec![("lift".to_string(), 0.9)]);
        assert!(node.handle(RESET, &Json::Object(vec![])).unwrap().result);
        let reset = parse_joint_state(&node.tick(10.0, 0.0).unwrap()).unwrap();
        assert_eq!(reset.positions, vec![("lift".to_string(), 0.0)]);
        assert!(node.handle("/other", &Json::Null).is_none());
    }
}
