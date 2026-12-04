use crate::json::Json;
use crate::msgs::{joint_state_message, parse_joint_state, parse_joint_trajectory};
use crate::nodes::robot_state_publisher_node::services::parse_description;
use crate::rx200_rosbridge::{arm_command, gripper_command, ARM_JOINTS, FINGER, GRIPPER_PWM};
use crate::websocket::Endpoint;
use std::collections::HashMap;

pub const JOINT_STATES: &str = "/joint_states";
pub const JOINT_TRAJECTORY: &str = "/joint_trajectory";
pub const STATUS: &str = "/arm/status";
pub const TORQUE: &str = "/arm/torque";
pub const GRIPPER: &str = "/arm/gripper";
pub const SPEED: &str = "/arm/speed";
pub const SPEED_RANGE: (f64, f64) = (0.05, 3.14);
pub const ACCELERATION_RANGE: (f64, f64) = (0.5, 20.0);
const DEFAULT_ACCELERATION: f64 = 5.6;

const FINGER_LIMITS: (f64, f64) = (0.015, 0.037);
const FINGER_MARGIN: f64 = 0.001;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Gripper {
    Idle,
    Opening,
    Closing,
}

impl Gripper {
    fn name(self) -> &'static str {
        match self {
            Gripper::Idle => "idle",
            Gripper::Opening => "opening",
            Gripper::Closing => "closing",
        }
    }
}

pub struct ArmBridge {
    endpoint: Option<Endpoint>,
    connected: bool,
    error: String,
    limits: HashMap<String, (f64, f64)>,
    measured: HashMap<String, f64>,
    goal: Option<[f64; 5]>,
    pending: bool,
    gripper: Gripper,
}

impl Default for ArmBridge {
    fn default() -> Self {
        ArmBridge { endpoint: None, connected: false, error: String::new(), limits: HashMap::new(), measured: HashMap::new(), goal: None, pending: false, gripper: Gripper::Idle }
    }
}

impl ArmBridge {
    pub fn set_endpoint(&mut self, value: &Json) -> bool {
        let endpoint = Endpoint::from_json(value);
        if endpoint.as_ref().ok() == self.endpoint.as_ref() {
            return false;
        }
        match endpoint {
            Ok(endpoint) => {
                self.endpoint = Some(endpoint);
                self.disconnected("connecting".into());
            }
            Err(reason) => {
                self.endpoint = None;
                self.disconnected(format!("external_robot: {reason}"));
            }
        }
        true
    }

    pub fn endpoint(&self) -> Option<Endpoint> {
        self.endpoint.clone()
    }

    pub fn connected(&mut self) {
        self.connected = true;
        self.error.clear();
    }

    pub fn disconnected(&mut self, reason: String) {
        self.connected = false;
        self.error = reason;
        self.measured.clear();
        self.goal = None;
        self.pending = false;
        self.gripper = Gripper::Idle;
    }

    pub fn load_description(&mut self, value: &Json) {
        if let Ok(robot) = parse_description(value) {
            self.limits = robot.joints.iter().filter_map(|joint| Some((joint.name.clone(), (joint.limit?.lower, joint.limit?.upper)))).collect();
        }
    }

    pub fn robot_joint_states(&mut self, message: &Json) -> Option<(Json, Option<Json>)> {
        let state = parse_joint_state(message)?;
        self.measured.extend(state.positions.iter().cloned());
        Some((joint_state_message(&state), self.gripper_stop()))
    }

    fn gripper_stop(&mut self) -> Option<Json> {
        let finger = *self.measured.get(FINGER)?;
        let (lower, upper) = self.limits.get(FINGER).copied().unwrap_or(FINGER_LIMITS);
        let reached = match self.gripper {
            Gripper::Opening => finger >= upper - FINGER_MARGIN,
            Gripper::Closing => finger <= lower + FINGER_MARGIN,
            Gripper::Idle => false,
        };
        reached.then(|| {
            self.gripper = Gripper::Idle;
            gripper_command(0.0)
        })
    }

    pub fn apply_trajectory(&mut self, message: &Json) {
        let Some(targets) = parse_joint_trajectory(message) else { return };
        let arm_targets: Vec<(usize, f64)> = targets.iter().filter_map(|(name, q)| Some((ARM_JOINTS.iter().position(|joint| joint == name)?, *q))).collect();
        if arm_targets.is_empty() || !self.connected {
            return;
        }
        let Some(mut goal) = self.goal.or_else(|| self.measured_arm()) else {
            self.error = "no /rx200/joint_states from the robot yet, so the command was dropped".into();
            return;
        };
        for (index, q) in arm_targets {
            let (lower, upper) = self.limits.get(ARM_JOINTS[index]).copied().unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
            goal[index] = q.clamp(lower, upper);
        }
        self.goal = Some(goal);
        self.pending = true;
    }

    fn measured_arm(&self) -> Option<[f64; 5]> {
        let mut positions = [0.0; 5];
        for (slot, joint) in positions.iter_mut().zip(ARM_JOINTS) {
            *slot = *self.measured.get(joint)?;
        }
        Some(positions)
    }

    pub fn take_command(&mut self) -> Option<Json> {
        if !(self.pending && self.connected) {
            return None;
        }
        self.pending = false;
        self.goal.map(|goal| arm_command(&goal))
    }

    pub fn gripper(&mut self, open: bool) -> Json {
        self.gripper = if open { Gripper::Opening } else { Gripper::Closing };
        gripper_command(if open { GRIPPER_PWM } else { -GRIPPER_PWM })
    }

    pub fn status_message(&self) -> Json {
        Json::obj(vec![
            ("connected", Json::Bool(self.connected)),
            ("url", Json::String(self.endpoint.as_ref().map(Endpoint::url).unwrap_or_default())),
            ("error", Json::String(self.error.clone())),
            ("gripper", Json::String(self.gripper.name().into())),
        ])
    }
}

pub fn speed_limits(args: &Json) -> Result<(f64, f64), String> {
    let within = |name: &str, (lower, upper): (f64, f64), unit: &str| -> Result<Option<f64>, String> {
        match args.get(name) {
            None => Ok(None),
            Some(value) => value.as_f64().filter(|number| (lower..=upper).contains(number)).map(Some).ok_or_else(|| format!("'{name}' must be from {lower} to {upper} {unit}")),
        }
    };
    let speed = within("speed", SPEED_RANGE, "rad/s")?.ok_or_else(|| format!("'speed' must be from {} to {} rad/s", SPEED_RANGE.0, SPEED_RANGE.1))?;
    let acceleration = within("acceleration", ACCELERATION_RANGE, "rad/s^2")?.unwrap_or(DEFAULT_ACCELERATION);
    Ok((speed, acceleration))
}

pub fn flag(args: &Json, name: &str) -> Result<bool, String> {
    args.get(name).and_then(Json::as_bool).ok_or_else(|| format!("'{name}' must be true or false"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::msgs::joint_trajectory_message;

    const RX200: &str = include_str!("../../../robots/rx200/rx200.urdf");

    fn ready() -> ArmBridge {
        let mut bridge = ArmBridge::default();
        bridge.load_description(&Json::String(RX200.into()));
        assert!(bridge.set_endpoint(&parse(r#"{"host":"rx200.local","port":9090}"#).unwrap()));
        bridge.connected();
        bridge
    }

    fn joint_states(pairs: &[(&str, f64)]) -> Json {
        let names: Vec<String> = pairs.iter().map(|(name, _)| format!("\"{name}\"")).collect();
        let positions: Vec<String> = pairs.iter().map(|(_, q)| q.to_string()).collect();
        parse(&format!(r#"{{"header":{{"stamp":{{"sec":5,"nanosec":7}},"frame_id":""}},"name":[{}],"position":[{}],"velocity":[],"effort":[]}}"#, names.join(","), positions.join(","))).unwrap()
    }

    fn sleeping() -> Json {
        joint_states(&[("waist", 0.0), ("shoulder", -1.88), ("elbow", 1.5), ("wrist_angle", 0.8), ("wrist_rotate", 0.0), ("gripper", 0.0), ("left_finger", 0.02), ("right_finger", -0.02)])
    }

    fn trajectory(pairs: &[(&str, f64)]) -> Json {
        joint_trajectory_message(&pairs.iter().map(|(name, q)| (name.to_string(), *q)).collect::<Vec<_>>())
    }

    fn command(bridge: &mut ArmBridge) -> Vec<f64> {
        let message = bridge.take_command().expect("a pending command");
        message.get("msg").unwrap().get("cmd").unwrap().as_array().unwrap().iter().map(|q| q.as_f64().unwrap()).collect()
    }

    #[test]
    fn robot_joint_states_are_republished_with_their_stamp() {
        let mut bridge = ready();
        let (republished, stop) = bridge.robot_joint_states(&sleeping()).unwrap();
        assert_eq!(stop, None);
        let state = parse_joint_state(&republished).unwrap();
        assert_eq!((state.stamp.sec, state.stamp.nanosec), (5.0, 7.0));
        assert_eq!(state.positions[1], ("shoulder".to_string(), -1.88));
        assert!(bridge.robot_joint_states(&parse(r#"{"name":"bad"}"#).unwrap()).is_none());
    }

    #[test]
    fn nothing_is_commanded_before_the_robot_reports_its_pose() {
        let mut bridge = ready();
        bridge.apply_trajectory(&trajectory(&[("waist", 0.5)]));
        assert_eq!(bridge.take_command(), None);
        assert!(bridge.status_message().get("error").unwrap().as_str().unwrap().contains("joint_states"));
    }

    #[test]
    fn partial_trajectories_fill_in_from_the_measured_pose_and_respect_limits() {
        let mut bridge = ready();
        bridge.robot_joint_states(&sleeping());
        bridge.apply_trajectory(&trajectory(&[("waist", 0.5), ("left_finger", 0.03), ("ghost", 1.0)]));
        assert_eq!(command(&mut bridge), vec![0.5, -1.88, 1.5, 0.8, 0.0]);
        assert_eq!(bridge.take_command(), None);
        bridge.apply_trajectory(&trajectory(&[("shoulder", 5.0), ("elbow", -5.0)]));
        let clamped = command(&mut bridge);
        assert_eq!(clamped[0], 0.5);
        assert!((clamped[1] - 113f64.to_radians()).abs() < 1e-12 && (clamped[2] + 108f64.to_radians()).abs() < 1e-12, "{clamped:?}");
        bridge.apply_trajectory(&trajectory(&[("left_finger", 0.03)]));
        assert_eq!(bridge.take_command(), None);
    }

    #[test]
    fn the_gripper_stops_pushing_at_its_finger_limits() {
        let mut bridge = ready();
        bridge.robot_joint_states(&sleeping());
        assert_eq!(bridge.gripper(true).get("msg").unwrap().get("cmd").unwrap().as_f64(), Some(GRIPPER_PWM));
        assert_eq!(bridge.robot_joint_states(&joint_states(&[("left_finger", 0.030)])).unwrap().1, None);
        assert_eq!(bridge.robot_joint_states(&joint_states(&[("left_finger", 0.0365)])).unwrap().1, Some(gripper_command(0.0)));
        assert_eq!(bridge.status_message().get("gripper").unwrap().as_str(), Some("idle"));
        bridge.gripper(false);
        assert_eq!(bridge.robot_joint_states(&joint_states(&[("left_finger", 0.025)])).unwrap().1, None);
        assert_eq!(bridge.robot_joint_states(&joint_states(&[("left_finger", 0.0155)])).unwrap().1, Some(gripper_command(0.0)));
    }

    #[test]
    fn changing_or_losing_the_robot_forgets_its_state() {
        let mut bridge = ready();
        bridge.robot_joint_states(&sleeping());
        bridge.apply_trajectory(&trajectory(&[("waist", 0.5)]));
        assert!(!bridge.set_endpoint(&parse(r#"{"host":"rx200.local","port":9090}"#).unwrap()));
        assert!(bridge.set_endpoint(&parse(r#"{"host":"other","port":9090}"#).unwrap()));
        assert_eq!(bridge.take_command(), None);
        assert_eq!(bridge.status_message().to_string(), r#"{"connected":false,"url":"ws://other:9090/","error":"connecting","gripper":"idle"}"#);
        assert!(bridge.set_endpoint(&parse(r#"{"host":"","port":9090}"#).unwrap()));
        assert_eq!(bridge.endpoint(), None);
        assert_eq!(flag(&parse(r#"{"enable":true}"#).unwrap(), "enable"), Ok(true));
        assert!(flag(&parse(r#"{"enable":1}"#).unwrap(), "enable").is_err());
    }

    #[test]
    fn speed_limits_default_the_acceleration_and_stay_in_range() {
        assert_eq!(speed_limits(&parse(r#"{"speed":1.5}"#).unwrap()), Ok((1.5, 5.6)));
        assert_eq!(speed_limits(&parse(r#"{"speed":1,"acceleration":2}"#).unwrap()), Ok((1.0, 2.0)));
        assert!(speed_limits(&parse(r#"{"speed":5}"#).unwrap()).is_err());
        assert!(speed_limits(&parse(r#"{"speed":1,"acceleration":0}"#).unwrap()).is_err());
        assert!(speed_limits(&Json::Null).is_err());
    }
}
