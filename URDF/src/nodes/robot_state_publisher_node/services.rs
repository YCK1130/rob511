use crate::json::Json;
use crate::kinematics::{joint_edges, JointPositions};
use crate::msgs::{parse_joint_state, tf_message, Stamp};
use crate::urdf::{parse_robot, Robot};

pub const ROBOT_DESCRIPTION: &str = "robot_description";
pub const DESCRIPTION_STATUS: &str = "/robot_state_publisher/description_status";

#[derive(Debug, Clone, PartialEq)]
pub struct DescriptionStatus {
    pub version: u64,
    pub accepted: bool,
    pub error: String,
    pub loaded_version: u64,
    pub root_link: String,
}

impl DescriptionStatus {
    pub fn to_json(&self) -> Json {
        Json::obj(vec![
            ("version", Json::Number(self.version as f64)),
            ("accepted", Json::Bool(self.accepted)),
            ("error", Json::String(self.error.clone())),
            ("loaded_version", Json::Number(self.loaded_version as f64)),
            ("root_link", Json::String(self.root_link.clone())),
        ])
    }
}

struct LoadedRobot {
    robot: Robot,
    version: u64,
}

pub struct RobotState {
    loaded: Option<LoadedRobot>,
    positions: JointPositions,
    stamp: Stamp,
}

impl Default for RobotState {
    fn default() -> Self {
        RobotState { loaded: None, positions: JointPositions::new(), stamp: Stamp::ZERO }
    }
}

impl RobotState {
    pub fn load(&mut self, version: u64, robot: Robot) {
        self.loaded = Some(LoadedRobot { robot, version });
    }

    pub fn status(&self, version: u64, outcome: Result<(), String>) -> DescriptionStatus {
        let (loaded_version, root_link) = match &self.loaded {
            Some(loaded) => (loaded.version, loaded.robot.root_name().to_string()),
            None => (0, String::new()),
        };
        DescriptionStatus { version, accepted: outcome.is_ok(), error: outcome.err().unwrap_or_default(), loaded_version, root_link }
    }

    pub fn apply_joint_states(&mut self, message: &Json) {
        if let Some(state) = parse_joint_state(message) {
            self.positions = state.positions.into_iter().collect();
            self.stamp = state.stamp;
        }
    }

    pub fn tf_message(&self) -> Option<Json> {
        let loaded = self.loaded.as_ref()?;
        Some(tf_message(self.stamp, &joint_edges(&loaded.robot, &self.positions)))
    }
}

pub fn parse_description(value: &Json) -> Result<Robot, String> {
    let text = value.as_str().ok_or("robot_description is not a JSON string")?;
    parse_robot(text)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::msgs::parse_tf;

    const ARM: &str = r#"<robot><link name="base"/><link name="tip"/>
        <joint name="spin" type="continuous"><parent link="base"/><child link="tip"/><origin xyz="0 0 1"/><axis xyz="0 0 1"/></joint>
        <link name="flag"/><joint name="mount" type="fixed"><parent link="tip"/><child link="flag"/></joint></robot>"#;

    fn loaded_state() -> RobotState {
        let mut state = RobotState::default();
        state.load(4, parse_description(&Json::String(ARM.into())).unwrap());
        state
    }

    fn spin_rotation_w(state: &RobotState) -> f64 {
        let (_, edges) = parse_tf(&state.tf_message().unwrap()).unwrap();
        edges.iter().find(|edge| edge.child == "tip").unwrap().transform.rotation.w
    }

    #[test]
    fn no_tf_before_a_robot_loads() {
        assert_eq!(RobotState::default().tf_message(), None);
        assert_eq!(RobotState::default().status(3, Err("bad".into())).to_json().to_string(), r#"{"version":3,"accepted":false,"error":"bad","loaded_version":0,"root_link":""}"#);
    }

    #[test]
    fn tf_has_one_entry_per_joint_including_fixed() {
        let (stamp, edges) = parse_tf(&loaded_state().tf_message().unwrap()).unwrap();
        assert_eq!(stamp, Stamp::ZERO);
        let pairs: Vec<(&str, &str)> = edges.iter().map(|edge| (edge.parent.as_str(), edge.child.as_str())).collect();
        assert_eq!(pairs, [("base", "tip"), ("tip", "flag")]);
    }

    #[test]
    fn status_describes_the_robot_in_effect() {
        let state = loaded_state();
        assert_eq!(state.status(4, Ok(())), DescriptionStatus { version: 4, accepted: true, error: String::new(), loaded_version: 4, root_link: "base".into() });
        let rejected = state.status(5, Err("bad xml".into()));
        assert_eq!((rejected.accepted, rejected.loaded_version, rejected.root_link.as_str()), (false, 4, "base"));
    }

    #[test]
    fn each_joint_state_message_replaces_the_last_and_sets_the_stamp() {
        let mut state = loaded_state();
        state.apply_joint_states(&parse(r#"{"header":{"stamp":{"sec":9,"nanosec":1}},"name":["spin","mount","ghost"],"position":[3.141592653589793,5,7]}"#).unwrap());
        assert!(spin_rotation_w(&state).abs() < 1e-12);
        let (stamp, edges) = parse_tf(&state.tf_message().unwrap()).unwrap();
        assert_eq!(stamp, Stamp { sec: 9.0, nanosec: 1.0 });
        assert_eq!(edges[1].transform.rotation.w, 1.0);
        state.apply_joint_states(&parse(r#"{"header":{"stamp":{"sec":10,"nanosec":0}},"name":["ghost"],"position":[1]}"#).unwrap());
        assert_eq!(spin_rotation_w(&state), 1.0);
    }

    #[test]
    fn non_string_descriptions_are_rejected() {
        for value in ["3", "null", "{}", r#"[""]"#] {
            assert!(parse_description(&parse(value).unwrap()).is_err(), "{value}");
        }
    }
}
