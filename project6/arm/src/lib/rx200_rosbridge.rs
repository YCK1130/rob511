use crate::json::Json;

pub const ROBOT_JOINT_STATES: &str = "/rx200/joint_states";
pub const JOINT_GROUP: &str = "/rx200/commands/joint_group";
pub const JOINT_SINGLE: &str = "/rx200/commands/joint_single";
pub const TORQUE_ENABLE: &str = "/rx200/torque_enable";
pub const SET_OPERATING_MODES: &str = "/rx200/set_operating_modes";
pub const VELOCITY_UNIT: f64 = 0.229 * std::f64::consts::TAU / 60.0;
pub const ACCELERATION_UNIT: f64 = 214.577 * std::f64::consts::TAU / 3600.0;

pub const ARM_GROUP: &str = "arm";
pub const ARM_JOINTS: [&str; 5] = ["waist", "shoulder", "elbow", "wrist_angle", "wrist_rotate"];
pub const GRIPPER: &str = "gripper";
pub const FINGER: &str = "left_finger";
pub const GRIPPER_PWM: f64 = 250.0;

const JOINT_STATES_THROTTLE_MS: f64 = 20.0;

fn text(value: &str) -> Json {
    Json::String(value.into())
}

pub fn subscribe_joint_states() -> Json {
    Json::obj(vec![
        ("op", text("subscribe")),
        ("id", text("subscribe:/rx200/joint_states")),
        ("topic", text(ROBOT_JOINT_STATES)),
        ("type", text("sensor_msgs/msg/JointState")),
        ("throttle_rate", Json::Number(JOINT_STATES_THROTTLE_MS)),
        ("queue_length", Json::Number(1.0)),
    ])
}

pub fn advertise_commands() -> Vec<Json> {
    [(JOINT_GROUP, "interbotix_xs_msgs/msg/JointGroupCommand"), (JOINT_SINGLE, "interbotix_xs_msgs/msg/JointSingleCommand")]
        .into_iter()
        .map(|(topic, message_type)| Json::obj(vec![("op", text("advertise")), ("id", text(&format!("advertise:{topic}"))), ("topic", text(topic)), ("type", text(message_type))]))
        .collect()
}

fn publish(topic: &str, msg: Json) -> Json {
    Json::obj(vec![("op", text("publish")), ("topic", text(topic)), ("msg", msg)])
}

pub fn arm_command(positions: &[f64]) -> Json {
    publish(JOINT_GROUP, Json::obj(vec![("name", text(ARM_GROUP)), ("cmd", Json::Array(positions.iter().copied().map(Json::Number).collect()))]))
}

pub fn gripper_command(effort: f64) -> Json {
    publish(JOINT_SINGLE, Json::obj(vec![("name", text(GRIPPER)), ("cmd", Json::Number(effort))]))
}

pub fn torque_call(id: &str, enable: bool) -> Json {
    Json::obj(vec![
        ("op", text("call_service")),
        ("id", text(id)),
        ("service", text(TORQUE_ENABLE)),
        ("type", text("interbotix_xs_msgs/srv/TorqueEnable")),
        ("args", Json::obj(vec![("cmd_type", text("group")), ("name", text("all")), ("enable", Json::Bool(enable))])),
    ])
}

pub fn speed_limit_call(id: &str, speed: f64, acceleration: f64) -> Json {
    Json::obj(vec![
        ("op", text("call_service")),
        ("id", text(id)),
        ("service", text(SET_OPERATING_MODES)),
        ("type", text("interbotix_xs_msgs/srv/OperatingModes")),
        (
            "args",
            Json::obj(vec![
                ("cmd_type", text("group")),
                ("name", text(ARM_GROUP)),
                ("mode", text("position")),
                ("profile_type", text("velocity")),
                ("profile_velocity", Json::Number((speed / VELOCITY_UNIT).round().max(1.0))),
                ("profile_acceleration", Json::Number((acceleration / ACCELERATION_UNIT).round().max(1.0))),
            ]),
        ),
    ])
}

pub fn service_response_id(message: &Json) -> Option<&str> {
    (message.get("op").and_then(Json::as_str) == Some("service_response")).then(|| message.get("id").and_then(Json::as_str)).flatten()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn commands_match_the_interbotix_messages() {
        assert_eq!(arm_command(&[0.0, -1.88, 1.5, 0.8, 0.0]).to_string(), r#"{"op":"publish","topic":"/rx200/commands/joint_group","msg":{"name":"arm","cmd":[0,-1.88,1.5,0.8,0]}}"#);
        assert_eq!(gripper_command(-GRIPPER_PWM).to_string(), r#"{"op":"publish","topic":"/rx200/commands/joint_single","msg":{"name":"gripper","cmd":-250}}"#);
        assert_eq!(
            torque_call("t1", false).to_string(),
            r#"{"op":"call_service","id":"t1","service":"/rx200/torque_enable","type":"interbotix_xs_msgs/srv/TorqueEnable","args":{"cmd_type":"group","name":"all","enable":false}}"#
        );
    }

    #[test]
    fn speed_limits_use_the_velocity_profile_in_dynamixel_units() {
        assert_eq!(
            speed_limit_call("s1", 3.14, 5.6).to_string(),
            r#"{"op":"call_service","id":"s1","service":"/rx200/set_operating_modes","type":"interbotix_xs_msgs/srv/OperatingModes","args":{"cmd_type":"group","name":"arm","mode":"position","profile_type":"velocity","profile_velocity":131,"profile_acceleration":15}}"#
        );
    }

    #[test]
    fn subscriptions_and_advertisements_name_ros2_types() {
        assert_eq!(subscribe_joint_states().get("type").unwrap().as_str(), Some("sensor_msgs/msg/JointState"));
        let advertised = advertise_commands();
        let topics: Vec<&str> = advertised.iter().map(|message| message.get("topic").unwrap().as_str().unwrap()).collect();
        assert_eq!(topics, [JOINT_GROUP, JOINT_SINGLE]);
    }

    #[test]
    fn only_service_responses_carry_a_response_id() {
        assert_eq!(service_response_id(&parse(r#"{"op":"service_response","id":"t1","result":true}"#).unwrap()), Some("t1"));
        assert_eq!(service_response_id(&parse(r#"{"op":"publish","id":"t1"}"#).unwrap()), None);
    }
}
