use crate::json::Json;
use crate::msgs::pose_message;
use crate::transform::{Quat, Transform, Vec3};

pub const SLAM_POSE: (&str, &str) = ("SLAM_POSE", "pose2D_t");
pub const SLAM_MAP: (&str, &str) = ("SLAM_MAP", "occupancy_grid_t");
pub const CONTROLLER_PATH: (&str, &str) = ("CONTROLLER_PATH", "path2D_t");
pub const MBOT_VEL_CMD: (&str, &str) = ("MBOT_VEL_CMD", "twist2D_t");
pub const MBOT_ODOMETRY: (&str, &str) = ("MBOT_ODOMETRY", "pose2D_t");
pub const DEFAULT_SLAM_RESET_CHANNEL: &str = "MBOT_SYSTEM_RESET";
pub const SLAM_RESET_DTYPE: &str = "mbot_slam_reset_t";
pub const FULL_SLAM_MODE: f64 = 3.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose2D {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
}

impl Pose2D {
    pub fn from_json(value: &Json) -> Option<Pose2D> {
        let field = |name| value.get(name).and_then(Json::as_f64).filter(|number| number.is_finite());
        Some(Pose2D { x: field("x")?, y: field("y")?, theta: field("theta").unwrap_or(0.0) })
    }

    pub fn wrapped(self) -> Pose2D {
        Pose2D { theta: self.theta.sin().atan2(self.theta.cos()), ..self }
    }

    pub fn to_json(self) -> Json {
        Json::obj(vec![("x", Json::Number(self.x)), ("y", Json::Number(self.y)), ("theta", Json::Number(self.theta))])
    }

    pub fn global_pose(self) -> Json {
        pose_message(&Transform::new(Vec3::new(self.x, self.y, 0.0), Quat::from_rpy(0.0, 0.0, self.theta)))
    }
}

pub fn request_message((channel, dtype): (&str, &str)) -> Json {
    Json::obj(vec![
        ("type", Json::String("request".into())),
        ("channel", Json::String(channel.into())),
        ("dtype", Json::String(dtype.into())),
        ("as_bytes", Json::Bool(false)),
    ])
}

pub fn publish_message((channel, dtype): (&str, &str), data: Json) -> Json {
    Json::obj(vec![
        ("type", Json::String("publish".into())),
        ("channel", Json::String(channel.into())),
        ("dtype", Json::String(dtype.into())),
        ("data", data),
    ])
}

pub fn path_message(path: &[Pose2D]) -> Json {
    publish_message(
        CONTROLLER_PATH,
        Json::obj(vec![
            ("path_length", Json::Number(path.len() as f64)),
            ("path", Json::Array(path.iter().map(|pose| pose.to_json()).collect())),
        ]),
    )
}

pub fn slam_reset_message(channel: &str, utime: f64) -> Json {
    publish_message(
        (channel, SLAM_RESET_DTYPE),
        Json::obj(vec![
            ("utime", Json::Number(utime)),
            ("slam_mode", Json::Number(FULL_SLAM_MODE)),
            ("slam_map_location", Json::String(String::new())),
            ("retain_pose", Json::Bool(false)),
        ]),
    )
}

pub fn stop_message() -> Json {
    publish_message(MBOT_VEL_CMD, Json::obj(vec![("vx", Json::Number(0.0)), ("vy", Json::Number(0.0)), ("wz", Json::Number(0.0))]))
}

pub fn response_data(reply: &Json, (channel, _): (&str, &str)) -> Result<Json, String> {
    match reply.get("type").and_then(Json::as_str) {
        Some("response") => reply.get("data").filter(|data| matches!(data, Json::Object(_))).cloned().ok_or_else(|| format!("{channel} response has no data")),
        Some("error") => Err(match reply.get("data") {
            Some(Json::String(message)) => format!("MBot Bridge: {message}"),
            _ => "MBot Bridge returned an error".to_string(),
        }),
        _ => Err(format!("unexpected MBot Bridge reply to {channel} request")),
    }
}

pub fn parse_path(value: &Json) -> Result<Vec<Pose2D>, String> {
    let points = value.as_array().ok_or("'path' must be an array of {x, y, theta} waypoints")?;
    if points.is_empty() {
        return Err("'path' must hold at least one waypoint".into());
    }
    points
        .iter()
        .enumerate()
        .map(|(index, point)| Pose2D::from_json(point).ok_or_else(|| format!("waypoint {} needs finite 'x' and 'y'", index + 1)))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::msgs::parse_pose;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn requests_and_publishes_match_the_bridge_envelope() {
        assert_eq!(request_message(SLAM_POSE).to_string(), r#"{"type":"request","channel":"SLAM_POSE","dtype":"pose2D_t","as_bytes":false}"#);
        assert_eq!(
            slam_reset_message("MBOT_SYSTEM_RESET", 7.0).to_string(),
            r#"{"type":"publish","channel":"MBOT_SYSTEM_RESET","dtype":"mbot_slam_reset_t","data":{"utime":7,"slam_mode":3,"slam_map_location":"","retain_pose":false}}"#
        );
        assert_eq!(stop_message().to_string(), r#"{"type":"publish","channel":"MBOT_VEL_CMD","dtype":"twist2D_t","data":{"vx":0,"vy":0,"wz":0}}"#);
        let path = [Pose2D { x: 0.5, y: 0.0, theta: 0.0 }, Pose2D { x: 0.5, y: 0.5, theta: 1.0 }];
        assert_eq!(
            path_message(&path).to_string(),
            r#"{"type":"publish","channel":"CONTROLLER_PATH","dtype":"path2D_t","data":{"path_length":2,"path":[{"x":0.5,"y":0,"theta":0},{"x":0.5,"y":0.5,"theta":1}]}}"#
        );
    }

    #[test]
    fn replies_are_data_or_errors() {
        let pose = response_data(&parse(r#"{"type":"response","channel":"SLAM_POSE","data":{"utime":0,"x":1,"y":2,"theta":3}}"#).unwrap(), SLAM_POSE).unwrap();
        assert_eq!(Pose2D::from_json(&pose), Some(Pose2D { x: 1.0, y: 2.0, theta: 3.0 }));
        assert_eq!(response_data(&parse(r#"{"type":"error","data":"No data on channel: SLAM_POSE"}"#).unwrap(), SLAM_POSE), Err("MBot Bridge: No data on channel: SLAM_POSE".into()));
        assert!(response_data(&parse(r#"{"type":"response"}"#).unwrap(), SLAM_MAP).is_err());
        assert!(response_data(&parse(r#"{"type":"publish"}"#).unwrap(), SLAM_MAP).is_err());
    }

    #[test]
    fn the_slam_pose_becomes_the_global_pose() {
        let pose = parse_pose(&Pose2D { x: 2.0, y: -1.0, theta: FRAC_PI_2 }.global_pose()).unwrap();
        assert_eq!(pose.translation.to_array(), [2.0, -1.0, 0.0]);
        let forward = pose.rotation.rotate(Vec3::new(1.0, 0.0, 0.0));
        assert!(forward.x.abs() < 1e-12 && (forward.y - 1.0).abs() < 1e-12);
    }

    #[test]
    fn paths_need_finite_waypoints() {
        assert_eq!(parse_path(&parse(r#"[{"x":1,"y":2}]"#).unwrap()), Ok(vec![Pose2D { x: 1.0, y: 2.0, theta: 0.0 }]));
        assert!(parse_path(&parse("[]").unwrap()).is_err());
        assert_eq!(parse_path(&parse(r#"[{"x":1,"y":2},{"x":"a","y":0}]"#).unwrap()), Err("waypoint 2 needs finite 'x' and 'y'".into()));
        assert!(parse_path(&Json::Null).is_err());
    }
}
