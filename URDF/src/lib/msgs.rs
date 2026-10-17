use crate::json::Json;
use crate::kinematics::Edge;
use crate::transform::{Quat, Transform, Vec3};

pub const GLOBAL_FRAME: &str = "global_frame";

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stamp {
    pub sec: f64,
    pub nanosec: f64,
}

impl Stamp {
    pub const ZERO: Stamp = Stamp { sec: 0.0, nanosec: 0.0 };

    pub fn from_json(stamp: &Json) -> Option<Stamp> {
        Some(Stamp { sec: stamp.get("sec")?.as_f64()?, nanosec: stamp.get("nanosec")?.as_f64()? })
    }

    pub fn to_json(self) -> Json {
        Json::obj(vec![("sec", Json::Number(self.sec)), ("nanosec", Json::Number(self.nanosec))])
    }

    fn of_message(message: &Json) -> Option<Stamp> {
        Stamp::from_json(message.get("header")?.get("stamp")?)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct JointState {
    pub stamp: Stamp,
    pub positions: Vec<(String, f64)>,
}

fn header(stamp: Stamp, frame_id: &str) -> Json {
    Json::obj(vec![("stamp", stamp.to_json()), ("frame_id", Json::String(frame_id.into()))])
}

fn vector_json(v: Vec3) -> Json {
    Json::obj(vec![("x", Json::Number(v.x)), ("y", Json::Number(v.y)), ("z", Json::Number(v.z))])
}

fn quat_json(q: Quat) -> Json {
    Json::obj(vec![("x", Json::Number(q.x)), ("y", Json::Number(q.y)), ("z", Json::Number(q.z)), ("w", Json::Number(q.w))])
}

fn parse_vector(value: &Json) -> Option<Vec3> {
    Some(Vec3::new(value.get("x")?.as_f64()?, value.get("y")?.as_f64()?, value.get("z")?.as_f64()?))
}

fn parse_quat(value: &Json) -> Option<Quat> {
    Some(Quat::new(value.get("w")?.as_f64()?, value.get("x")?.as_f64()?, value.get("y")?.as_f64()?, value.get("z")?.as_f64()?).normalized())
}

pub fn tf_message(stamp: Stamp, edges: &[Edge]) -> Json {
    let transforms = edges
        .iter()
        .map(|edge| {
            Json::obj(vec![
                ("header", header(stamp, &edge.parent)),
                ("child_frame_id", Json::String(edge.child.clone())),
                (
                    "transform",
                    Json::obj(vec![("translation", vector_json(edge.transform.translation)), ("rotation", quat_json(edge.transform.rotation))]),
                ),
            ])
        })
        .collect();
    Json::obj(vec![("transforms", Json::Array(transforms))])
}

pub fn parse_tf(message: &Json) -> Option<(Stamp, Vec<Edge>)> {
    let entries = message.get("transforms")?.as_array()?;
    let edges = entries
        .iter()
        .map(|entry| {
            let transform = entry.get("transform")?;
            Some(Edge {
                parent: entry.get("header")?.get("frame_id")?.as_str()?.to_string(),
                child: entry.get("child_frame_id")?.as_str()?.to_string(),
                transform: Transform::new(parse_vector(transform.get("translation")?)?, parse_quat(transform.get("rotation")?)?),
            })
        })
        .collect::<Option<Vec<Edge>>>()?;
    let stamp = entries.first().and_then(Stamp::of_message).unwrap_or(Stamp::ZERO);
    Some((stamp, edges))
}

pub fn xform_world_message(stamp: Stamp, poses: &[(String, Transform)]) -> Json {
    let transforms = poses
        .iter()
        .map(|(link, pose)| {
            Json::obj(vec![
                ("header", header(stamp, GLOBAL_FRAME)),
                ("child_frame_id", Json::String(link.clone())),
                ("matrix", Json::Array(pose.to_column_major().iter().copied().map(Json::Number).collect())),
            ])
        })
        .collect();
    Json::obj(vec![("transforms", Json::Array(transforms))])
}

pub fn pose_message(pose: &Transform) -> Json {
    Json::obj(vec![("position", vector_json(pose.translation)), ("orientation", quat_json(pose.rotation))])
}

pub fn parse_pose(message: &Json) -> Option<Transform> {
    Some(Transform::new(parse_vector(message.get("position")?)?, parse_quat(message.get("orientation")?)?))
}

pub fn joint_state_message(state: &JointState) -> Json {
    let names = state.positions.iter().map(|(name, _)| Json::String(name.clone())).collect();
    let positions = state.positions.iter().map(|(_, q)| Json::Number(*q)).collect();
    Json::obj(vec![
        ("header", header(state.stamp, "")),
        ("name", Json::Array(names)),
        ("position", Json::Array(positions)),
        ("velocity", Json::Array(vec![])),
        ("effort", Json::Array(vec![])),
    ])
}

pub fn parse_joint_state(message: &Json) -> Option<JointState> {
    let names = message.get("name")?.as_array()?;
    let positions = message.get("position")?.as_array()?;
    let pairs = names
        .iter()
        .zip(positions)
        .filter_map(|(name, q)| Some((name.as_str()?.to_string(), q.as_f64().filter(|q| q.is_finite())?)))
        .collect();
    Some(JointState { stamp: Stamp::of_message(message).unwrap_or(Stamp::ZERO), positions: pairs })
}

pub fn joint_trajectory_message(targets: &[(String, f64)]) -> Json {
    let names = targets.iter().map(|(name, _)| Json::String(name.clone())).collect();
    let positions = targets.iter().map(|(_, q)| Json::Number(*q)).collect();
    let point = Json::obj(vec![
        ("positions", Json::Array(positions)),
        ("velocities", Json::Array(vec![])),
        ("accelerations", Json::Array(vec![])),
        ("time_from_start", Stamp::ZERO.to_json()),
    ]);
    Json::obj(vec![("joint_names", Json::Array(names)), ("points", Json::Array(vec![point]))])
}

pub fn parse_joint_trajectory(message: &Json) -> Option<Vec<(String, f64)>> {
    let names = message.get("joint_names")?.as_array()?;
    let positions = message.get("points")?.as_array()?.last()?.get("positions")?.as_array()?;
    Some(
        names
            .iter()
            .zip(positions)
            .filter_map(|(name, q)| Some((name.as_str()?.to_string(), q.as_f64().filter(|q| q.is_finite())?)))
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn joint_trajectory_uses_the_last_point() {
        let targets = vec![("a".to_string(), 0.5), ("b".to_string(), -1.0)];
        assert_eq!(parse_joint_trajectory(&parse(&joint_trajectory_message(&targets).to_string()).unwrap()), Some(targets));
        let message = parse(r#"{"joint_names":["a","b"],"points":[{"positions":[1,2]},{"positions":[3,"x"]}]}"#).unwrap();
        assert_eq!(parse_joint_trajectory(&message), Some(vec![("a".to_string(), 3.0)]));
        assert_eq!(parse_joint_trajectory(&parse(r#"{"joint_names":["a"],"points":[]}"#).unwrap()), None);
    }

    fn sample_edges() -> Vec<Edge> {
        vec![
            Edge { parent: "base".into(), child: "a\"&<".into(), transform: Transform::from_xyz_rpy(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.1, 0.2, 0.3)) },
            Edge { parent: "a\"&<".into(), child: "tip".into(), transform: Transform::IDENTITY },
        ]
    }

    #[test]
    fn tf_message_has_the_transform_stamped_shape() {
        let stamp = Stamp { sec: 12.0, nanosec: 345.0 };
        let text = tf_message(stamp, &sample_edges()[1..]).to_string();
        assert_eq!(
            text,
            r#"{"transforms":[{"header":{"stamp":{"sec":12,"nanosec":345},"frame_id":"a\"&<"},"child_frame_id":"tip","transform":{"translation":{"x":0,"y":0,"z":0},"rotation":{"x":0,"y":0,"z":0,"w":1}}}]}"#
        );
    }

    #[test]
    fn tf_round_trips_through_text() {
        let stamp = Stamp { sec: 1700000000.0, nanosec: 999999999.0 };
        let (parsed_stamp, edges) = parse_tf(&parse(&tf_message(stamp, &sample_edges()).to_string()).unwrap()).unwrap();
        assert_eq!(parsed_stamp, stamp);
        assert_eq!(edges.len(), 2);
        assert_eq!(edges[0].child, "a\"&<");
        assert!((edges[0].transform.translation - Vec3::new(1.0, 2.0, 3.0)).norm() < 1e-12);
        assert_eq!(parse_tf(&parse(r#"{"transforms":[]}"#).unwrap()), Some((Stamp::ZERO, vec![])));
    }

    #[test]
    fn xform_world_entries_carry_column_major_matrices() {
        let pose = Transform::from_translation(Vec3::new(4.0, 5.0, 6.0));
        let message = xform_world_message(Stamp::ZERO, &[("root".into(), pose)]);
        let entry = &message.get("transforms").unwrap().as_array().unwrap()[0];
        assert_eq!(entry.get("header").unwrap().get("frame_id").unwrap().as_str(), Some(GLOBAL_FRAME));
        assert_eq!(entry.get("child_frame_id").unwrap().as_str(), Some("root"));
        let matrix: Vec<f64> = entry.get("matrix").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
        assert_eq!(matrix, vec![1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 4.0, 5.0, 6.0, 1.0]);
    }

    #[test]
    fn pose_parses_and_ignores_extra_fields() {
        let pose = parse_pose(&parse(r#"{"seq":3,"position":{"x":1,"y":2,"z":3},"orientation":{"x":0,"y":0,"z":0.7071067811865476,"w":0.7071067811865476}}"#).unwrap()).unwrap();
        assert!((pose.apply(Vec3::UNIT_X) - Vec3::new(1.0, 3.0, 3.0)).norm() < 1e-12);
        assert_eq!(parse_pose(&parse(&pose_message(&pose).to_string()).unwrap()).map(|p| p.translation), Some(pose.translation));
        assert_eq!(parse_pose(&parse(r#"{"position":{"x":1}}"#).unwrap()), None);
    }

    #[test]
    fn joint_state_pairs_names_with_positions_and_keeps_the_stamp() {
        let message = parse(r#"{"header":{"stamp":{"sec":5,"nanosec":7},"frame_id":""},"name":["a","b"],"position":[0.5,-1]}"#).unwrap();
        let state = parse_joint_state(&message).unwrap();
        assert_eq!(state.stamp, Stamp { sec: 5.0, nanosec: 7.0 });
        assert_eq!(state.positions, vec![("a".to_string(), 0.5), ("b".to_string(), -1.0)]);
        assert_eq!(parse_joint_state(&parse(&joint_state_message(&state).to_string()).unwrap()), Some(state));
        let bare = parse_joint_state(&parse(r#"{"name":["a"],"position":[1]}"#).unwrap()).unwrap();
        assert_eq!(bare.stamp, Stamp::ZERO);
    }
}
