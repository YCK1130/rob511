use crate::json::Json;
use crate::kinematics::{edge_tree_poses, Edge};
use crate::msgs::{parse_pose, parse_tf, xform_world_message, Stamp};
use crate::transform::Transform;

pub struct WorldState {
    latest_tf: Option<(Stamp, Vec<Edge>)>,
    global_pose: Transform,
}

impl Default for WorldState {
    fn default() -> Self {
        WorldState { latest_tf: None, global_pose: Transform::IDENTITY }
    }
}

impl WorldState {
    pub fn apply_tf(&mut self, message: &Json) {
        if let Some(tf) = parse_tf(message) {
            self.latest_tf = Some(tf);
        }
    }

    pub fn apply_global_pose(&mut self, message: &Json) {
        if let Some(pose) = parse_pose(message) {
            self.global_pose = pose;
        }
    }

    pub fn xform_world_message(&self) -> Option<Json> {
        let (stamp, edges) = self.latest_tf.as_ref()?;
        let world_poses: Vec<(String, Transform)> =
            edge_tree_poses(edges)?.into_iter().map(|(link, pose)| (link, self.global_pose.compose(&pose))).collect();
        Some(xform_world_message(*stamp, &world_poses))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::kinematics::Edge;
    use crate::msgs::{pose_message, tf_message};
    use crate::transform::{Quat, Vec3};
    use std::f64::consts::FRAC_PI_2;

    fn edge(parent: &str, child: &str, x: f64) -> Edge {
        Edge { parent: parent.into(), child: child.into(), transform: Transform::from_translation(Vec3::new(x, 0.0, 0.0)) }
    }

    fn translations(state: &WorldState) -> Vec<(String, [f64; 3])> {
        let message = state.xform_world_message().unwrap();
        message
            .get("transforms")
            .unwrap()
            .as_array()
            .unwrap()
            .iter()
            .map(|entry| {
                let matrix = entry.get("matrix").unwrap().as_array().unwrap();
                let at = |index: usize| matrix[index].as_f64().unwrap();
                (entry.get("child_frame_id").unwrap().as_str().unwrap().to_string(), [at(12), at(13), at(14)])
            })
            .collect()
    }

    #[test]
    fn nothing_to_publish_before_any_tf() {
        assert_eq!(WorldState::default().xform_world_message(), None);
    }

    #[test]
    fn every_link_including_the_root_is_published() {
        let mut state = WorldState::default();
        state.apply_tf(&tf_message(Stamp { sec: 3.0, nanosec: 4.0 }, &[edge("mid", "tip", 2.0), edge("base", "mid", 1.0)]));
        assert_eq!(translations(&state), [("base".to_string(), [0.0, 0.0, 0.0]), ("mid".to_string(), [1.0, 0.0, 0.0]), ("tip".to_string(), [3.0, 0.0, 0.0])]);
        let message = state.xform_world_message().unwrap();
        let first = &message.get("transforms").unwrap().as_array().unwrap()[0];
        assert_eq!(first.get("header").unwrap().to_string(), r#"{"stamp":{"sec":3,"nanosec":4},"frame_id":"global_frame"}"#);
    }

    #[test]
    fn global_pose_moves_every_link() {
        let mut state = WorldState::default();
        state.apply_tf(&tf_message(Stamp::ZERO, &[edge("base", "tip", 1.0)]));
        state.apply_global_pose(&pose_message(&Transform::new(Vec3::new(5.0, 0.0, 1.0), Quat::from_rpy(0.0, 0.0, FRAC_PI_2))));
        let moved = translations(&state);
        assert_eq!(moved[0].1, [5.0, 0.0, 1.0]);
        assert!((moved[1].1[0] - 5.0).abs() < 1e-12 && (moved[1].1[1] - 1.0).abs() < 1e-12);
        state.apply_global_pose(&parse(r#"{"position":"bad"}"#).unwrap());
        assert_eq!(translations(&state)[0].1, [5.0, 0.0, 1.0]);
    }

    #[test]
    fn only_the_latest_tf_counts() {
        let mut state = WorldState::default();
        state.apply_tf(&tf_message(Stamp::ZERO, &[edge("old_base", "old_tip", 1.0)]));
        state.apply_tf(&tf_message(Stamp::ZERO, &[edge("base", "tip", 1.0)]));
        let names: Vec<String> = translations(&state).into_iter().map(|(name, _)| name).collect();
        assert_eq!(names, ["base", "tip"]);
    }
}
