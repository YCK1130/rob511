use crate::transform::{Quat, Transform};
use crate::urdf::{Joint, JointKind, Robot};
use std::collections::{HashMap, HashSet, VecDeque};

pub type JointPositions = HashMap<String, f64>;

#[derive(Debug, Clone, PartialEq)]
pub struct Edge {
    pub parent: String,
    pub child: String,
    pub transform: Transform,
}

pub fn joint_motion(joint: &Joint, q: f64) -> Transform {
    match joint.kind {
        JointKind::Revolute | JointKind::Continuous => match joint.axis.normalized() {
            Some(unit_axis) => Transform::from_rotation(Quat::from_axis_angle(unit_axis, q)),
            None => Transform::IDENTITY,
        },
        JointKind::Prismatic => Transform::from_translation(joint.axis * q),
        JointKind::Fixed => Transform::IDENTITY,
    }
}

pub fn joint_transform(joint: &Joint, q: f64) -> Transform {
    joint.origin.compose(&joint_motion(joint, q))
}

pub fn position_of(joint: &Joint, positions: &JointPositions) -> f64 {
    if joint.kind.is_movable() {
        positions.get(&joint.name).copied().unwrap_or(0.0)
    } else {
        0.0
    }
}

pub fn joint_edges(robot: &Robot, positions: &JointPositions) -> Vec<Edge> {
    robot
        .joints
        .iter()
        .map(|joint| Edge {
            parent: robot.link_name(joint.parent).to_string(),
            child: robot.link_name(joint.child).to_string(),
            transform: joint_transform(joint, position_of(joint, positions)),
        })
        .collect()
}

pub fn link_poses(robot: &Robot, positions: &JointPositions) -> Vec<Transform> {
    let mut poses = vec![Transform::IDENTITY; robot.links.len()];
    for joint in &robot.joints {
        poses[joint.child] = poses[joint.parent].compose(&joint_transform(joint, position_of(joint, positions)));
    }
    poses
}

pub fn edge_tree_root(edges: &[Edge]) -> Option<&str> {
    let children: HashSet<&str> = edges.iter().map(|edge| edge.child.as_str()).collect();
    let roots: HashSet<&str> = edges.iter().map(|edge| edge.parent.as_str()).filter(|parent| !children.contains(parent)).collect();
    match roots.len() {
        1 => roots.into_iter().next(),
        _ => None,
    }
}

pub fn edge_tree_poses(edges: &[Edge]) -> Option<Vec<(String, Transform)>> {
    let root = edge_tree_root(edges)?;
    let mut children_of: HashMap<&str, Vec<&Edge>> = HashMap::new();
    for edge in edges {
        children_of.entry(edge.parent.as_str()).or_default().push(edge);
    }
    let mut poses = vec![(root.to_string(), Transform::IDENTITY)];
    let mut visited = HashSet::from([root]);
    let mut queue = VecDeque::from([(root, Transform::IDENTITY)]);
    while let Some((link, pose)) = queue.pop_front() {
        for edge in children_of.get(link).into_iter().flatten() {
            if visited.insert(edge.child.as_str()) {
                let child_pose = pose.compose(&edge.transform);
                poses.push((edge.child.clone(), child_pose));
                queue.push_back((edge.child.as_str(), child_pose));
            }
        }
    }
    Some(poses)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transform::Vec3;
    use crate::urdf::parse_robot;
    use std::f64::consts::{FRAC_PI_2, PI};

    const TOLERANCE: f64 = 1e-9;

    fn robot(body: &str) -> Robot {
        parse_robot(&format!("<robot>{}</robot>", body)).unwrap()
    }

    fn single_joint(joint_type: &str, origin: &str, axis: &str) -> Robot {
        robot(&format!(
            r#"<link name="a"/><link name="b"/>
               <joint name="j" type="{joint_type}"><parent link="a"/><child link="b"/>
                 <origin {origin}/><axis xyz="{axis}"/><limit lower="-10" upper="10"/></joint>"#
        ))
    }

    fn at(name: &str, q: f64) -> JointPositions {
        JointPositions::from([(name.to_string(), q)])
    }

    fn pose_of<'a>(robot: &Robot, poses: &'a [Transform], name: &str) -> &'a Transform {
        &poses[robot.links.iter().position(|link| link.name == name).unwrap()]
    }

    fn assert_close(actual: Vec3, expected: Vec3) {
        assert!((actual - expected).norm() < TOLERANCE, "{actual:?} != {expected:?}");
    }

    #[test]
    fn translated_link_and_single_axis_rpy() {
        let shifted = single_joint("fixed", r#"xyz="1 2 3""#, "1 0 0");
        assert_close(link_poses(&shifted, &JointPositions::new())[1].translation, Vec3::new(1.0, 2.0, 3.0));
        for (rpy, probe, expected) in [
            ("1.5707963267948966 0 0", Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)),
            ("0 1.5707963267948966 0", Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)),
            ("0 0 1.5707963267948966", Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)),
        ] {
            let rotated = single_joint("fixed", &format!(r#"rpy="{rpy}""#), "1 0 0");
            assert_close(link_poses(&rotated, &JointPositions::new())[1].apply(probe), expected);
        }
    }

    #[test]
    fn two_link_planar_arm_matches_paper() {
        let arm = robot(
            r#"<link name="base"/><link name="l1"/><link name="l2"/><link name="tool"/>
               <joint name="q1" type="revolute"><parent link="base"/><child link="l1"/><axis xyz="0 0 1"/><limit/></joint>
               <joint name="q2" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit/></joint>
               <joint name="t" type="fixed"><parent link="l2"/><child link="tool"/><origin xyz="0.5 0 0"/></joint>"#,
        );
        for (q1, q2) in [(0.0, 0.0), (FRAC_PI_2, 0.0), (0.3, -1.1), (-2.0, 2.5)] {
            let positions = JointPositions::from([("q1".to_string(), q1), ("q2".to_string(), q2)]);
            let poses = link_poses(&arm, &positions);
            let expected = Vec3::new(q1.cos() + 0.5 * (q1 + q2).cos(), q1.sin() + 0.5 * (q1 + q2).sin(), 0.0);
            assert_close(pose_of(&arm, &poses, "tool").translation, expected);
        }
    }

    #[test]
    fn revolute_axis_is_normalized() {
        let doubled = single_joint("revolute", "", "0 0 2");
        assert_close(joint_transform(&doubled.joints[0], FRAC_PI_2).rotation.rotate(Vec3::UNIT_X), Vec3::new(0.0, 1.0, 0.0));
        let diagonal = single_joint("revolute", "", "1 1 0");
        assert_close(joint_transform(&diagonal.joints[0], PI).rotation.rotate(Vec3::UNIT_X), Vec3::new(0.0, 1.0, 0.0));
        assert!((joint_transform(&diagonal.joints[0], 0.7).rotation.norm() - 1.0).abs() < TOLERANCE);
    }

    #[test]
    fn prismatic_axis_is_raw_and_moves_after_the_origin() {
        let slider = single_joint("prismatic", r#"xyz="1 0 0" rpy="0 0 1.5707963267948966""#, "2 0 0");
        let transform = joint_transform(&slider.joints[0], 0.7);
        assert_close(transform.translation, Vec3::new(1.0, 1.4, 0.0));
    }

    #[test]
    fn revolute_pivots_about_its_origin() {
        let elbow = single_joint("revolute", r#"xyz="1 0 0""#, "0 0 1");
        let transform = joint_transform(&elbow.joints[0], FRAC_PI_2);
        assert_close(transform.translation, Vec3::new(1.0, 0.0, 0.0));
        assert_close(transform.apply(Vec3::UNIT_X), Vec3::new(1.0, 1.0, 0.0));
    }

    #[test]
    fn continuous_is_not_wrapped_and_unnamed_or_fixed_joints_sit_at_zero() {
        let wheel = single_joint("continuous", "", "0 0 1");
        let wrapped = joint_transform(&wheel.joints[0], 5.5 - 2.0 * PI);
        let raw = link_poses(&wheel, &at("j", 5.5))[1];
        assert_close(raw.rotation.rotate(Vec3::UNIT_X), wrapped.rotation.rotate(Vec3::UNIT_X));
        assert_eq!(link_poses(&wheel, &at("other", 1.0))[1], Transform::IDENTITY);
        let fixed = single_joint("fixed", "", "0 0 1");
        assert_eq!(link_poses(&fixed, &at("j", 1.0))[1], Transform::IDENTITY);
    }

    #[test]
    fn edge_tree_matches_robot_fk_on_a_branching_tree() {
        let tree = robot(
            r#"<link name="arm_r"/><link name="torso"/><link name="arm_l"/><link name="base"/><link name="hand"/>
               <joint name="lift" type="prismatic"><parent link="base"/><child link="torso"/><origin xyz="0 0 0.5"/><axis xyz="0 0 1"/><limit/></joint>
               <joint name="left" type="revolute"><parent link="torso"/><child link="arm_l"/><origin xyz="0 0.2 0" rpy="0.3 0 0"/><axis xyz="1 0 0"/><limit/></joint>
               <joint name="right" type="continuous"><parent link="torso"/><child link="arm_r"/><origin xyz="0 -0.2 0" rpy="0 0.4 0.1"/><axis xyz="0 1 1"/></joint>
               <joint name="wrist" type="fixed"><parent link="arm_l"/><child link="hand"/><origin xyz="0.3 0 0" rpy="0 0 1"/></joint>"#,
        );
        let positions = JointPositions::from([("lift".to_string(), 0.25), ("left".to_string(), -0.8), ("right".to_string(), 2.2)]);
        let robot_poses = link_poses(&tree, &positions);
        let edges = joint_edges(&tree, &positions);
        assert_eq!(edge_tree_root(&edges), Some("base"));
        let tree_poses = edge_tree_poses(&edges).unwrap();
        assert_eq!(tree_poses.len(), tree.links.len());
        assert_eq!(tree_poses[0].0, "base");
        for (name, pose) in &tree_poses {
            let expected = pose_of(&tree, &robot_poses, name);
            assert_close(pose.translation, expected.translation);
            assert_close(pose.rotation.rotate(Vec3::new(0.3, -0.5, 0.9)), expected.rotation.rotate(Vec3::new(0.3, -0.5, 0.9)));
        }
    }

    #[test]
    fn malformed_edge_sets_do_not_hang() {
        let edge = |parent: &str, child: &str| Edge { parent: parent.into(), child: child.into(), transform: Transform::IDENTITY };
        assert_eq!(edge_tree_poses(&[]), None);
        assert_eq!(edge_tree_poses(&[edge("a", "b"), edge("b", "a")]), None);
        assert_eq!(edge_tree_poses(&[edge("a", "b"), edge("c", "d")]), None);
        let with_cycle = edge_tree_poses(&[edge("r", "a"), edge("a", "b"), edge("b", "a")]).unwrap();
        assert_eq!(with_cycle.len(), 3);
    }
}
