use crate::kinematics::joint_motion;
use crate::transform::{Transform, Vec3};
use crate::urdf::{Joint, JointKind, LinkId, Robot};

#[derive(Debug, Clone, PartialEq)]
pub struct Chain {
    pub endeffector: String,
    joints: Vec<Joint>,
    movable: Vec<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ChainPose {
    pub end: Transform,
    pub joint_frames: Vec<Transform>,
}

impl Chain {
    pub fn to_link(robot: &Robot, endeffector: LinkId) -> Chain {
        let mut parent_joint: Vec<Option<usize>> = vec![None; robot.links.len()];
        for (index, joint) in robot.joints.iter().enumerate() {
            parent_joint[joint.child] = Some(index);
        }
        let mut joints = Vec::new();
        let mut link = endeffector;
        while let Some(index) = parent_joint[link] {
            joints.push(robot.joints[index].clone());
            link = robot.joints[index].parent;
        }
        joints.reverse();
        let movable = (0..joints.len()).filter(|&index| joints[index].kind.is_movable()).collect();
        Chain { endeffector: robot.link_name(endeffector).to_string(), joints, movable }
    }

    pub fn movable_joints(&self) -> impl Iterator<Item = &Joint> {
        self.movable.iter().map(|&index| &self.joints[index])
    }

    pub fn joint_names(&self) -> Vec<String> {
        self.movable_joints().map(|joint| joint.name.clone()).collect()
    }

    pub fn dof(&self) -> usize {
        self.movable.len()
    }

    pub fn pose(&self, q: &[f64]) -> ChainPose {
        let mut end = Transform::IDENTITY;
        let mut joint_frames = Vec::with_capacity(self.movable.len());
        let mut next = q.iter();
        for joint in &self.joints {
            let frame = end.compose(&joint.origin);
            end = if joint.kind.is_movable() {
                joint_frames.push(frame);
                frame.compose(&joint_motion(joint, *next.next().unwrap_or(&0.0)))
            } else {
                frame
            };
        }
        ChainPose { end, joint_frames }
    }

    pub fn jacobian(&self, q: &[f64]) -> Vec<[f64; 6]> {
        let pose = self.pose(q);
        self.movable_joints().zip(&pose.joint_frames).map(|(joint, frame)| jacobian_column(joint, frame, pose.end.translation)).collect()
    }

    pub fn clamp(&self, q: &mut [f64]) {
        for (joint, value) in self.movable_joints().zip(q.iter_mut()) {
            if let Some(limit) = joint.limit {
                *value = value.max(limit.lower).min(limit.upper);
            }
        }
    }
}

fn jacobian_column(joint: &Joint, frame: &Transform, end_point: Vec3) -> [f64; 6] {
    match joint.kind {
        JointKind::Prismatic => {
            let direction = frame.rotation.rotate(joint.axis);
            [direction.x, direction.y, direction.z, 0.0, 0.0, 0.0]
        }
        _ => {
            let axis = frame.rotation.rotate(joint.axis.normalized().unwrap_or(Vec3::ZERO));
            let linear = axis.cross(end_point - frame.translation);
            [linear.x, linear.y, linear.z, axis.x, axis.y, axis.z]
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::{link_poses, JointPositions};
    use crate::urdf::parse_robot;
    use std::f64::consts::FRAC_PI_2;

    const TWO_LINK: &str = r#"<robot name="two_link">
      <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
      <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
      <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
      <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/><origin xyz="1 0 0"/></joint></robot>"#;

    const BRANCHED: &str = r#"<robot>
      <link name="base"/><link name="slide"/><link name="arm"/><link name="tool"/><link name="other"/>
      <joint name="lift" type="prismatic"><parent link="base"/><child link="slide"/><origin xyz="0 0 0.3" rpy="0 0 1.5707963267948966"/><axis xyz="2 0 0"/><limit lower="0" upper="1"/></joint>
      <joint name="side" type="revolute"><parent link="base"/><child link="other"/><axis xyz="0 1 0"/><limit lower="-1" upper="1"/></joint>
      <joint name="swing" type="continuous"><parent link="slide"/><child link="arm"/><origin xyz="0.2 0 0" rpy="0.3 -0.2 0.1"/><axis xyz="1 1 0"/></joint>
      <joint name="mount" type="fixed"><parent link="arm"/><child link="tool"/><origin xyz="0.4 0.1 0"/></joint></robot>"#;

    fn chain(text: &str, link: &str) -> (Robot, Chain) {
        let robot = parse_robot(text).unwrap();
        let id = robot.links.iter().position(|candidate| candidate.name == link).unwrap();
        let chain = Chain::to_link(&robot, id);
        (robot, chain)
    }

    #[test]
    fn worked_two_link_example() {
        let (_, chain) = chain(TWO_LINK, "tip");
        assert_eq!(chain.joint_names(), ["shoulder", "elbow"]);
        let rows = chain.jacobian(&[0.0, FRAC_PI_2]);
        for (row, expected) in rows.iter().zip([[-1.0, 1.0, 0.0, 0.0, 0.0, 1.0], [-1.0, 0.0, 0.0, 0.0, 0.0, 1.0]]) {
            for (a, e) in row.iter().zip(expected) {
                assert!((a - e).abs() < 1e-12, "{rows:?}");
            }
        }
    }

    #[test]
    fn branches_are_excluded_and_the_end_matches_robot_fk() {
        let (robot, chain) = chain(BRANCHED, "tool");
        assert_eq!(chain.joint_names(), ["lift", "swing"]);
        let q = [0.4, -0.9];
        let positions = JointPositions::from([("lift".to_string(), 0.4), ("swing".to_string(), -0.9), ("side".to_string(), 0.5)]);
        let expected = link_poses(&robot, &positions)[robot.links.iter().position(|link| link.name == "tool").unwrap()];
        assert!((chain.pose(&q).end.translation - expected.translation).norm() < 1e-12);
    }

    #[test]
    fn columns_match_finite_differences() {
        let (_, chain) = chain(BRANCHED, "tool");
        let q = [0.4, -0.9];
        let rows = chain.jacobian(&q);
        let h = 1e-7;
        for joint in 0..2 {
            let mut moved = q;
            moved[joint] += h;
            let delta = (chain.pose(&moved).end.translation - chain.pose(&q).end.translation) * (1.0 / h);
            assert!((delta - Vec3::new(rows[joint][0], rows[joint][1], rows[joint][2])).norm() < 1e-5, "{joint}");
        }
        assert!((Vec3::new(rows[0][0], rows[0][1], rows[0][2]).norm() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn clamping_respects_only_bounded_joints() {
        let (_, chain) = chain(BRANCHED, "tool");
        let mut q = [3.0, 40.0];
        chain.clamp(&mut q);
        assert_eq!(q, [1.0, 40.0]);
    }
}
