mod common;

use common::{robot_urdf, load_robot, next_with_stamp, publish_joint_states, world_matrices, start_runtime, Client};
use urdf_fk::json::Json;
use urdf_fk::kinematics::{link_poses, JointPositions};
use urdf_fk::msgs::parse_tf;
use urdf_fk::urdf::{parse_robot, JointKind};

const MIXED: &str = r#"<robot>
  <link name="tool"/><link name="base"/><link name="slide"/><link name="arm"/><link name="wheel"/>
  <joint name="lift" type="prismatic"><parent link="base"/><child link="slide"/><origin xyz="0 0 0.3" rpy="0 0 1.5707963267948966"/><axis xyz="2 0 0"/><limit lower="0" upper="1"/></joint>
  <joint name="swing" type="revolute"><parent link="slide"/><child link="arm"/><origin xyz="0.2 0 0" rpy="0.3 -0.2 0.1"/><axis xyz="1 1 0"/><limit lower="-2" upper="2"/></joint>
  <joint name="tool_mount" type="fixed"><parent link="arm"/><child link="tool"/><origin xyz="0.4 0 0"/></joint>
  <joint name="spin" type="continuous"><parent link="base"/><child link="wheel"/><origin xyz="0 -0.3 0"/><axis xyz="0 0 3"/></joint>
</robot>"#;

fn subscribed(client: &mut Client) {
    client.subscribe("/tf");
    client.subscribe("/xform_world");
}

fn assert_world_matches_fk(urdf: &str, message: &Json, positions: &JointPositions) {
    let robot = parse_robot(urdf).unwrap();
    let expected = link_poses(&robot, positions);
    let world = world_matrices(message);
    assert_eq!(world.len(), robot.links.len());
    for (name, matrix) in world {
        let id = robot.links.iter().position(|link| link.name == name).unwrap();
        for (actual, wanted) in matrix.iter().zip(expected[id].to_column_major()) {
            assert!((actual - wanted).abs() < 1e-6, "{name}: {matrix:?} vs {:?}", expected[id].to_column_major());
        }
    }
}

fn positions(joints: &[(&str, f64)]) -> JointPositions {
    joints.iter().map(|(name, q)| (name.to_string(), *q)).collect()
}

#[test]
fn moving_joints_match_fk_with_verbatim_stamps() {
    let mut client = Client::connect(start_runtime());
    subscribed(&mut client);
    load_robot(&mut client, MIXED);
    let joints = [("lift", 0.7), ("swing", -1.3), ("spin", 6.2)];
    publish_joint_states(&mut client, 1001.0, &joints);
    let tf = next_with_stamp(&mut client, "/tf", 1001.0);
    let first = &tf.get("transforms").unwrap().as_array().unwrap()[0];
    assert_eq!(first.get("header").unwrap().get("stamp").unwrap().to_string(), r#"{"sec":1001,"nanosec":42}"#);
    let lift = parse_tf(&tf).unwrap().1.into_iter().find(|edge| edge.child == "slide").unwrap();
    assert!((lift.transform.translation.y - 1.4).abs() < 1e-9 && (lift.transform.translation.z - 0.3).abs() < 1e-9);
    assert_world_matches_fk(MIXED, &next_with_stamp(&mut client, "/xform_world", 1001.0), &positions(&joints));
}

#[test]
fn each_message_replaces_the_state_and_unknown_names_are_ignored() {
    let mut client = Client::connect(start_runtime());
    subscribed(&mut client);
    load_robot(&mut client, MIXED);
    publish_joint_states(&mut client, 1.0, &[("lift", 0.5), ("swing", 1.0), ("spin", 2.0)]);
    next_with_stamp(&mut client, "/xform_world", 1.0);
    let partial = [("swing", -0.4), ("ghost", 9.0), ("tool_mount", 3.0)];
    publish_joint_states(&mut client, 2.0, &partial);
    publish_joint_states(&mut client, 2.0, &partial);
    assert_world_matches_fk(MIXED, &next_with_stamp(&mut client, "/xform_world", 2.0), &positions(&[("swing", -0.4)]));
}

#[test]
fn rx200_matches_fk_at_configurations_within_limits() {
    let urdf = robot_urdf();
    let robot = parse_robot(&urdf).unwrap();
    let mut client = Client::connect(start_runtime());
    subscribed(&mut client);
    load_robot(&mut client, &urdf);
    let mut seed: u64 = 0x5eed;
    let mut unit = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    for trial in 0..5 {
        let joints: Vec<(String, f64)> = robot
            .movable_joints()
            .map(|joint| {
                let q = match (joint.kind, joint.limit) {
                    (JointKind::Continuous, _) => (unit() * 2.0 - 1.0) * 2.0 * std::f64::consts::PI,
                    (_, Some(limit)) => limit.lower + unit() * (limit.upper - limit.lower),
                    (_, None) => 0.0,
                };
                (joint.name.clone(), q)
            })
            .collect();
        let named: Vec<(&str, f64)> = joints.iter().map(|(name, q)| (name.as_str(), *q)).collect();
        let sec = 500.0 + trial as f64;
        publish_joint_states(&mut client, sec, &named);
        assert_world_matches_fk(&urdf, &next_with_stamp(&mut client, "/xform_world", sec), &positions(&named));
    }
}
