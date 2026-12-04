mod common;

use common::{load_robot, next_published, next_with_stamp, publish_joint_states, start_runtime, world_matrices, Client};
use std::time::{Duration, Instant};
use urdf_fk::msgs::pose_message;
use urdf_fk::transform::{Quat, Transform, Vec3};

const ARM: &str = r#"<robot><link name="base"/><link name="tip"/>
  <joint name="spin" type="continuous"><parent link="base"/><child link="tip"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint></robot>"#;

#[test]
fn tf_and_xform_world_keep_coming_with_nothing_changing() {
    let mut client = Client::connect(start_runtime());
    client.subscribe("/tf");
    client.subscribe("/xform_world");
    load_robot(&mut client, ARM);
    client.inbox.clear();
    client.listen(Duration::from_secs(2));
    let tf = client.take("/tf");
    assert!(tf.len() >= 10, "{} /tf in 2 s", tf.len());
    assert!(tf.iter().all(|message| message.get("transforms").unwrap().as_array().unwrap().len() == 1));
    let mut watcher = Client::connect(client.peer_addr());
    watcher.subscribe("/xform_world");
    watcher.listen(Duration::from_secs(2));
    let world = watcher.take("/xform_world");
    assert!(world.len() >= 10, "{} /xform_world in 2 s", world.len());
}

#[test]
fn late_subscribers_get_a_complete_message_within_one_period() {
    let addr = start_runtime();
    let mut loader = Client::connect(addr);
    load_robot(&mut loader, ARM);
    std::thread::sleep(Duration::from_millis(300));
    for topic in ["/tf", "/xform_world"] {
        let mut late = Client::connect(addr);
        late.subscribe(topic);
        let started = Instant::now();
        let message = next_published(&mut late, topic);
        assert!(started.elapsed() < Duration::from_millis(250), "{topic} took {:?}", started.elapsed());
        let expected = if topic == "/tf" { 1 } else { 2 };
        assert_eq!(message.get("transforms").unwrap().as_array().unwrap().len(), expected);
    }
}

#[test]
fn global_pose_is_composed_into_every_link() {
    let mut client = Client::connect(start_runtime());
    client.subscribe("/xform_world");
    load_robot(&mut client, ARM);
    publish_joint_states(&mut client, 77.0, &[("spin", 0.5)]);
    next_with_stamp(&mut client, "/xform_world", 77.0);
    let global = Transform::new(Vec3::new(3.0, -1.0, 0.5), Quat::from_rpy(0.1, 0.2, 0.9));
    client.advertise("/global_pose");
    client.publish("/global_pose", pose_message(&global));
    client.listen(Duration::from_millis(300));
    client.inbox.clear();
    let world = world_matrices(&next_published(&mut client, "/xform_world"));
    let tip_local = Transform::new(Vec3::new(1.0, 0.0, 0.0), Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), 0.5));
    for (name, expected) in [("base", global), ("tip", global.compose(&tip_local))] {
        let actual = &world.iter().find(|(link, _)| link == name).unwrap().1;
        for (a, e) in actual.iter().zip(expected.to_column_major()) {
            assert!((a - e).abs() < 1e-6, "{name}");
        }
    }
}
