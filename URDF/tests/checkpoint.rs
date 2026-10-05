mod common;

use common::{args, fetch_urdf, load_robot, next_published, set_description, start_runtime, succeeded, values, wait_for_status, Client};
use std::f64::consts::FRAC_PI_2;
use std::time::Duration;
use urdf_fk::json::Json;
use urdf_fk::kinematics::Edge;
use urdf_fk::msgs::parse_tf;
use urdf_fk::transform::{Quat, Transform, Vec3};

const TWO_LINK_ARM: &str = r#"<?xml version="1.0"?>
<robot name="two_link_arm" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <link name="base_link"/>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/><child link="upper_arm"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1"/>
  </joint>
  <link name="upper_arm"><visual><geometry><cylinder radius="0.05" length="0.5"/></geometry></visual></link>
  <joint name="elbow_mount" type="fixed">
    <parent link="upper_arm"/><child link="forearm"/>
    <origin xyz="0.5 0 0" rpy="0 1.5707963267948966 0"/>
  </joint>
  <link name="forearm"/>
</robot>"#;

const OTHER_ROBOT: &str = r#"<robot><link name="chassis"/><link name="mast"/>
  <joint name="mast_mount" type="fixed"><parent link="chassis"/><child link="mast"/><origin xyz="0 0 2"/></joint></robot>"#;

fn tf_edges(client: &mut Client) -> Vec<Edge> {
    parse_tf(&next_published(client, "/tf")).expect("valid /tf").1
}

fn xform_world(client: &mut Client) -> Vec<(String, Vec<f64>)> {
    next_published(client, "/xform_world")
        .get("transforms")
        .and_then(Json::as_array)
        .expect("transforms")
        .iter()
        .map(|entry| {
            assert_eq!(entry.get("header").unwrap().get("frame_id").unwrap().as_str(), Some("global_frame"));
            let matrix = entry.get("matrix").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
            (entry.get("child_frame_id").unwrap().as_str().unwrap().to_string(), matrix)
        })
        .collect()
}

fn link_names(entries: &[(String, Vec<f64>)]) -> Vec<&str> {
    let mut names: Vec<&str> = entries.iter().map(|(name, _)| name.as_str()).collect();
    names.sort();
    names
}

fn assert_close(actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (a, e) in actual.iter().zip(expected) {
        assert!((a - e).abs() < 1e-6, "{actual:?} != {expected:?}");
    }
}

fn subscribed_client(addr: std::net::SocketAddr) -> Client {
    let mut client = Client::connect(addr);
    client.subscribe("/tf");
    client.subscribe("/xform_world");
    client
}

#[test]
fn param_server_versions_are_per_name_and_invalid_names_rejected() {
    let mut client = Client::connect(start_runtime());
    let first = values(&client.call("/param_server/set_param", args(r#"{"name":"alpha","value":{"k":[1,2]}}"#))).clone();
    let second = values(&client.call("/param_server/set_param", args(r#"{"name":"alpha","value":"x"}"#))).clone();
    let first_version = first.get("version").and_then(Json::as_f64).unwrap();
    assert_eq!(second.get("version").and_then(Json::as_f64), Some(first_version + 1.0));
    assert_eq!(values(&client.call("/param_server/set_param", args(r#"{"name":"beta","value":1}"#))).get("version").and_then(Json::as_f64), Some(1.0));
    let got = client.call("/param_server/get_param", args(r#"{"name":"alpha"}"#));
    assert!(succeeded(&got));
    assert_eq!(values(&got).get("value").and_then(Json::as_str), Some("x"));
    let missing = client.call("/param_server/get_param", args(r#"{"name":"never"}"#));
    assert!(!succeeded(&missing));
    assert_eq!(values(&missing).to_string(), r#"{"value":null,"version":0}"#);
    let bad = client.call("/param_server/set_param", args(r#"{"name":7,"value":1}"#));
    assert!(!succeeded(&bad) && !bad.get("status").and_then(Json::as_str).unwrap().is_empty());
}

#[test]
fn nothing_is_published_before_a_robot_loads() {
    let mut client = subscribed_client(start_runtime());
    client.listen(Duration::from_millis(400));
    assert!(client.take_topics().is_empty());
}

#[test]
fn zero_configuration_fk_on_tf_and_xform_world() {
    let mut client = subscribed_client(start_runtime());
    let status = load_robot(&mut client, TWO_LINK_ARM);
    assert_eq!(status.get("accepted"), Some(&Json::Bool(true)));
    assert_eq!(status.get("root_link").and_then(Json::as_str), Some("base_link"));
    assert_eq!(status.get("loaded_version"), status.get("version"));
    assert_eq!(status.get("error").and_then(Json::as_str), Some(""));

    let edges = tf_edges(&mut client);
    let mut pairs: Vec<(&str, &str)> = edges.iter().map(|edge| (edge.parent.as_str(), edge.child.as_str())).collect();
    pairs.sort();
    assert_eq!(pairs, [("base_link", "upper_arm"), ("upper_arm", "forearm")]);
    let elbow = edges.iter().find(|edge| edge.child == "forearm").unwrap();
    assert_close(&elbow.transform.to_column_major(), &Transform::new(Vec3::new(0.5, 0.0, 0.0), Quat::from_rpy(0.0, FRAC_PI_2, 0.0)).to_column_major());

    let world = xform_world(&mut client);
    assert_eq!(link_names(&world), ["base_link", "forearm", "upper_arm"]);
    let pose = |name: &str| world.iter().find(|(link, _)| link == name).unwrap().1.clone();
    assert_close(&pose("base_link"), &Transform::IDENTITY.to_column_major());
    assert_close(&pose("forearm"), &Transform::new(Vec3::new(0.5, 0.0, 0.1), Quat::from_rpy(0.0, FRAC_PI_2, 0.0)).to_column_major());
}

#[test]
fn rejected_description_keeps_the_previous_robot() {
    let mut client = subscribed_client(start_runtime());
    let accepted = load_robot(&mut client, TWO_LINK_ARM);
    for bad in [Json::String("<robot><link/></robot>".into()), Json::String("not xml".into()), Json::Number(3.0)] {
        let version = set_description(&mut client, bad);
        let status = wait_for_status(&mut client, version);
        assert_eq!(status.get("accepted"), Some(&Json::Bool(false)));
        assert!(!status.get("error").and_then(Json::as_str).unwrap().is_empty());
        assert_eq!(status.get("loaded_version"), accepted.get("version"));
        assert_eq!(status.get("root_link").and_then(Json::as_str), Some("base_link"));
    }
    client.inbox.clear();
    assert_eq!(tf_edges(&mut client).len(), 2);
}

#[test]
fn accepted_reload_replaces_the_robot_before_the_status_appears() {
    let mut client = subscribed_client(start_runtime());
    load_robot(&mut client, TWO_LINK_ARM);
    let status = load_robot(&mut client, OTHER_ROBOT);
    assert_eq!(status.get("root_link").and_then(Json::as_str), Some("chassis"));
    client.inbox.clear();
    client.listen(Duration::from_millis(300));
    let tfs = client.take("/tf");
    assert!(!tfs.is_empty());
    for tf in tfs {
        let edges = parse_tf(&tf).unwrap().1;
        assert_eq!(edges.len(), 1);
        assert_eq!(edges[0].child, "mast");
    }
    client.listen(Duration::from_millis(300));
    assert_eq!(link_names(&xform_world(&mut client)), ["chassis", "mast"]);
}

#[test]
fn fetch_loads_unmodified() {
    let mut client = subscribed_client(start_runtime());
    let status = load_robot(&mut client, &fetch_urdf());
    assert_eq!(status.get("accepted"), Some(&Json::Bool(true)), "{status}");
    assert_eq!(tf_edges(&mut client).len(), 25);
    assert_eq!(xform_world(&mut client).len(), 26);
}

#[test]
fn description_near_one_mebibyte_loads() {
    let mut body = String::from(r#"<robot name="big"><link name="l0"/>"#);
    for index in 1..=400 {
        body.push_str(&format!(
            r#"<link name="l{index}"><visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual></link><joint name="j{index}" type="continuous"><parent link="l{prev}"/><child link="l{index}"/><origin xyz="0.01 0 0" rpy="0 0 0.001"/><axis xyz="0 0 1"/></joint>"#,
            prev = index - 1
        ));
    }
    let padding = 1_000_000 - body.len() - 200;
    body.push_str(&format!("<gazebo><![CDATA[{}]]></gazebo></robot>", "<x/>&amp;".repeat(padding / 9)));
    assert!(body.len() > 990_000);

    let mut client = subscribed_client(start_runtime());
    let status = load_robot(&mut client, &body);
    assert_eq!(status.get("accepted"), Some(&Json::Bool(true)), "{status}");
    assert_eq!(tf_edges(&mut client).len(), 400);
    let world = xform_world(&mut client);
    let tip = &world.iter().find(|(name, _)| name == "l400").unwrap().1;
    let expected = (0..400).fold(Transform::IDENTITY, |pose, _| pose.compose(&Transform::from_xyz_rpy(Vec3::new(0.01, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.001))));
    assert_close(tip, &expected.to_column_major());
}
