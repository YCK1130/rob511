mod common;

use common::fake_websocket::{field, FakeWebSocketServer};
use common::{args, load_robot, robot_urdf, start_runtime, succeeded, values, wait_for_services, world_matrices, Client};
use std::f64::consts::FRAC_PI_2;
use std::net::SocketAddr;
use std::thread;
use std::time::{Duration, Instant};
use urdf_fk::base64;
use urdf_fk::json::Json;
use urdf_fk::nodes::mbot_bridge_client_node;

const SERVICES: [&str; 4] = ["/mbot/get_map", "/mbot/plan_path", "/mbot/send_path", "/mbot/stop"];

fn fake_mbot(pose: &'static str) -> FakeWebSocketServer {
    let mut cells = vec![-60i8 as u8; 400];
    for row in 0..12 {
        cells[row * 20 + 10] = 100;
    }
    let map = format!(
        r#"{{"utime":7,"origin_x":-1,"origin_y":-1,"meters_per_cell":0.1,"width":20,"height":20,"num_cells":400,"cells":"{}"}}"#,
        base64::encode(&cells)
    );
    FakeWebSocketServer::start(move |message| match (field(message, "type"), field(message, "channel")) {
        (Some("request"), Some("SLAM_POSE")) => vec![args(&format!(r#"{{"type":"response","channel":"SLAM_POSE","dtype":"pose2D_t","data":{pose}}}"#))],
        (Some("request"), Some("SLAM_MAP")) => vec![args(&format!(r#"{{"type":"response","channel":"SLAM_MAP","dtype":"occupancy_grid_t","data":{map}}}"#))],
        (Some("request"), Some(channel)) => vec![args(&format!(r#"{{"type":"error","data":"No data on channel: {channel}"}}"#))],
        _ => vec![],
    })
}

fn start_navigation() -> (SocketAddr, Client) {
    let addr = start_runtime();
    thread::spawn(move || mbot_bridge_client_node::run(&addr.to_string()));
    wait_for_services(addr, &SERVICES);
    let mut client = Client::connect(addr);
    client.subscribe("/xform_world");
    client.subscribe("/mbot/status");
    (addr, client)
}

fn connect_to(client: &mut Client, bridge: &FakeWebSocketServer) {
    let set = client.call("/param_server/set_param", Json::obj(vec![("name", Json::String("external_robot".into())), ("value", bridge.endpoint())]));
    assert!(succeeded(&set), "{set}");
}

fn wait_for_status(client: &mut Client, connected: bool) -> Json {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        client.listen(Duration::from_millis(100));
        if let Some(status) = client.take("/mbot/status").into_iter().rev().find(|status| status.get("connected") == Some(&Json::Bool(connected))) {
            return status;
        }
        assert!(Instant::now() < deadline, "/mbot/status never reported connected={connected}");
    }
}

fn base_translation(client: &mut Client) -> Vec<f64> {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        client.listen(Duration::from_millis(100));
        for message in client.take("/xform_world").into_iter().rev() {
            if let Some((_, matrix)) = world_matrices(&message).into_iter().find(|(link, _)| link == "base_footprint") {
                if matrix[12] != 0.0 {
                    return matrix;
                }
            }
        }
        assert!(Instant::now() < deadline, "/xform_world never moved base_footprint");
    }
}

#[test]
fn the_slam_pose_places_the_robot_in_the_map_frame() {
    let bridge = fake_mbot(r#"{"utime":1,"x":-0.55,"y":0.25,"theta":1.5707963267948966}"#);
    let (_, mut client) = start_navigation();
    let status = load_robot(&mut client, &robot_urdf());
    assert_eq!(status.get("accepted"), Some(&Json::Bool(true)), "{status}");
    connect_to(&mut client, &bridge);

    let matrix = base_translation(&mut client);
    assert!((matrix[12] + 0.55).abs() < 1e-9 && (matrix[13] - 0.25).abs() < 1e-9 && matrix[14].abs() < 1e-9, "{matrix:?}");
    assert!(matrix[0].abs() < 1e-9 && (matrix[1] - FRAC_PI_2.sin()).abs() < 1e-9, "base_footprint should face +y: {matrix:?}");
    let status = wait_for_status(&mut client, true);
    assert_eq!(status.get("pose").unwrap().get("x").unwrap().as_f64(), Some(-0.55));
    assert_eq!(field(&status, "url"), Some(format!("ws://127.0.0.1:{}/", bridge.addr.port()).as_str()));
}

#[test]
fn a_planned_path_goes_around_the_wall_and_reaches_the_robot() {
    let bridge = fake_mbot(r#"{"utime":1,"x":-0.55,"y":-0.55,"theta":0}"#);
    let (_, mut client) = start_navigation();
    connect_to(&mut client, &bridge);
    wait_for_status(&mut client, true);

    let map = client.call("/mbot/get_map", Json::Object(vec![]));
    assert!(succeeded(&map), "{map}");
    assert_eq!(values(&map).get("num_cells").unwrap().as_f64(), Some(400.0));

    let planned = client.call("/mbot/plan_path", args(r#"{"goal":{"x":0.55,"y":-0.55},"clearance":0.1}"#));
    assert!(succeeded(&planned), "{planned}");
    let path = values(&planned).get("path").unwrap().clone();
    let points = path.as_array().unwrap();
    assert_eq!(points[0].get("x").unwrap().as_f64(), Some(-0.55));
    assert!(points.iter().any(|point| point.get("y").unwrap().as_f64().unwrap() > 0.1), "path must pass above the wall: {path}");

    let sent = client.call("/mbot/send_path", Json::obj(vec![("path", path.clone())]));
    assert!(succeeded(&sent), "{sent}");
    let published = bridge.wait_for("CONTROLLER_PATH", |message| field(message, "type") == Some("publish") && field(message, "channel") == Some("CONTROLLER_PATH"));
    assert_eq!(field(&published, "dtype"), Some("path2D_t"));
    assert_eq!(published.get("data").unwrap().get("path"), Some(&Json::Array(points[..2].to_vec())));
    assert_eq!(published.get("data").unwrap().get("path_length").unwrap().as_f64(), Some(2.0));
    let progress = values(&sent);
    assert_eq!((progress.get("waypoint").unwrap().as_f64(), field(progress, "state")), (Some(2.0), Some("driving")));
    let status = wait_for_status(&mut client, true);
    assert_eq!(field(status.get("mission").unwrap(), "state"), Some("driving"));
    assert_eq!(bridge.count(|message| field(message, "channel") == Some("CONTROLLER_PATH")), 1, "the next waypoint must wait until the robot arrives");

    assert!(succeeded(&client.call("/mbot/stop", Json::Object(vec![]))));
    let stop = bridge.wait_for("MBOT_VEL_CMD", |message| field(message, "channel") == Some("MBOT_VEL_CMD"));
    assert_eq!(stop.get("data").unwrap().to_string(), r#"{"vx":0,"vy":0,"wz":0}"#);
}

#[test]
fn bridge_errors_and_unsafe_paths_are_reported_without_publishing() {
    let bridge = fake_mbot(r#"{"utime":1,"x":-0.55,"y":-0.55,"theta":0}"#);
    let (_, mut client) = start_navigation();
    let unset = client.call("/mbot/stop", Json::Object(vec![]));
    assert!(!succeeded(&unset) && field(&unset, "status").unwrap().contains("external_robot"), "{unset}");

    connect_to(&mut client, &bridge);
    wait_for_status(&mut client, true);
    let into_wall = client.call("/mbot/send_path", args(r#"{"path":[{"x":-0.55,"y":-0.55,"theta":0},{"x":0.05,"y":-0.55,"theta":0}]}"#));
    assert_eq!(field(&into_wall, "status"), Some("waypoint 2: (0.050, -0.550) is occupied"));
    assert_eq!(bridge.count(|message| field(message, "type") == Some("publish")), 0);

    let dead = Json::obj(vec![("name", Json::String("external_robot".into())), ("value", args(r#"{"host":"127.0.0.1","port":1}"#))]);
    assert!(succeeded(&client.call("/param_server/set_param", dead)));
    let status = wait_for_status(&mut client, false);
    assert!(!field(&status, "error").unwrap().is_empty(), "{status}");
    let refused = client.call("/mbot/get_map", Json::Object(vec![]));
    assert!(!succeeded(&refused) && field(&refused, "status").unwrap().contains("127.0.0.1:1"), "{refused}");
}
