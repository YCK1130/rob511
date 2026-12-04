mod common;

use common::fake_websocket::{field, FakeWebSocketServer};
use common::{args, load_robot, robot_urdf, start_runtime, succeeded, wait_for_services, Client};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use urdf_fk::json::Json;
use urdf_fk::msgs::parse_joint_state;
use urdf_fk::nodes::rosbridge_robot_client_node;

const SLEEP_POSE: &str = r#"{"op":"publish","topic":"/rx200/joint_states","msg":{"header":{"stamp":{"sec":42,"nanosec":5},"frame_id":""},"name":["waist","shoulder","elbow","wrist_angle","wrist_rotate","gripper","left_finger","right_finger"],"position":[0.25,-0.1,-0.21,1.6,0,0,0.02,-0.02],"velocity":[],"effort":[]}}"#;

struct FakeArm {
    server: Arc<FakeWebSocketServer>,
    streaming: Arc<AtomicBool>,
}

impl Drop for FakeArm {
    fn drop(&mut self) {
        self.streaming.store(false, Ordering::Relaxed);
    }
}

fn fake_arm() -> FakeArm {
    let server = Arc::new(FakeWebSocketServer::start(|message| match (field(message, "op"), field(message, "service")) {
        (Some("call_service"), Some("/rx200/torque_enable")) => vec![Json::obj(vec![
            ("op", Json::String("service_response".into())),
            ("service", Json::String("/rx200/torque_enable".into())),
            ("id", message.get("id").cloned().unwrap()),
            ("values", Json::Object(vec![])),
            ("result", Json::Bool(true)),
        ])],
        _ => vec![],
    }));
    let streaming = Arc::new(AtomicBool::new(true));
    let (pusher, running) = (server.clone(), streaming.clone());
    thread::spawn(move || {
        while running.load(Ordering::Relaxed) {
            pusher.push(&args(SLEEP_POSE));
            thread::sleep(Duration::from_millis(30));
        }
    });
    FakeArm { server, streaming }
}

fn start_client() -> Client {
    let addr = start_runtime();
    thread::spawn(move || rosbridge_robot_client_node::run(&addr.to_string()));
    wait_for_services(addr, &["/arm/torque", "/arm/gripper"]);
    let mut client = Client::connect(addr);
    client.subscribe("/joint_states");
    client.subscribe("/arm/status");
    client
}

fn connect_to(client: &mut Client, arm: &FakeArm) {
    let set = client.call("/param_server/set_param", Json::obj(vec![("name", Json::String("external_robot".into())), ("value", arm.server.endpoint())]));
    assert!(succeeded(&set), "{set}");
}

fn next_robot_joint_states(client: &mut Client) -> Json {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        client.listen(Duration::from_millis(100));
        if let Some(message) = client.take("/joint_states").pop() {
            return message;
        }
        assert!(Instant::now() < deadline, "the robot's joint states never reached /joint_states");
    }
}

#[test]
fn the_real_arm_drives_joint_states_and_receives_trajectories() {
    let arm = fake_arm();
    let mut client = start_client();
    let status = load_robot(&mut client, &robot_urdf());
    assert_eq!(status.get("accepted"), Some(&Json::Bool(true)), "{status}");
    connect_to(&mut client, &arm);

    arm.server.wait_for("a joint_states subscription", |message| field(message, "op") == Some("subscribe") && field(message, "topic") == Some("/rx200/joint_states"));
    let state = parse_joint_state(&next_robot_joint_states(&mut client)).unwrap();
    assert_eq!((state.stamp.sec, state.stamp.nanosec), (42.0, 5.0));
    assert_eq!(state.positions[0], ("waist".to_string(), 0.25));

    client.advertise("/joint_trajectory");
    client.publish("/joint_trajectory", args(r#"{"joint_names":["elbow","left_finger"],"points":[{"positions":[0.4,0.03]}]}"#));
    let command = arm.server.wait_for("a joint_group command", |message| field(message, "op") == Some("publish") && field(message, "topic") == Some("/rx200/commands/joint_group"));
    assert_eq!(command.get("msg").unwrap().to_string(), r#"{"name":"arm","cmd":[0.25,-1.88,0.4,0.8,0]}"#);
    assert!(arm.server.count(|message| field(message, "op") == Some("advertise") && field(message, "topic") == Some("/rx200/commands/joint_group")) >= 1);
}

#[test]
fn torque_and_gripper_services_reach_the_robot() {
    let arm = fake_arm();
    let mut client = start_client();
    let refused = client.call("/arm/torque", args(r#"{"enable":false}"#));
    assert!(!succeeded(&refused), "{refused}");

    connect_to(&mut client, &arm);
    next_robot_joint_states(&mut client);
    let torque = client.call("/arm/torque", args(r#"{"enable":false}"#));
    assert!(succeeded(&torque), "{torque}");
    let call = arm.server.wait_for("a torque_enable call", |message| field(message, "service") == Some("/rx200/torque_enable"));
    assert_eq!(call.get("args").unwrap().to_string(), r#"{"cmd_type":"group","name":"all","enable":false}"#);

    assert!(succeeded(&client.call("/arm/gripper", args(r#"{"open":true}"#))));
    let gripper = arm.server.wait_for("a gripper command", |message| field(message, "op") == Some("publish") && field(message, "topic") == Some("/rx200/commands/joint_single"));
    assert_eq!(gripper.get("msg").unwrap().to_string(), r#"{"name":"gripper","cmd":250}"#);
    assert!(!succeeded(&client.call("/arm/gripper", args(r#"{"open":"yes"}"#))));
}
