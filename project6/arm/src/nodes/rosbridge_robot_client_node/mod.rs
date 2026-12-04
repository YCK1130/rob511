pub mod services;

use crate::json::{self, Json};
use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT, RECONNECT_DELAY};
use crate::nodes::description_watcher::spawn_description_watcher;
use crate::nodes::param_watcher::spawn_param_watcher;
use crate::rx200_rosbridge::{advertise_commands, speed_limit_call, service_response_id, subscribe_joint_states, torque_call, ROBOT_JOINT_STATES};
use crate::services::{err, ok, ServiceResult};
use crate::websocket::{WebSocket, WebSocketWriter, EXTERNAL_ROBOT};
use services::{flag, speed_limits, ArmBridge, GRIPPER, JOINT_STATES, JOINT_TRAJECTORY, SPEED, STATUS, TORQUE};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

const ROBOT_TIMEOUT: Duration = Duration::from_secs(3);
const ROBOT_RETRY: Duration = Duration::from_secs(1);
const IDLE_PERIOD: Duration = Duration::from_millis(200);
const COMMAND_PERIOD: Duration = Duration::from_millis(100);
const STATUS_EVERY: u32 = 3;
const ARM_SERVICE_TIMEOUT: Duration = Duration::from_secs(10);

#[derive(Default)]
struct Shared {
    bridge: Mutex<ArmBridge>,
    robot: Mutex<Option<WebSocketWriter>>,
    calls: Mutex<HashMap<String, Sender<Json>>>,
    next_call: AtomicU64,
}

impl Shared {
    fn send_robot(&self, message: &Json) -> Result<(), String> {
        let robot = self.robot.lock().unwrap().clone();
        robot.ok_or("not connected to the RX200 rosbridge server")?.send_text(&message.to_string())
    }

    fn call_robot(&self, request: impl FnOnce(&str) -> Json) -> Result<Json, String> {
        let id = format!("rosbridge_robot_client:{}", self.next_call.fetch_add(1, Ordering::Relaxed));
        let (reply, response) = mpsc::channel();
        self.calls.lock().unwrap().insert(id.clone(), reply);
        let sent = self.send_robot(&request(&id));
        let response = sent.and_then(|_| response.recv_timeout(ROBOT_TIMEOUT).map_err(|_| "the robot did not answer the service call".to_string()));
        self.calls.lock().unwrap().remove(&id);
        let response = response?;
        if response.get("result").and_then(Json::as_bool) == Some(true) {
            Ok(response.get("values").cloned().unwrap_or(Json::Object(vec![])))
        } else {
            Err(format!("robot service failed: {}", response.get("values").map(Json::to_string).unwrap_or_default()))
        }
    }

    fn drop_robot(&self) {
        if let Some(robot) = self.robot.lock().unwrap().take() {
            robot.close();
        }
    }
}

pub fn run(server_addr: &str) {
    let shared = Arc::new(Shared::default());
    loop {
        serve(server_addr, &shared);
        println!("rosbridge_robot_client lost its connection; reconnecting");
        thread::sleep(RECONNECT_DELAY);
    }
}

fn serve(server_addr: &str, shared: &Arc<Shared>) {
    let (client, messages) = NodeClient::connect(server_addr, "rosbridge_robot_client", HEARTBEAT_TIMEOUT, ARM_SERVICE_TIMEOUT);
    client.advertise_topic(JOINT_STATES, "sensor_msgs/JointState");
    client.advertise_topic(STATUS, "arm/Status");
    client.subscribe(JOINT_TRAJECTORY, "trajectory_msgs/JointTrajectory");
    client.advertise_service(TORQUE, "std_srvs/SetBool");
    client.advertise_service(GRIPPER, "arm/Gripper");
    client.advertise_service(SPEED, "arm/Speed");

    let alive = Arc::new(AtomicBool::new(true));
    let watched = shared.clone();
    spawn_param_watcher(client.clone(), alive.clone(), EXTERNAL_ROBOT, move |_, value, _| {
        if watched.bridge.lock().unwrap().set_endpoint(value) {
            watched.drop_robot();
        }
    });
    let described = shared.clone();
    spawn_description_watcher(client.clone(), alive.clone(), move |_, value, _| described.bridge.lock().unwrap().load_description(value));
    spawn_robot_link(client.clone(), shared.clone(), alive.clone());
    spawn_command_pump(client.clone(), shared.clone(), alive.clone());

    for message in messages {
        match Inbound::from(&message) {
            Inbound::Publish { topic: JOINT_TRAJECTORY, msg } => shared.bridge.lock().unwrap().apply_trajectory(msg),
            Inbound::Call { service, id, args } => {
                if let Some(outcome) = handle(shared, service, &args) {
                    client.respond(service, id, outcome);
                }
            }
            _ => {}
        }
    }
    alive.store(false, Ordering::Relaxed);
    shared.drop_robot();
}

fn handle(shared: &Shared, service: &str, args: &Json) -> Option<ServiceResult> {
    let outcome = match service {
        TORQUE => flag(args, "enable").and_then(|enable| shared.call_robot(|id| torque_call(id, enable))),
        GRIPPER => flag(args, "open").and_then(|open| {
            let command = shared.bridge.lock().unwrap().gripper(open);
            shared.send_robot(&command).map(|_| Json::Object(vec![]))
        }),
        SPEED => speed_limits(args).and_then(|(speed, acceleration)| {
            shared.call_robot(|id| speed_limit_call(id, speed, acceleration))?;
            Ok(Json::obj(vec![("speed", Json::Number(speed)), ("acceleration", Json::Number(acceleration))]))
        }),
        _ => return None,
    };
    Some(outcome.map(ok).unwrap_or_else(err))
}

fn spawn_robot_link(client: NodeClient, shared: Arc<Shared>, alive: Arc<AtomicBool>) {
    thread::spawn(move || {
        while alive.load(Ordering::Relaxed) {
            let Some(endpoint) = shared.bridge.lock().unwrap().endpoint() else {
                thread::sleep(IDLE_PERIOD);
                continue;
            };
            let reason = match open_robot(&shared, &endpoint) {
                Ok(socket) => follow_robot(&client, &shared, socket),
                Err(reason) => reason,
            };
            shared.robot.lock().unwrap().take();
            shared.calls.lock().unwrap().clear();
            let mut bridge = shared.bridge.lock().unwrap();
            if bridge.endpoint().as_ref() == Some(&endpoint) {
                bridge.disconnected(reason);
                drop(bridge);
                thread::sleep(ROBOT_RETRY);
            }
        }
    });
}

fn open_robot(shared: &Shared, endpoint: &crate::websocket::Endpoint) -> Result<WebSocket, String> {
    let socket = WebSocket::connect(endpoint, ROBOT_TIMEOUT)?;
    socket.set_read_timeout(None);
    socket.send_text(&subscribe_joint_states().to_string())?;
    for advertisement in advertise_commands() {
        socket.send_text(&advertisement.to_string())?;
    }
    let mut bridge = shared.bridge.lock().unwrap();
    if bridge.endpoint().as_ref() != Some(endpoint) {
        socket.close();
        return Err("external_robot changed while connecting".into());
    }
    *shared.robot.lock().unwrap() = Some(socket.writer());
    bridge.connected();
    Ok(socket)
}

fn follow_robot(client: &NodeClient, shared: &Shared, mut socket: WebSocket) -> String {
    loop {
        let text = match socket.read_text() {
            Ok(text) => text,
            Err(reason) => return reason,
        };
        let Ok(message) = json::parse(&text) else { continue };
        if let Some(id) = service_response_id(&message) {
            if let Some(waiter) = shared.calls.lock().unwrap().remove(id) {
                let _ = waiter.send(message);
            }
            continue;
        }
        let Inbound::Publish { topic: ROBOT_JOINT_STATES, msg } = Inbound::from(&message) else { continue };
        let update = shared.bridge.lock().unwrap().robot_joint_states(msg);
        if let Some((joint_states, gripper_stop)) = update {
            client.publish(JOINT_STATES, &joint_states);
            if let Some(stop) = gripper_stop {
                let _ = shared.send_robot(&stop);
            }
        }
    }
}

fn spawn_command_pump(client: NodeClient, shared: Arc<Shared>, alive: Arc<AtomicBool>) {
    thread::spawn(move || {
        let mut tick = 0u32;
        while alive.load(Ordering::Relaxed) {
            let command = shared.bridge.lock().unwrap().take_command();
            if let Some(command) = command {
                let _ = shared.send_robot(&command);
            }
            if tick % STATUS_EVERY == 0 {
                let status = shared.bridge.lock().unwrap().status_message();
                client.publish(STATUS, &status);
            }
            tick = tick.wrapping_add(1);
            thread::sleep(COMMAND_PERIOD);
        }
    });
}
