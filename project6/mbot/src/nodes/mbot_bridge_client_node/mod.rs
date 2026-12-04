pub mod mission;
pub mod services;

use crate::mbot_bridge::{BridgeLink, MbotLink};
use crate::mbot_msgs::{MBOT_ODOMETRY, SLAM_POSE};
use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT, RECONNECT_DELAY};
use crate::nodes::param_watcher::spawn_param_watcher;
use crate::websocket::EXTERNAL_ROBOT;
use services::{Navigator, GLOBAL_POSE, SERVICES, STATUS};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const POSE_PERIOD: Duration = Duration::from_millis(200);
const MBOT_SERVICE_TIMEOUT: Duration = Duration::from_secs(15);

pub fn run(server_addr: &str) {
    let navigator = Arc::new(Mutex::new(Navigator::default()));
    loop {
        serve(server_addr, &navigator);
        println!("mbot_bridge_client lost its connection; reconnecting");
        thread::sleep(RECONNECT_DELAY);
    }
}

fn serve(server_addr: &str, navigator: &Arc<Mutex<Navigator>>) {
    let (client, messages) = NodeClient::connect(server_addr, "mbot_bridge_client", HEARTBEAT_TIMEOUT, MBOT_SERVICE_TIMEOUT);
    client.advertise_topic(GLOBAL_POSE, "geometry_msgs/Pose");
    client.advertise_topic(STATUS, "mbot/Status");
    for (service, service_type) in SERVICES {
        client.advertise_service(service, service_type);
    }

    let alive = Arc::new(AtomicBool::new(true));
    let watched = navigator.clone();
    spawn_param_watcher(client.clone(), alive.clone(), EXTERNAL_ROBOT, move |_, value, _| watched.lock().unwrap().set_endpoint(value));
    spawn_pose_poller(client.clone(), navigator.clone(), alive.clone());

    for message in messages {
        let Inbound::Call { service, id, args } = Inbound::from(&message) else { continue };
        let link = navigator.lock().unwrap().endpoint().map(|endpoint| BridgeLink { endpoint });
        let outcome = navigator.lock().unwrap().handle(service, &args, link.as_ref().map(|link| link as &dyn MbotLink));
        if let Some(outcome) = outcome {
            client.respond(service, id, outcome);
        }
    }
    alive.store(false, Ordering::Relaxed);
}

fn spawn_pose_poller(client: NodeClient, navigator: Arc<Mutex<Navigator>>, alive: Arc<AtomicBool>) {
    thread::spawn(move || {
        while alive.load(Ordering::Relaxed) {
            let endpoint = navigator.lock().unwrap().endpoint();
            if let Some(endpoint) = endpoint {
                let link = BridgeLink { endpoint: endpoint.clone() };
                let outcome = link.request(SLAM_POSE);
                let odometry = link.request(MBOT_ODOMETRY);
                let mut locked = navigator.lock().unwrap();
                let pose = locked.record_pose(&endpoint, outcome);
                locked.record_odometry(&endpoint, odometry);
                for command in locked.advance(Instant::now()) {
                    if let Err(reason) = link.publish(&command) {
                        locked.record_pose(&endpoint, Err(reason));
                    }
                }
                drop(locked);
                if let Some(pose) = pose {
                    client.publish(GLOBAL_POSE, &pose);
                }
            }
            let status = navigator.lock().unwrap().status_message();
            client.publish(STATUS, &status);
            thread::sleep(POSE_PERIOD);
        }
    });
}
