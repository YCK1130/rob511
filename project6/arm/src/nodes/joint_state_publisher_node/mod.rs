pub mod services;

use crate::nodes::client::{Inbound, NodeClient, DEMO_HEARTBEAT_TIMEOUT, RECONNECT_DELAY, SERVICE_TIMEOUT};
use crate::nodes::description_watcher::spawn_description_watcher;
use services::{JointStatePublisher, JOINT_STATES, JOINT_TRAJECTORY, RESET};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const JOINT_STATES_PERIOD: Duration = Duration::from_millis(33);

pub fn run(server_addr: &str) {
    let state = Arc::new(Mutex::new(JointStatePublisher::default()));
    loop {
        serve(server_addr, &state);
        println!("joint_state_publisher lost its connection; reconnecting");
        thread::sleep(RECONNECT_DELAY);
    }
}

fn serve(server_addr: &str, state: &Arc<Mutex<JointStatePublisher>>) {
    let (client, messages) = NodeClient::connect(server_addr, "joint_state_publisher", DEMO_HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_topic(JOINT_STATES, "sensor_msgs/JointState");
    client.subscribe(JOINT_TRAJECTORY, "trajectory_msgs/JointTrajectory");
    client.advertise_service(RESET, "std_srvs/Empty");

    let alive = Arc::new(AtomicBool::new(true));
    let watched = state.clone();
    spawn_description_watcher(client.clone(), alive.clone(), move |_, value, _| watched.lock().unwrap().load_description(value));
    spawn_joint_states_publisher(client.clone(), state.clone(), alive.clone());

    for message in messages {
        match Inbound::from(&message) {
            Inbound::Publish { topic: JOINT_TRAJECTORY, msg } => state.lock().unwrap().apply_trajectory(msg),
            Inbound::Call { service, id, args } => {
                let outcome = state.lock().unwrap().handle(service, &args);
                if let Some(outcome) = outcome {
                    client.respond(service, id, outcome);
                }
            }
            _ => {}
        }
    }
    alive.store(false, Ordering::Relaxed);
}

fn wall_clock() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|elapsed| elapsed.as_secs_f64()).unwrap_or(0.0)
}

fn spawn_joint_states_publisher(client: NodeClient, state: Arc<Mutex<JointStatePublisher>>, alive: Arc<AtomicBool>) {
    thread::spawn(move || {
        let mut last_tick = Instant::now();
        while alive.load(Ordering::Relaxed) {
            thread::sleep(JOINT_STATES_PERIOD);
            let dt = last_tick.elapsed().as_secs_f64();
            last_tick = Instant::now();
            let message = state.lock().unwrap().tick(dt, wall_clock());
            if let Some(message) = message {
                client.publish(JOINT_STATES, &message);
            }
        }
    });
}
