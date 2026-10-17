use crate::json::Json;
use crate::nodes::client::NodeClient;
use crate::nodes::param_server_node::get_param;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

pub const ROBOT_DESCRIPTION: &str = "robot_description";
const DESCRIPTION_POLL_PERIOD: Duration = Duration::from_millis(100);

pub fn spawn_description_watcher<F>(client: NodeClient, alive: Arc<AtomicBool>, mut on_change: F)
where
    F: FnMut(&NodeClient, &Json, u64) + Send + 'static,
{
    thread::spawn(move || {
        let mut processed_version = 0;
        while alive.load(Ordering::Relaxed) {
            if let Ok((value, version)) = get_param(&client, ROBOT_DESCRIPTION) {
                if version != processed_version {
                    processed_version = version;
                    on_change(&client, &value, version);
                }
            }
            thread::sleep(DESCRIPTION_POLL_PERIOD);
        }
    });
}
