use crate::json::Json;
use crate::nodes::client::NodeClient;
use crate::nodes::param_server_node::{get_param, get_param_version};
use std::thread;
use std::time::Duration;

pub const ROBOT_DESCRIPTION: &str = "robot_description";
const DESCRIPTION_POLL_PERIOD: Duration = Duration::from_millis(50);

pub fn spawn_description_watcher<F>(client: NodeClient, mut on_change: F)
where
    F: FnMut(&Json, u64) + Send + 'static,
{
    thread::spawn(move || {
        let mut processed_version = 0;
        loop {
            if let Some((value, version)) = newer_description(&client, processed_version) {
                processed_version = version;
                on_change(&value, version);
            }
            thread::sleep(DESCRIPTION_POLL_PERIOD);
        }
    });
}

fn newer_description(client: &NodeClient, processed_version: u64) -> Option<(Json, u64)> {
    let latest = get_param_version(client, ROBOT_DESCRIPTION).ok()?;
    if latest == processed_version {
        return None;
    }
    get_param(client, ROBOT_DESCRIPTION).ok().filter(|(_, version)| *version != processed_version)
}
