use crate::json::Json;
use crate::nodes::client::NodeClient;
use crate::nodes::param_watcher::spawn_param_watcher;
use std::sync::atomic::AtomicBool;
use std::sync::Arc;

pub const ROBOT_DESCRIPTION: &str = "robot_description";

pub fn spawn_description_watcher<F>(client: NodeClient, alive: Arc<AtomicBool>, on_change: F)
where
    F: FnMut(&NodeClient, &Json, u64) + Send + 'static,
{
    spawn_param_watcher(client, alive, ROBOT_DESCRIPTION, on_change);
}
