use crate::grid::OccupancyGrid;
use crate::json::Json;
use std::collections::HashMap;
use std::io::Write;
use std::net::TcpStream;
use std::sync::{Arc, Mutex};

pub type ClientId = u64;

struct Subscriber {
    id: ClientId,
    writer: Arc<Mutex<TcpStream>>,
}

struct BrokerState {
    subscribers: HashMap<String, Vec<Subscriber>>,
    /// The shared map: updated by any `/map` publish that omits `id`, and
    /// used by any `/plan_path` call whose own `id` doesn't match a private
    /// session below. This is what `make map` (which never sends an `id`)
    /// relies on, and what lets one client publish for another to plan
    /// against.
    map: Option<OccupancyGrid>,
    /// Private, opt-in sessions: a `/map` publish that includes an `id`
    /// only updates *that* id's entry here, invisible to everyone else. A
    /// `/plan_path` call reusing the same `id` gets its own session's map
    /// back, immune to any other client's concurrent publish (private or
    /// shared) — this is what protects a publish-then-plan sequence from
    /// racing against a different client doing the same thing at once.
    private_maps: HashMap<String, OccupancyGrid>,
}

pub struct Broker {
    state: Mutex<BrokerState>,
}

impl Broker {
    pub fn new() -> Self {
        Broker {
            state: Mutex::new(BrokerState {
                subscribers: HashMap::new(),
                map: None,
                private_maps: HashMap::new(),
            }),
        }
    }

    pub fn subscribe(&self, topic: &str, id: ClientId, writer: Arc<Mutex<TcpStream>>) {
        let mut st = self.state.lock().unwrap();
        st.subscribers
            .entry(topic.to_string())
            .or_default()
            .push(Subscriber { id, writer });
    }

    pub fn unsubscribe(&self, topic: &str, id: ClientId) {
        let mut st = self.state.lock().unwrap();
        if let Some(v) = st.subscribers.get_mut(topic) {
            v.retain(|s| s.id != id);
        }
    }

    pub fn unsubscribe_all(&self, id: ClientId) {
        let mut st = self.state.lock().unwrap();
        for v in st.subscribers.values_mut() {
            v.retain(|s| s.id != id);
        }
    }

    /// Publishes `msg` on `topic` to every current subscriber of that topic.
    pub fn publish(&self, topic: &str, msg: &Json) {
        let line = Json::obj(vec![
            ("op", Json::String("publish".into())),
            ("topic", Json::String(topic.to_string())),
            ("msg", msg.clone()),
        ])
        .to_string();

        let writers: Vec<Arc<Mutex<TcpStream>>> = {
            let st = self.state.lock().unwrap();
            st.subscribers
                .get(topic)
                .map(|subs| subs.iter().map(|s| s.writer.clone()).collect())
                .unwrap_or_default()
        };

        for writer in writers {
            send_line(&writer, &line);
        }
    }

    /// Applies a `/map` publish. `session_id` is the publish message's own
    /// optional top-level `id`: present -> updates only that private
    /// session's map; absent -> updates the shared map.
    pub fn set_map(&self, grid: OccupancyGrid, session_id: Option<&str>) {
        let mut st = self.state.lock().unwrap();
        match session_id {
            Some(id) => {
                st.private_maps.insert(id.to_string(), grid);
            }
            None => st.map = Some(grid),
        }
    }

    /// Resolves the map for a `/plan_path` call: a private session's map if
    /// `session_id` (the call's own `id`, required by the protocol) matches
    /// one, otherwise the shared map. Clones and immediately releases the
    /// broker lock, so a slow consumer (e.g. A* over a large grid) never
    /// holds up unrelated publishes, subscribes, or other service calls on
    /// other connections.
    pub fn get_map(&self, session_id: Option<&str>) -> Option<OccupancyGrid> {
        let st = self.state.lock().unwrap();
        if let Some(id) = session_id {
            if let Some(grid) = st.private_maps.get(id) {
                return Some(grid.clone());
            }
        }
        st.map.clone()
    }
}

pub fn send_line(writer: &Arc<Mutex<TcpStream>>, line: &str) {
    let mut w = writer.lock().unwrap();
    let _ = writeln!(w, "{}", line);
    let _ = w.flush();
}
