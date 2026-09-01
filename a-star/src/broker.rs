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
    map: Option<OccupancyGrid>,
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

    pub fn set_map(&self, grid: OccupancyGrid) {
        let mut st = self.state.lock().unwrap();
        st.map = Some(grid);
    }

    /// Clones the current map and immediately releases the broker lock, so
    /// a slow consumer (e.g. A* over a large grid) never holds up unrelated
    /// publishes, subscribes, or other service calls on other connections.
    pub fn get_map(&self) -> Option<OccupancyGrid> {
        let st = self.state.lock().unwrap();
        st.map.clone()
    }
}

pub fn send_line(writer: &Arc<Mutex<TcpStream>>, line: &str) {
    let mut w = writer.lock().unwrap();
    let _ = writeln!(w, "{}", line);
    let _ = w.flush();
}
