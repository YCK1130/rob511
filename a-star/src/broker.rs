use crate::grid::OccupancyGrid;
use crate::json::Json;
use std::collections::{HashMap, HashSet};
use std::io::Write;
use std::net::TcpStream;
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

pub type ClientId = u64;

struct Subscriber {
    id: ClientId,
    writer: Arc<Mutex<TcpStream>>,
}

struct BrokerState {
    subscribers: HashMap<String, Vec<Subscriber>>,
    /// Which connections have currently advertised which topics. A
    /// connection may only publish on a topic it has advertised, and loses
    /// that right the moment it unadvertises (or disconnects).
    advertised_topics: HashSet<(ClientId, String)>,
    map: Option<OccupancyGrid>,
    /// Which connection currently provides each dynamically-advertised
    /// service (distinct from the four built-in services, which are always
    /// handled locally and never routed through here).
    service_providers: HashMap<String, (ClientId, Arc<Mutex<TcpStream>>)>,
    /// Calls forwarded to a provider, keyed by a broker-generated
    /// correlation id (not the original caller's own `id`, which could
    /// collide with another caller's). Records which connection the call
    /// was actually forwarded to, so only *that* connection's
    /// `service_response` can resolve it -- a service_response is only
    /// valid for an outstanding provider-side call on that connection, not
    /// whichever connection happens to send a message with a matching id.
    pending_calls: HashMap<u64, (ClientId, Sender<Json>)>,
    next_call_id: u64,
}

pub struct Broker {
    state: Mutex<BrokerState>,
}

impl Broker {
    pub fn new() -> Self {
        Broker {
            state: Mutex::new(BrokerState {
                subscribers: HashMap::new(),
                advertised_topics: HashSet::new(),
                map: None,
                service_providers: HashMap::new(),
                pending_calls: HashMap::new(),
                next_call_id: 1,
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
        // Drop any services this connection provided, so a later call to
        // them cleanly reports "unknown service" instead of forwarding
        // into a now-dead socket.
        st.service_providers.retain(|_, (pid, _)| *pid != id);
        // Drop any topics this connection advertised, so a stale publish
        // racing the disconnect can't still be attributed to it.
        st.advertised_topics.retain(|(pid, _)| *pid != id);
    }

    /// Registers this connection as a publisher of `topic`. Only a
    /// connection that currently has a topic advertised may publish on it.
    pub fn advertise_topic(&self, topic: &str, id: ClientId) {
        let mut st = self.state.lock().unwrap();
        st.advertised_topics.insert((id, topic.to_string()));
    }

    /// Revokes this connection's advertisement of `topic`; it must
    /// re-advertise before it can publish on it again.
    pub fn unadvertise_topic(&self, topic: &str, id: ClientId) {
        let mut st = self.state.lock().unwrap();
        st.advertised_topics.remove(&(id, topic.to_string()));
    }

    /// Whether `id` has currently advertised `topic`, i.e. whether it's
    /// allowed to publish on it right now.
    pub fn is_advertised(&self, topic: &str, id: ClientId) -> bool {
        let st = self.state.lock().unwrap();
        st.advertised_topics.contains(&(id, topic.to_string()))
    }

    /// Registers this connection as the current provider of `service`. A
    /// later advertise for the same name simply replaces the provider.
    pub fn advertise_service(&self, service: &str, id: ClientId, writer: Arc<Mutex<TcpStream>>) {
        let mut st = self.state.lock().unwrap();
        st.service_providers.insert(service.to_string(), (id, writer));
    }

    /// Removes this connection's registration for `service`, if it's still
    /// the current provider (a stale unadvertise from a since-replaced
    /// provider is a no-op).
    pub fn unadvertise_service(&self, service: &str, id: ClientId) {
        let mut st = self.state.lock().unwrap();
        if st.service_providers.get(service).map(|(pid, _)| *pid) == Some(id) {
            st.service_providers.remove(service);
        }
    }

    /// Returns the current provider's connection id and writer, so a
    /// forwarded call can be tied to *that* connection specifically (see
    /// `begin_pending_call`).
    pub fn find_provider(&self, service: &str) -> Option<(ClientId, Arc<Mutex<TcpStream>>)> {
        let st = self.state.lock().unwrap();
        st.service_providers.get(service).map(|(pid, w)| (*pid, w.clone()))
    }

    /// Registers a channel to be woken up when `provider_id`'s
    /// service_response for this forwarded call arrives, and returns the
    /// correlation id to send as that forwarded call's own `id` -- so the
    /// provider's reply can be matched back regardless of what `id` the
    /// original caller chose (two different callers could easily pick the
    /// same one).
    pub fn begin_pending_call(&self, provider_id: ClientId, tx: Sender<Json>) -> u64 {
        let mut st = self.state.lock().unwrap();
        let call_id = st.next_call_id;
        st.next_call_id += 1;
        st.pending_calls.insert(call_id, (provider_id, tx));
        call_id
    }

    /// Delivers a service_response's payload to whichever call is waiting
    /// on `correlation_id` -- but only if `from_client` is the connection
    /// that call was actually forwarded to. A response from any other
    /// connection, or for an unmatched or already-expired id (e.g. arrived
    /// after the caller's wait timed out), is silently dropped rather than
    /// delivered.
    pub fn deliver_service_response(&self, correlation_id: u64, from_client: ClientId, msg: Json) {
        let mut st = self.state.lock().unwrap();
        let matches_provider = st.pending_calls.get(&correlation_id).map(|(pid, _)| *pid == from_client).unwrap_or(false);
        if !matches_provider {
            return;
        }
        if let Some((_, tx)) = st.pending_calls.remove(&correlation_id) {
            let _ = tx.send(msg);
        }
    }

    /// Cleans up a pending call after its wait timed out, so a late
    /// response has nothing left to deliver to.
    pub fn cancel_pending_call(&self, correlation_id: u64) {
        let mut st = self.state.lock().unwrap();
        st.pending_calls.remove(&correlation_id);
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
