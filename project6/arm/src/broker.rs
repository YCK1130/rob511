use crate::json::Json;
use std::collections::{HashMap, HashSet};
use std::io::Write;
use std::net::{Shutdown, TcpStream};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

pub type ClientId = u64;

struct Subscriber {
    id: ClientId,
    writer: Arc<Mutex<TcpStream>>,
}

struct NodeLease {
    node_id: String,
    heartbeat_timeout: Duration,
    service_timeout: Duration,
    last_seen: Instant,
    writer: Arc<Mutex<TcpStream>>,
}

struct BrokerState {
    subscribers: HashMap<String, Vec<Subscriber>>,
    advertised_topics: HashSet<(ClientId, String)>,
    service_providers: HashMap<String, (ClientId, Arc<Mutex<TcpStream>>)>,
    pending_calls: HashMap<u64, (ClientId, Sender<Json>)>,
    next_call_id: u64,
    nodes: HashMap<ClientId, NodeLease>,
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
                service_providers: HashMap::new(),
                pending_calls: HashMap::new(),
                next_call_id: 1,
                nodes: HashMap::new(),
            }),
        }
    }

    pub fn start_heartbeat_monitor(self: &Arc<Self>) {
        let broker = self.clone();
        thread::spawn(move || loop {
            thread::sleep(Duration::from_millis(50));
            broker.expire_nodes();
        });
    }

    pub fn register_node(
        &self,
        id: ClientId,
        node_id: &str,
        heartbeat_timeout: Duration,
        service_timeout: Duration,
        writer: Arc<Mutex<TcpStream>>,
    ) -> Result<(), String> {
        if node_id.is_empty() || heartbeat_timeout.is_zero() || service_timeout.is_zero() {
            return Err(
                "node_id, heartbeat_timeout_ms, and service_timeout_ms are required".into(),
            );
        }
        let mut st = self.state.lock().unwrap();
        if st.nodes.values().any(|node| node.node_id == node_id) {
            return Err(format!("node '{}' is already connected", node_id));
        }
        st.nodes.insert(
            id,
            NodeLease {
                node_id: node_id.to_string(),
                heartbeat_timeout,
                service_timeout,
                last_seen: Instant::now(),
                writer,
            },
        );
        Ok(())
    }

    pub fn heartbeat(&self, id: ClientId, node_id: &str) -> bool {
        let mut st = self.state.lock().unwrap();
        if let Some(node) = st.nodes.get_mut(&id) {
            if node.node_id == node_id {
                node.last_seen = Instant::now();
                return true;
            }
        }
        false
    }

    pub fn touch_node(&self, id: ClientId) {
        if let Some(node) = self.state.lock().unwrap().nodes.get_mut(&id) {
            node.last_seen = Instant::now();
        }
    }

    fn expire_nodes(&self) {
        let expired: Vec<ClientId> = {
            let st = self.state.lock().unwrap();
            let now = Instant::now();
            st.nodes
                .iter()
                .filter(|(id, node)| {
                    now.duration_since(node.last_seen) >= node.heartbeat_timeout
                        && !st
                            .pending_calls
                            .values()
                            .any(|(provider_id, _)| provider_id == *id)
                })
                .map(|(id, _)| *id)
                .collect()
        };
        for id in expired {
            self.disconnect_client(id, "heartbeat_timeout");
        }
    }

    pub fn disconnect_client(&self, id: ClientId, reason: &str) {
        let (writer, notifications, pending_failures) = {
            let mut st = self.state.lock().unwrap();
            let node = st.nodes.remove(&id);
            let writer = node.as_ref().map(|node| node.writer.clone());
            let advertised_topics: HashSet<String> = st
                .advertised_topics
                .iter()
                .filter(|(provider_id, _)| *provider_id == id)
                .map(|(_, topic)| topic.clone())
                .collect();
            let mut topics = Vec::new();
            let mut recipients: Vec<Arc<Mutex<TcpStream>>> = Vec::new();
            for (topic, subscribers) in st.subscribers.iter_mut() {
                if advertised_topics.contains(topic) {
                    topics.push(topic.clone());
                    recipients.extend(
                        subscribers
                            .iter()
                            .map(|subscriber| subscriber.writer.clone()),
                    );
                }
                subscribers.retain(|subscriber| subscriber.id != id);
            }
            st.service_providers
                .retain(|_, (provider_id, _)| *provider_id != id);
            st.advertised_topics
                .retain(|(provider_id, _)| *provider_id != id);
            let pending_failures: Vec<Sender<Json>> = st
                .pending_calls
                .iter()
                .filter(|(_, (provider_id, _))| *provider_id == id)
                .map(|(_, (_, sender))| sender.clone())
                .collect();
            st.pending_calls
                .retain(|_, (provider_id, _)| *provider_id != id);
            let notification = node.map(|node| {
                Json::obj(vec![
                    ("op", Json::String("node_disconnect".into())),
                    ("node_id", Json::String(node.node_id)),
                    ("reason", Json::String(reason.into())),
                    (
                        "topics",
                        Json::Array(topics.into_iter().map(Json::String).collect()),
                    ),
                ])
            });
            (
                writer,
                notification.map(|message| (recipients, message)),
                pending_failures,
            )
        };

        let failure = Json::obj(vec![
            ("result", Json::Bool(false)),
            ("values", Json::Object(vec![])),
            ("status", Json::String("provider node disconnected".into())),
        ]);
        for sender in pending_failures {
            let _ = sender.send(failure.clone());
        }

        if let Some((recipients, message)) = notifications {
            for recipient in recipients {
                send_line(&recipient, &message.to_string());
            }
        }
        if let Some(writer) = writer {
            let _ = writer.lock().unwrap().shutdown(Shutdown::Both);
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
        self.disconnect_client(id, "connection_closed");
    }

    pub fn advertise_topic(&self, topic: &str, id: ClientId) {
        let mut st = self.state.lock().unwrap();
        st.advertised_topics.insert((id, topic.to_string()));
    }

    pub fn unadvertise_topic(&self, topic: &str, id: ClientId) {
        let mut st = self.state.lock().unwrap();
        st.advertised_topics.remove(&(id, topic.to_string()));
    }

    pub fn is_advertised(&self, topic: &str, id: ClientId) -> bool {
        let st = self.state.lock().unwrap();
        st.advertised_topics.contains(&(id, topic.to_string()))
    }

    pub fn advertise_service(&self, service: &str, id: ClientId, writer: Arc<Mutex<TcpStream>>) {
        let mut st = self.state.lock().unwrap();
        st.service_providers
            .insert(service.to_string(), (id, writer));
    }

    pub fn unadvertise_service(&self, service: &str, id: ClientId) {
        let notification = {
            let mut st = self.state.lock().unwrap();
            if st.service_providers.get(service).map(|(pid, _)| *pid) != Some(id) {
                return;
            }
            st.service_providers.remove(service);
            let node_id = st.nodes.get(&id).map(|node| node.node_id.clone());
            let topics: HashSet<String> = st
                .advertised_topics
                .iter()
                .filter(|(provider_id, _)| *provider_id == id)
                .map(|(_, topic)| topic.clone())
                .collect();
            let recipients: Vec<Arc<Mutex<TcpStream>>> = st
                .subscribers
                .iter()
                .filter(|(topic, _)| topics.contains(*topic))
                .flat_map(|(_, subscribers)| {
                    subscribers
                        .iter()
                        .map(|subscriber| subscriber.writer.clone())
                })
                .collect();
            node_id.map(|node_id| {
                (
                    recipients,
                    Json::obj(vec![
                        ("op", Json::String("service_shutdown".into())),
                        ("node_id", Json::String(node_id)),
                        ("service", Json::String(service.into())),
                    ]),
                )
            })
        };
        if let Some((recipients, message)) = notification {
            for recipient in recipients {
                send_line(&recipient, &message.to_string());
            }
        }
    }

    pub fn find_provider(
        &self,
        service: &str,
    ) -> Option<(ClientId, Arc<Mutex<TcpStream>>, Option<Duration>)> {
        let st = self.state.lock().unwrap();
        st.service_providers.get(service).map(|(pid, writer)| {
            (
                *pid,
                writer.clone(),
                st.nodes.get(pid).map(|node| node.service_timeout),
            )
        })
    }

    pub fn begin_pending_call(&self, provider_id: ClientId, tx: Sender<Json>) -> u64 {
        let mut st = self.state.lock().unwrap();
        let call_id = st.next_call_id;
        st.next_call_id += 1;
        st.pending_calls.insert(call_id, (provider_id, tx));
        call_id
    }

    pub fn deliver_service_response(&self, correlation_id: u64, from_client: ClientId, msg: Json) {
        let mut st = self.state.lock().unwrap();
        let matches_provider = st
            .pending_calls
            .get(&correlation_id)
            .map(|(pid, _)| *pid == from_client)
            .unwrap_or(false);
        if !matches_provider {
            return;
        }
        if let Some((_, tx)) = st.pending_calls.remove(&correlation_id) {
            let _ = tx.send(msg);
        }
    }

    pub fn cancel_pending_call(&self, correlation_id: u64) {
        let mut st = self.state.lock().unwrap();
        st.pending_calls.remove(&correlation_id);
    }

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
}

pub fn send_line(writer: &Arc<Mutex<TcpStream>>, line: &str) {
    let mut w = writer.lock().unwrap();
    let _ = w.write_all(format!("{}\n", line).as_bytes());
    let _ = w.flush();
}
