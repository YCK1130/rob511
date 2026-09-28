use crate::json::{self, Json};
use crate::services::ServiceResult;
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

/// How long the broker may go without hearing from a node before dropping it.
pub const HEARTBEAT_TIMEOUT: Duration = Duration::from_secs(3);
/// How long the broker waits on a node's services before failing a call.
pub const SERVICE_TIMEOUT: Duration = Duration::from_secs(5);
/// How long a node waits on another node's service. Shorter than
/// [`SERVICE_TIMEOUT`], so a stalled downstream call fails the node's own
/// call with a clear reason instead of letting the broker time it out.
pub const CALL_TIMEOUT: Duration = Duration::from_secs(2);

/// An inbound message a node acts on.
pub enum Inbound<'a> {
    Call { service: &'a str, id: Json, args: Json },
    Publish { topic: &'a str, msg: &'a Json },
    /// Broker status replies and anything else a node ignores.
    Other,
}

impl<'a> From<&'a Json> for Inbound<'a> {
    fn from(message: &'a Json) -> Self {
        let field = |name| message.get(name).and_then(Json::as_str);
        match (field("op"), field("service"), field("topic"), message.get("msg")) {
            (Some("call_service"), Some(service), _, _) => Inbound::Call {
                service,
                id: message.get("id").cloned().unwrap_or(Json::Null),
                args: message.get("args").cloned().unwrap_or(Json::Object(vec![])),
            },
            (Some("publish"), _, Some(topic), Some(msg)) => Inbound::Publish { topic, msg },
            _ => Inbound::Other,
        }
    }
}

/// One node's connection to the broker. Cheap to clone: every clone shares
/// the same socket, so any thread may publish, respond, or make a blocking
/// [`NodeClient::call_service`] -- except the reader thread itself, which is
/// what delivers those calls' responses.
#[derive(Clone)]
pub struct NodeClient {
    inner: Arc<Inner>,
}

struct Inner {
    writer: Arc<Mutex<TcpStream>>,
    node_id: String,
    heartbeat_stop: Arc<AtomicBool>,
    /// Outgoing calls awaiting a `service_response`, keyed by the `id` this
    /// node minted for them. Shared with the reader thread, which routes a
    /// matching response here instead of into the message channel.
    pending_calls: Arc<Mutex<HashMap<String, Sender<Json>>>>,
    next_call_id: AtomicU64,
}

impl NodeClient {
    /// Connects and registers as `node_id`, returning the client plus a
    /// channel of every inbound message that isn't a response to one of this
    /// node's own `call_service`s. The channel closes when the broker
    /// connection does.
    pub fn connect(
        server_addr: &str,
        node_id: &str,
        heartbeat_timeout: Duration,
        service_timeout: Duration,
    ) -> (Self, Receiver<Json>) {
        let stream = connect_with_retry(server_addr);
        let reader = BufReader::new(stream.try_clone().expect("clone node connection"));
        let writer = Arc::new(Mutex::new(stream));
        let heartbeat_stop = Arc::new(AtomicBool::new(false));
        let pending_calls = Arc::new(Mutex::new(HashMap::new()));
        let client = NodeClient {
            inner: Arc::new(Inner {
                writer,
                node_id: node_id.to_string(),
                heartbeat_stop: heartbeat_stop.clone(),
                pending_calls: pending_calls.clone(),
                next_call_id: AtomicU64::new(1),
            }),
        };
        client.send(Json::obj(vec![
            ("op", Json::String("register_node".into())),
            ("node_id", Json::String(node_id.into())),
            (
                "heartbeat_timeout_ms",
                Json::Number(heartbeat_timeout.as_millis() as f64),
            ),
            (
                "service_timeout_ms",
                Json::Number(service_timeout.as_millis() as f64),
            ),
        ]));

        let (messages_tx, messages_rx) = mpsc::channel();
        thread::spawn(move || read_loop(reader, pending_calls, messages_tx));

        let writer = client.inner.writer.clone();
        let node_id = node_id.to_string();
        thread::spawn(move || {
            let millis = ((heartbeat_timeout.as_millis() * 2) / 3).max(1) as u64;
            let interval = Duration::from_millis(millis);
            while !heartbeat_stop.load(Ordering::Relaxed) {
                thread::sleep(interval);
                if heartbeat_stop.load(Ordering::Relaxed) {
                    break;
                }
                let message = Json::obj(vec![
                    ("op", Json::String("heartbeat".into())),
                    ("node_id", Json::String(node_id.clone())),
                ]);
                let mut stream = match writer.lock() {
                    Ok(stream) => stream,
                    Err(poisoned) => poisoned.into_inner(),
                };
                if writeln!(stream, "{}", message).is_err() || stream.flush().is_err() {
                    break;
                }
            }
        });
        (client, messages_rx)
    }

    pub fn send(&self, message: Json) {
        let line = message.to_string();
        let mut stream = match self.inner.writer.lock() {
            Ok(stream) => stream,
            Err(poisoned) => poisoned.into_inner(),
        };
        let _ = writeln!(stream, "{}", line);
        let _ = stream.flush();
    }

    /// Calls another node's service and blocks for its response. `Ok` holds
    /// the response's `values`; `Err` holds its `status` when `result` was
    /// false, or a local reason on timeout/disconnect.
    pub fn call_service(&self, service: &str, args: Json, timeout: Duration) -> Result<Json, String> {
        let call_id = format!(
            "{}:{}",
            self.inner.node_id,
            self.inner.next_call_id.fetch_add(1, Ordering::Relaxed)
        );
        let (tx, rx) = mpsc::channel();
        self.inner.pending_calls.lock().unwrap().insert(call_id.clone(), tx);
        self.send(Json::obj(vec![
            ("op", Json::String("call_service".into())),
            ("service", Json::String(service.into())),
            ("id", Json::String(call_id.clone())),
            ("args", args),
        ]));
        let response = rx.recv_timeout(timeout);
        self.inner.pending_calls.lock().unwrap().remove(&call_id);
        let response = response.map_err(|_| format!("{} did not respond", service))?;
        let values = response.get("values").cloned().unwrap_or(Json::Object(vec![]));
        if response.get("result").and_then(Json::as_bool) == Some(true) {
            Ok(values)
        } else {
            Err(response
                .get("status")
                .and_then(Json::as_str)
                .filter(|status| !status.is_empty())
                .unwrap_or("service call failed")
                .to_string())
        }
    }

    pub fn advertise_service(&self, service: &str, service_type: &str) {
        self.send(Json::obj(vec![
            ("op", Json::String("advertise_service".into())),
            ("service", Json::String(service.into())),
            ("type", Json::String(service_type.into())),
        ]));
    }

    pub fn advertise_topic(&self, topic: &str, topic_type: &str) {
        self.send(Json::obj(vec![
            ("op", Json::String("advertise".into())),
            ("topic", Json::String(topic.into())),
            ("type", Json::String(topic_type.into())),
        ]));
    }

    pub fn subscribe(&self, topic: &str, topic_type: &str) {
        self.send(Json::obj(vec![
            ("op", Json::String("subscribe".into())),
            ("topic", Json::String(topic.into())),
            ("type", Json::String(topic_type.into())),
        ]));
    }

    pub fn publish(&self, topic: &str, message: &Json) {
        self.send(Self::publish_message(topic, message));
    }

    pub fn publish_message(topic: &str, message: &Json) -> Json {
        Json::obj(vec![
            ("op", Json::String("publish".into())),
            ("topic", Json::String(topic.into())),
            ("msg", message.clone()),
        ])
    }

    pub fn service_response_message(
        service: &str,
        id: Json,
        result: bool,
        status: String,
        values: Json,
    ) -> Json {
        Json::obj(vec![
            ("op", Json::String("service_response".into())),
            ("service", Json::String(service.into())),
            ("id", id),
            ("values", values),
            ("result", Json::Bool(result)),
            ("status", Json::String(status)),
        ])
    }

    pub fn service_response(
        &self,
        service: &str,
        id: Json,
        result: bool,
        status: String,
        values: Json,
    ) {
        self.send(Self::service_response_message(
            service, id, result, status, values,
        ));
    }

    /// Publishes a handler's messages, then responds. The broker relays each
    /// publish before it processes the response, so the caller already holds
    /// e.g. a preempted goal's `/ik_action/result` when its call returns.
    pub fn respond(&self, service: &str, id: Json, outcome: ServiceResult) {
        for (topic, payload) in &outcome.publishes {
            self.publish(topic, payload);
        }
        self.service_response(service, id, outcome.result, outcome.status, outcome.values);
    }

    pub fn writer(&self) -> Arc<Mutex<TcpStream>> {
        self.inner.writer.clone()
    }
}

impl Drop for Inner {
    fn drop(&mut self) {
        self.heartbeat_stop.store(true, Ordering::Relaxed);
        let message = Json::obj(vec![
            ("op", Json::String("shutdown_node".into())),
            ("node_id", Json::String(self.node_id.clone())),
        ]);
        if let Ok(mut stream) = self.writer.lock() {
            let _ = writeln!(stream, "{}", message);
            let _ = stream.flush();
        }
    }
}

/// Routes each inbound line: a `service_response` answering one of this
/// node's pending calls goes to that caller; everything else goes to the
/// node's message channel. Dropping `messages` on disconnect ends the node's
/// main loop, and clearing `pending_calls` fails any call still waiting.
fn read_loop(
    mut reader: BufReader<TcpStream>,
    pending_calls: Arc<Mutex<HashMap<String, Sender<Json>>>>,
    messages: Sender<Json>,
) {
    let mut line = String::new();
    loop {
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) | Err(_) => break,
            Ok(_) => {}
        }
        let Ok(message) = json::parse(line.trim_end()) else { continue };
        if message.get("op").and_then(Json::as_str) == Some("service_response") {
            let waiter = message
                .get("id")
                .and_then(Json::as_str)
                .and_then(|id| pending_calls.lock().unwrap().remove(id));
            if let Some(waiter) = waiter {
                let _ = waiter.send(message);
                continue;
            }
        }
        if messages.send(message).is_err() {
            break;
        }
    }
    pending_calls.lock().unwrap().clear();
}

fn connect_with_retry(server_addr: &str) -> TcpStream {
    loop {
        match TcpStream::connect(server_addr) {
            Ok(stream) => return stream,
            Err(_) => thread::sleep(Duration::from_millis(10)),
        }
    }
}
