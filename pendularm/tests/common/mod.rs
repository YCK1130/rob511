#![allow(dead_code)]

use pendularm::broker::Broker;
use pendularm::json::{self, Json};
use pendularm::nodes::{arm_sim_node, ik_action_node, ik_node, ik_trial_node};
use pendularm::server::serve;
use std::io::{BufRead, BufReader, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

/// Spawns a fresh broker on an OS-assigned port plus all four nodes, so
/// tests never collide with each other or with the fixed 9095 `make run`
/// uses, and returns once every node answers its services.
pub fn start_runtime(links: usize) -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral port");
    let addr = listener.local_addr().unwrap();
    thread::spawn(move || serve(listener, Arc::new(Broker::new())));
    let server = addr.to_string();
    let run = |node: fn(&str)| {
        let server = server.clone();
        thread::spawn(move || node(&server));
    };
    let arm_server = server.clone();
    thread::spawn(move || arm_sim_node::run(&arm_server, links));
    run(ik_node::run);
    run(ik_action_node::run);
    run(ik_trial_node::run);
    wait_for_nodes(addr);
    addr
}

fn wait_for_nodes(addr: SocketAddr) {
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut client = Client::connect(addr);
    for service in ["/arm_sim/set_params", "/ik/solve", "/ik_action/cancel_goal", "/ik_trial/stop"] {
        loop {
            let status = client.call(service, Json::Object(vec![])).get("status").and_then(Json::as_str).unwrap_or("").to_string();
            if !status.starts_with("unknown service") {
                break;
            }
            assert!(Instant::now() < deadline, "{service} was never advertised");
            thread::sleep(Duration::from_millis(10));
        }
    }
}

/// An external client, like the grader: one TCP connection speaking the
/// rosbridge JSON protocol.
pub struct Client {
    stream: TcpStream,
    reader: BufReader<TcpStream>,
    next_id: u64,
    /// Everything received that wasn't the response being waited on.
    pub inbox: Vec<Json>,
}

impl Client {
    pub fn connect(addr: SocketAddr) -> Self {
        let stream = TcpStream::connect(addr).expect("connect to test server");
        stream.set_read_timeout(Some(Duration::from_secs(15))).unwrap();
        let reader = BufReader::new(stream.try_clone().unwrap());
        Client { stream, reader, next_id: 0, inbox: vec![] }
    }

    pub fn send(&mut self, msg: &Json) {
        writeln!(self.stream, "{}", msg).expect("send line");
        self.stream.flush().expect("flush");
    }

    pub fn subscribe(&mut self, topic: &str) {
        self.send(&Json::obj(vec![("op", Json::String("subscribe".into())), ("topic", Json::String(topic.into())), ("type", Json::String("x".into()))]));
    }

    fn recv(&mut self) -> Option<Json> {
        let mut line = String::new();
        match self.reader.read_line(&mut line) {
            Ok(n) if n > 0 => Some(json::parse(line.trim_end()).expect("valid json line from server")),
            Ok(_) => panic!("connection closed"),
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => None,
            Err(e) => panic!("unexpected read error: {}", e),
        }
    }

    /// Calls a service and returns its `service_response`, keeping every
    /// other message received meanwhile in `inbox`, in order.
    pub fn call(&mut self, service: &str, args: Json) -> Json {
        self.next_id += 1;
        let id = format!("test-{}", self.next_id);
        self.send(&Json::obj(vec![
            ("op", Json::String("call_service".into())),
            ("service", Json::String(service.into())),
            ("id", Json::String(id.clone())),
            ("args", args),
        ]));
        loop {
            let message = self.recv().expect("service response timed out");
            if message.get("op").and_then(Json::as_str) == Some("service_response") && message.get("id").and_then(Json::as_str) == Some(&id) {
                return message;
            }
            self.inbox.push(message);
        }
    }

    /// Collects messages into `inbox` for `duration`.
    pub fn listen(&mut self, duration: Duration) {
        let deadline = Instant::now() + duration;
        self.stream.set_read_timeout(Some(Duration::from_millis(50))).unwrap();
        while Instant::now() < deadline {
            if let Some(message) = self.recv() {
                self.inbox.push(message);
            }
        }
        self.stream.set_read_timeout(Some(Duration::from_secs(15))).unwrap();
    }

    /// The payloads published on `topic` so far, in order; clears `inbox`.
    pub fn take(&mut self, topic: &str) -> Vec<Json> {
        let inbox = std::mem::take(&mut self.inbox);
        inbox
            .into_iter()
            .filter(|m| m.get("op").and_then(Json::as_str) == Some("publish") && m.get("topic").and_then(Json::as_str) == Some(topic))
            .filter_map(|m| m.get("msg").cloned())
            .collect()
    }

    /// Every topic published so far, in order; clears `inbox`.
    pub fn take_topics(&mut self) -> Vec<String> {
        std::mem::take(&mut self.inbox)
            .into_iter()
            .filter(|m| m.get("op").and_then(Json::as_str) == Some("publish"))
            .filter_map(|m| m.get("topic").and_then(Json::as_str).map(String::from))
            .collect()
    }
}

pub fn args(text: &str) -> Json {
    json::parse(text).expect("valid test args")
}

pub fn succeeded(response: &Json) -> bool {
    response.get("result").and_then(Json::as_bool) == Some(true)
}

pub fn values(response: &Json) -> &Json {
    response.get("values").expect("response has values")
}

pub fn numbers(value: &Json) -> Vec<f64> {
    value.as_array().expect("array").iter().map(|v| v.as_f64().expect("number")).collect()
}
