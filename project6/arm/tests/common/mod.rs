#![allow(dead_code)]

pub mod fake_websocket;

use std::io::{BufRead, BufReader, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use urdf_fk::broker::Broker;
use urdf_fk::json::{self, Json};
use urdf_fk::nodes::{param_server_node, robot_state_publisher_node, robot_world_state_publisher_node};
use urdf_fk::server::serve;

pub fn start_broker() -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral port");
    let addr = listener.local_addr().unwrap();
    thread::spawn(move || serve(listener, Arc::new(Broker::new())));
    addr
}

pub fn start_runtime() -> SocketAddr {
    let addr = start_broker();
    let server = addr.to_string();
    for node in [param_server_node::run, robot_state_publisher_node::run, robot_world_state_publisher_node::run] {
        let server = server.clone();
        thread::spawn(move || node(&server));
    }
    wait_for_services(addr, &["/param_server/set_param", "/param_server/get_param"]);
    addr
}

pub fn wait_for_services(addr: SocketAddr, services: &[&str]) {
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut client = Client::connect(addr);
    for service in services {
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

pub struct Client {
    stream: TcpStream,
    reader: BufReader<TcpStream>,
    next_id: u64,
    partial_line: Vec<u8>,
    pub inbox: Vec<Json>,
}

impl Client {
    pub fn connect(addr: SocketAddr) -> Self {
        let stream = TcpStream::connect(addr).expect("connect to test server");
        stream.set_read_timeout(Some(Duration::from_secs(15))).unwrap();
        let reader = BufReader::new(stream.try_clone().unwrap());
        Client { stream, reader, next_id: 0, partial_line: Vec::new(), inbox: vec![] }
    }

    pub fn send(&mut self, msg: &Json) {
        self.stream.write_all(format!("{}\n", msg).as_bytes()).expect("send line");
        self.stream.flush().expect("flush");
    }

    pub fn peer_addr(&self) -> SocketAddr {
        self.stream.peer_addr().unwrap()
    }

    pub fn advertise(&mut self, topic: &str) {
        self.send(&Json::obj(vec![("op", Json::String("advertise".into())), ("topic", Json::String(topic.into())), ("type", Json::String("x".into()))]));
    }

    pub fn publish(&mut self, topic: &str, msg: Json) {
        self.send(&Json::obj(vec![("op", Json::String("publish".into())), ("topic", Json::String(topic.into())), ("msg", msg)]));
    }

    pub fn subscribe(&mut self, topic: &str) {
        self.send(&Json::obj(vec![("op", Json::String("subscribe".into())), ("topic", Json::String(topic.into())), ("type", Json::String("x".into()))]));
    }

    fn recv(&mut self) -> Option<Json> {
        match self.reader.read_until(b'\n', &mut self.partial_line) {
            Ok(0) => panic!("connection closed"),
            Ok(_) if self.partial_line.ends_with(b"\n") => {
                let line = String::from_utf8(std::mem::take(&mut self.partial_line)).expect("utf-8 line from server");
                Some(json::parse(line.trim_end()).expect("valid json line from server"))
            }
            Ok(_) => None,
            Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => None,
            Err(e) => panic!("unexpected read error: {}", e),
        }
    }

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

    pub fn take(&mut self, topic: &str) -> Vec<Json> {
        let inbox = std::mem::take(&mut self.inbox);
        inbox
            .into_iter()
            .filter(|m| m.get("op").and_then(Json::as_str) == Some("publish") && m.get("topic").and_then(Json::as_str) == Some(topic))
            .filter_map(|m| m.get("msg").cloned())
            .collect()
    }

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

pub fn set_description(client: &mut Client, value: Json) -> u64 {
    let response = client.call("/param_server/set_param", Json::obj(vec![("name", Json::String("robot_description".into())), ("value", value)]));
    assert!(succeeded(&response), "set_param failed: {response}");
    values(&response).get("version").and_then(Json::as_f64).expect("version") as u64
}

pub fn wait_for_status(client: &mut Client, version: u64) -> Json {
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        let response = client.call("/param_server/get_param", args(r#"{"name":"/robot_state_publisher/description_status"}"#));
        let status = values(&response).get("value").cloned().unwrap_or(Json::Null);
        if status.get("version").and_then(Json::as_f64).map_or(false, |seen| seen as u64 >= version) {
            return status;
        }
        assert!(Instant::now() < deadline, "no description status for version {version} within 2 s");
        thread::sleep(Duration::from_millis(20));
    }
}

pub fn load_robot(client: &mut Client, urdf: &str) -> Json {
    let version = set_description(client, Json::String(urdf.into()));
    wait_for_status(client, version)
}

pub fn next_published(client: &mut Client, topic: &str) -> Json {
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        if let Some(message) = client.take(topic).pop() {
            return message;
        }
        assert!(Instant::now() < deadline, "nothing published on {topic}");
        client.listen(Duration::from_millis(20));
    }
}

pub fn robot_urdf() -> String {
    std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/robots/rx200/rx200.urdf")).expect("rx200.urdf")
}

pub fn publish_joint_states(client: &mut Client, sec: f64, joints: &[(&str, f64)]) {
    client.advertise("/joint_states");
    let names = joints.iter().map(|(name, _)| Json::String(name.to_string())).collect();
    let positions = joints.iter().map(|(_, q)| Json::Number(*q)).collect();
    client.publish(
        "/joint_states",
        Json::obj(vec![
            ("header", Json::obj(vec![("stamp", Json::obj(vec![("sec", Json::Number(sec)), ("nanosec", Json::Number(42.0))])), ("frame_id", Json::String(String::new()))])),
            ("name", Json::Array(names)),
            ("position", Json::Array(positions)),
        ]),
    );
}

pub fn stamp_sec(message: &Json) -> Option<f64> {
    message.get("transforms")?.as_array()?.first()?.get("header")?.get("stamp")?.get("sec")?.as_f64()
}

pub fn next_with_stamp(client: &mut Client, topic: &str, sec: f64) -> Json {
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        if let Some(message) = client.take(topic).into_iter().rev().find(|message| stamp_sec(message) == Some(sec)) {
            return message;
        }
        assert!(Instant::now() < deadline, "no {topic} with stamp {sec}");
        client.listen(Duration::from_millis(20));
    }
}

pub fn world_matrices(message: &Json) -> Vec<(String, Vec<f64>)> {
    message
        .get("transforms")
        .and_then(Json::as_array)
        .expect("transforms")
        .iter()
        .map(|entry| {
            let matrix = entry.get("matrix").unwrap().as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
            (entry.get("child_frame_id").unwrap().as_str().unwrap().to_string(), matrix)
        })
        .collect()
}
