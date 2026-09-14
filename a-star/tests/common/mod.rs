#![allow(dead_code)]

use astar_project::broker::Broker;
use astar_project::json::{self, Json};
use astar_project::nodes::{heap_node, planner_node};
use astar_project::server::serve;
use std::io::{BufRead, BufReader, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

/// Spawns a fresh server bound to an OS-assigned port so tests never
/// collide with each other or with the fixed 9095 used by `make run`.
pub fn start_server() -> SocketAddr {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral port");
    let addr = listener.local_addr().unwrap();
    let broker = Arc::new(Broker::new());
    thread::spawn(move || serve(listener, broker));

    let node_addr = addr;
    thread::spawn(move || planner_node::run(&node_addr.to_string()));
    let heap_addr = addr;
    thread::spawn(move || heap_node::run(&heap_addr.to_string()));
    wait_for_nodes(addr);
    addr
}

fn wait_for_nodes(addr: SocketAddr) {
    let deadline = std::time::Instant::now() + Duration::from_secs(3);
    while std::time::Instant::now() < deadline {
        if let Ok(mut stream) = TcpStream::connect(addr) {
            let mut reader = BufReader::new(stream.try_clone().unwrap());
            let mut ready = true;
            for (service, id) in [
                ("/plan_path", "__planner_ready__"),
                ("/heapify", "__heap_ready__"),
            ] {
                let request = call_service(service, id, Json::Object(vec![]));
                writeln!(stream, "{}", request).unwrap();
                stream.flush().unwrap();
                let mut response = String::new();
                if reader.read_line(&mut response).unwrap_or(0) == 0
                    || json::parse(response.trim_end()).is_err()
                {
                    ready = false;
                    break;
                }
            }
            if ready {
                return;
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
    panic!("service nodes did not advertise in time");
}

pub struct Client {
    stream: TcpStream,
    reader: BufReader<TcpStream>,
}

impl Client {
    pub fn connect(addr: SocketAddr) -> Self {
        let stream = TcpStream::connect(addr).expect("connect to test server");
        stream
            .set_read_timeout(Some(Duration::from_secs(15)))
            .unwrap();
        let reader = BufReader::new(stream.try_clone().unwrap());
        Client { stream, reader }
    }

    pub fn send(&mut self, msg: &Json) {
        writeln!(self.stream, "{}", msg).expect("send line");
        self.stream.flush().expect("flush");
    }

    pub fn send_raw(&mut self, raw: &str) {
        writeln!(self.stream, "{}", raw).expect("send raw line");
        self.stream.flush().expect("flush");
    }

    pub fn recv(&mut self) -> Json {
        let mut line = String::new();
        let n = self.reader.read_line(&mut line).expect("read line");
        assert!(n > 0, "connection closed before a line was received");
        json::parse(line.trim_end()).expect("valid json line from server")
    }

    /// Like `recv`, but returns None on timeout instead of panicking —
    /// used to assert something was *not* sent (e.g. no /path on failure).
    pub fn try_recv(&mut self, timeout: Duration) -> Option<Json> {
        self.stream.set_read_timeout(Some(timeout)).unwrap();
        let mut line = String::new();
        let result = self.reader.read_line(&mut line);
        self.stream
            .set_read_timeout(Some(Duration::from_secs(15)))
            .unwrap();
        match result {
            Ok(0) => None,
            Ok(_) => Some(json::parse(line.trim_end()).expect("valid json line from server")),
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                None
            }
            Err(e) => panic!("unexpected read error: {}", e),
        }
    }
}

pub fn subscribe(topic: &str) -> Json {
    Json::obj(vec![
        ("op", Json::String("subscribe".into())),
        ("topic", Json::String(topic.into())),
        ("type", Json::String("x".into())),
    ])
}

pub fn advertise(topic: &str) -> Json {
    Json::obj(vec![
        ("op", Json::String("advertise".into())),
        ("topic", Json::String(topic.into())),
        ("type", Json::String("x".into())),
    ])
}

pub fn unadvertise(topic: &str) -> Json {
    Json::obj(vec![
        ("op", Json::String("unadvertise".into())),
        ("topic", Json::String(topic.into())),
    ])
}

pub fn publish(topic: &str, msg: Json) -> Json {
    Json::obj(vec![
        ("op", Json::String("publish".into())),
        ("topic", Json::String(topic.into())),
        ("msg", msg),
    ])
}

pub fn call_service(service: &str, id: &str, args: Json) -> Json {
    Json::obj(vec![
        ("op", Json::String("call_service".into())),
        ("service", Json::String(service.into())),
        ("id", Json::String(id.into())),
        ("args", args),
    ])
}

pub fn register_node(node_id: &str, timeout_ms: f64) -> Json {
    Json::obj(vec![
        ("op", Json::String("register_node".into())),
        ("node_id", Json::String(node_id.into())),
        ("heartbeat_timeout_ms", Json::Number(timeout_ms)),
    ])
}

pub fn shutdown_node(node_id: &str) -> Json {
    Json::obj(vec![
        ("op", Json::String("shutdown_node".into())),
        ("node_id", Json::String(node_id.into())),
    ])
}

pub fn pose(x: f64, y: f64) -> Json {
    Json::obj(vec![
        (
            "header",
            Json::obj(vec![("frame_id", Json::String("map".into()))]),
        ),
        (
            "pose",
            Json::obj(vec![
                (
                    "position",
                    Json::obj(vec![
                        ("x", Json::Number(x)),
                        ("y", Json::Number(y)),
                        ("z", Json::Number(0.0)),
                    ]),
                ),
                (
                    "orientation",
                    Json::obj(vec![
                        ("x", Json::Number(0.0)),
                        ("y", Json::Number(0.0)),
                        ("z", Json::Number(0.0)),
                        ("w", Json::Number(1.0)),
                    ]),
                ),
            ]),
        ),
    ])
}

/// Builds an OccupancyGrid-like message. `data` is row-major, `y*width+x`.
pub fn map_msg(
    resolution: f64,
    width: i64,
    height: i64,
    origin_x: f64,
    origin_y: f64,
    data: &[i64],
) -> Json {
    Json::obj(vec![
        (
            "header",
            Json::obj(vec![("frame_id", Json::String("map".into()))]),
        ),
        (
            "info",
            Json::obj(vec![
                ("resolution", Json::Number(resolution)),
                ("width", Json::Number(width as f64)),
                ("height", Json::Number(height as f64)),
                (
                    "origin",
                    Json::obj(vec![
                        (
                            "position",
                            Json::obj(vec![
                                ("x", Json::Number(origin_x)),
                                ("y", Json::Number(origin_y)),
                                ("z", Json::Number(0.0)),
                            ]),
                        ),
                        (
                            "orientation",
                            Json::obj(vec![
                                ("x", Json::Number(0.0)),
                                ("y", Json::Number(0.0)),
                                ("z", Json::Number(0.0)),
                                ("w", Json::Number(1.0)),
                            ]),
                        ),
                    ]),
                ),
            ]),
        ),
        (
            "data",
            Json::Array(data.iter().map(|&v| Json::Number(v as f64)).collect()),
        ),
    ])
}

/// The demo corridor map used across tests: 5x5, resolution 1.0, origin at
/// (0,0), an obstacle column at x=2 with a gap at y=2.
pub fn corridor_map_msg() -> Json {
    #[rustfmt::skip]
    let data: [i64; 25] = [
        0, 0,   0, 0, 0,
        0, 0, 100, 0, 0,
        0, 0,   0, 0, 0,
        0, 0, 100, 0, 0,
        0, 0,   0, 0, 0,
    ];
    map_msg(1.0, 5, 5, 0.0, 0.0, &data)
}

pub fn publish_corridor_map(client: &mut Client) {
    publish_map(client, corridor_map_msg());
}

/// Publishes `msg` on `/map` and blocks until the server has fully applied
/// it, using a same-connection call_service round-trip as a barrier: the
/// server processes one connection's lines strictly in order, so getting a
/// response to the barrier call proves the preceding publish already ran
/// (and, since it went through the same Mutex-guarded broker state, is
/// visible to every other connection from this point on).
pub fn publish_map(client: &mut Client, msg: Json) {
    client.send(&advertise("/map"));
    client.send(&publish("/map", msg));
    client.send(&call_service(
        "/heapify",
        "__map_publish_barrier__",
        Json::obj(vec![("values", Json::Array(vec![]))]),
    ));
    let resp = client.recv();
    assert_eq!(
        resp.get("id").and_then(|v| v.as_str()),
        Some("__map_publish_barrier__")
    );
    // The server has forwarded the map by this point; give the independent
    // node's reader a chance to consume that already-buffered message.
    thread::sleep(Duration::from_millis(10));
}
