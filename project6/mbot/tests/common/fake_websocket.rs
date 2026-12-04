use std::io::{BufRead, BufReader, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use urdf_fk::json::{self, Json};

type Reply = dyn Fn(&Json) -> Vec<Json> + Send + Sync;

pub struct FakeWebSocketServer {
    pub addr: SocketAddr,
    received: Arc<Mutex<Vec<Json>>>,
    peers: Arc<Mutex<Vec<TcpStream>>>,
}

impl FakeWebSocketServer {
    pub fn start(reply: impl Fn(&Json) -> Vec<Json> + Send + Sync + 'static) -> FakeWebSocketServer {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let received = Arc::new(Mutex::new(vec![]));
        let peers = Arc::new(Mutex::new(vec![]));
        let reply: Arc<Reply> = Arc::new(reply);
        let (shared_received, shared_peers) = (received.clone(), peers.clone());
        thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                let (received, peers, reply) = (shared_received.clone(), shared_peers.clone(), reply.clone());
                thread::spawn(move || serve_peer(stream, received, peers, reply));
            }
        });
        FakeWebSocketServer { addr, received, peers }
    }

    pub fn endpoint(&self) -> Json {
        Json::obj(vec![("host", Json::String("127.0.0.1".into())), ("port", Json::Number(self.addr.port() as f64))])
    }

    pub fn push(&self, message: &Json) {
        let mut peers = self.peers.lock().unwrap();
        peers.retain_mut(|peer| peer.write_all(&server_frame(&message.to_string())).is_ok());
    }

    pub fn wait_for(&self, what: &str, matches: impl Fn(&Json) -> bool) -> Json {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            if let Some(found) = self.received.lock().unwrap().iter().find(|message| matches(message)) {
                return found.clone();
            }
            assert!(Instant::now() < deadline, "the fake server never received {what}");
            thread::sleep(Duration::from_millis(10));
        }
    }

    pub fn count(&self, matches: impl Fn(&Json) -> bool) -> usize {
        self.received.lock().unwrap().iter().filter(|message| matches(message)).count()
    }
}

pub fn field<'a>(message: &'a Json, name: &str) -> Option<&'a str> {
    message.get(name).and_then(Json::as_str)
}

fn serve_peer(stream: TcpStream, received: Arc<Mutex<Vec<Json>>>, peers: Arc<Mutex<Vec<TcpStream>>>, reply: Arc<Reply>) {
    let mut reader = BufReader::new(stream.try_clone().unwrap());
    let mut writer = stream;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            return;
        }
        if line.trim().is_empty() {
            break;
        }
    }
    writer.write_all(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: test\r\n\r\n").unwrap();
    peers.lock().unwrap().push(writer.try_clone().unwrap());
    while let Some(text) = read_client_text(&mut reader) {
        let Ok(message) = json::parse(&text) else { continue };
        received.lock().unwrap().push(message.clone());
        for answer in reply(&message) {
            if writer.write_all(&server_frame(&answer.to_string())).is_err() {
                return;
            }
        }
    }
}

fn read_client_text(reader: &mut BufReader<TcpStream>) -> Option<String> {
    let mut head = [0u8; 2];
    reader.read_exact(&mut head).ok()?;
    assert!(head[1] & 0x80 != 0, "client frames must be masked");
    let length = match head[1] & 0x7f {
        126 => {
            let mut bytes = [0u8; 2];
            reader.read_exact(&mut bytes).ok()?;
            u16::from_be_bytes(bytes) as usize
        }
        127 => {
            let mut bytes = [0u8; 8];
            reader.read_exact(&mut bytes).ok()?;
            u64::from_be_bytes(bytes) as usize
        }
        short => short as usize,
    };
    let mut mask = [0u8; 4];
    reader.read_exact(&mut mask).ok()?;
    let mut payload = vec![0u8; length];
    reader.read_exact(&mut payload).ok()?;
    payload.iter_mut().enumerate().for_each(|(index, byte)| *byte ^= mask[index % 4]);
    match head[0] & 0x0f {
        0x1 => String::from_utf8(payload).ok(),
        _ => None,
    }
}

fn server_frame(text: &str) -> Vec<u8> {
    let payload = text.as_bytes();
    let mut frame = vec![0x81u8];
    match payload.len() {
        length if length <= 125 => frame.push(length as u8),
        length if length <= u16::MAX as usize => {
            frame.push(126);
            frame.extend_from_slice(&(length as u16).to_be_bytes());
        }
        length => {
            frame.push(127);
            frame.extend_from_slice(&(length as u64).to_be_bytes());
        }
    }
    frame.extend_from_slice(payload);
    frame
}
