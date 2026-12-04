use crate::base64;
use crate::json::Json;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

pub const EXTERNAL_ROBOT: &str = "external_robot";
const MAX_MESSAGE: usize = 64 << 20;
const MAX_HANDSHAKE_LINES: usize = 64;

const CONTINUATION: u8 = 0x0;
const TEXT: u8 = 0x1;
const BINARY: u8 = 0x2;
const CLOSE: u8 = 0x8;
const PING: u8 = 0x9;
const PONG: u8 = 0xA;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Endpoint {
    pub host: String,
    pub port: u16,
}

impl Endpoint {
    pub fn from_json(value: &Json) -> Result<Endpoint, String> {
        let host = value.get("host").and_then(Json::as_str).map(str::trim).unwrap_or("");
        let valid_host = !host.is_empty() && host.len() <= 253 && host.bytes().all(|byte| byte.is_ascii_alphanumeric() || b".-:_".contains(&byte));
        if !valid_host {
            return Err("'host' must be an IP address or domain name".into());
        }
        let port = value.get("port").and_then(Json::as_f64).filter(|port| port.fract() == 0.0 && (1.0..=65535.0).contains(port));
        let Some(port) = port else { return Err("'port' must be an integer from 1 to 65535".into()) };
        Ok(Endpoint { host: host.to_string(), port: port as u16 })
    }

    pub fn to_json(&self) -> Json {
        Json::obj(vec![("host", Json::String(self.host.clone())), ("port", Json::Number(self.port as f64))])
    }

    pub fn url(&self) -> String {
        if self.host.contains(':') {
            format!("ws://[{}]:{}/", self.host, self.port)
        } else {
            format!("ws://{}:{}/", self.host, self.port)
        }
    }

    fn authority(&self) -> String {
        if self.host.contains(':') {
            format!("[{}]:{}", self.host, self.port)
        } else {
            format!("{}:{}", self.host, self.port)
        }
    }
}

#[derive(Clone)]
pub struct WebSocketWriter {
    stream: Arc<Mutex<TcpStream>>,
}

pub struct WebSocket {
    reader: BufReader<TcpStream>,
    writer: WebSocketWriter,
}

impl WebSocket {
    pub fn connect(endpoint: &Endpoint, timeout: Duration) -> Result<WebSocket, String> {
        let unreachable = |error: std::io::Error| format!("could not reach {}: {}", endpoint.url(), error);
        let addresses = (endpoint.host.as_str(), endpoint.port).to_socket_addrs().map_err(unreachable)?;
        let mut last_error = format!("could not resolve {}", endpoint.host);
        for address in addresses {
            match TcpStream::connect_timeout(&address, timeout) {
                Ok(stream) => return WebSocket::handshake(stream, endpoint, timeout),
                Err(error) => last_error = unreachable(error),
            }
        }
        Err(last_error)
    }

    fn handshake(stream: TcpStream, endpoint: &Endpoint, timeout: Duration) -> Result<WebSocket, String> {
        let io = |error: std::io::Error| format!("{}: {}", endpoint.url(), error);
        stream.set_read_timeout(Some(timeout)).map_err(io)?;
        stream.set_write_timeout(Some(timeout)).map_err(io)?;
        let _ = stream.set_nodelay(true);
        let key = base64::encode(&[mask_key(), mask_key(), mask_key(), mask_key()].concat());
        let request = format!(
            "GET / HTTP/1.1\r\nHost: {}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {}\r\nSec-WebSocket-Version: 13\r\n\r\n",
            endpoint.authority(),
            key
        );
        let mut writer = stream.try_clone().map_err(io)?;
        writer.write_all(request.as_bytes()).map_err(io)?;
        let mut reader = BufReader::new(stream);
        let mut status = String::new();
        reader.read_line(&mut status).map_err(io)?;
        if status.split_whitespace().nth(1) != Some("101") {
            return Err(format!("{} refused the WebSocket upgrade: {}", endpoint.url(), status.trim()));
        }
        for _ in 0..MAX_HANDSHAKE_LINES {
            let mut line = String::new();
            if reader.read_line(&mut line).map_err(io)? == 0 || line.trim().is_empty() {
                return Ok(WebSocket { reader, writer: WebSocketWriter { stream: Arc::new(Mutex::new(writer)) } });
            }
        }
        Err(format!("{} sent an oversized handshake", endpoint.url()))
    }

    pub fn writer(&self) -> WebSocketWriter {
        self.writer.clone()
    }

    pub fn set_read_timeout(&self, timeout: Option<Duration>) {
        let _ = self.reader.get_ref().set_read_timeout(timeout);
    }

    pub fn send_text(&self, text: &str) -> Result<(), String> {
        self.writer.send_text(text)
    }

    pub fn read_text(&mut self) -> Result<String, String> {
        let mut message = Vec::new();
        loop {
            let (fin, opcode, payload) = self.read_frame()?;
            match opcode {
                PING => self.writer.send_frame(PONG, &payload)?,
                PONG => {}
                CLOSE => return Err("the server closed the WebSocket".into()),
                TEXT | BINARY | CONTINUATION => {
                    message.extend_from_slice(&payload);
                    if message.len() > MAX_MESSAGE {
                        return Err("WebSocket message is too large".into());
                    }
                    if fin {
                        return String::from_utf8(message).map_err(|_| "WebSocket message is not UTF-8".to_string());
                    }
                }
                other => return Err(format!("unknown WebSocket opcode {other}")),
            }
        }
    }

    fn read_frame(&mut self) -> Result<(bool, u8, Vec<u8>), String> {
        let mut head = [0u8; 2];
        self.read_exact(&mut head)?;
        let length = match head[1] & 0x7f {
            126 => {
                let mut bytes = [0u8; 2];
                self.read_exact(&mut bytes)?;
                u16::from_be_bytes(bytes) as usize
            }
            127 => {
                let mut bytes = [0u8; 8];
                self.read_exact(&mut bytes)?;
                usize::try_from(u64::from_be_bytes(bytes)).unwrap_or(usize::MAX)
            }
            short => short as usize,
        };
        if length > MAX_MESSAGE {
            return Err("WebSocket frame is too large".into());
        }
        let mut mask = [0u8; 4];
        if head[1] & 0x80 != 0 {
            self.read_exact(&mut mask)?;
        }
        let mut payload = vec![0u8; length];
        self.read_exact(&mut payload)?;
        apply_mask(&mut payload, mask);
        Ok((head[0] & 0x80 != 0, head[0] & 0x0f, payload))
    }

    fn read_exact(&mut self, buffer: &mut [u8]) -> Result<(), String> {
        self.reader.read_exact(buffer).map_err(|error| match error.kind() {
            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut => "timed out waiting for the server".to_string(),
            std::io::ErrorKind::UnexpectedEof => "the server closed the connection".to_string(),
            _ => error.to_string(),
        })
    }

    pub fn close(self) {
        self.writer.close();
    }
}

impl WebSocketWriter {
    pub fn send_text(&self, text: &str) -> Result<(), String> {
        self.send_frame(TEXT, text.as_bytes())
    }

    pub fn close(&self) {
        let _ = self.send_frame(CLOSE, &1000u16.to_be_bytes());
        if let Ok(stream) = self.stream.lock() {
            let _ = stream.shutdown(Shutdown::Both);
        }
    }

    fn send_frame(&self, opcode: u8, payload: &[u8]) -> Result<(), String> {
        let frame = masked_frame(opcode, payload, mask_key());
        let mut stream = self.stream.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
        stream.write_all(&frame).and_then(|_| stream.flush()).map_err(|error| error.to_string())
    }
}

pub fn masked_frame(opcode: u8, payload: &[u8], mask: [u8; 4]) -> Vec<u8> {
    let mut frame = vec![0x80 | opcode];
    match payload.len() {
        length if length <= 125 => frame.push(0x80 | length as u8),
        length if length <= u16::MAX as usize => {
            frame.push(0x80 | 126);
            frame.extend_from_slice(&(length as u16).to_be_bytes());
        }
        length => {
            frame.push(0x80 | 127);
            frame.extend_from_slice(&(length as u64).to_be_bytes());
        }
    }
    frame.extend_from_slice(&mask);
    let start = frame.len();
    frame.extend_from_slice(payload);
    apply_mask(&mut frame[start..], mask);
    frame
}

fn apply_mask(payload: &mut [u8], mask: [u8; 4]) {
    if mask != [0; 4] {
        payload.iter_mut().enumerate().for_each(|(index, byte)| *byte ^= mask[index % 4]);
    }
}

fn mask_key() -> [u8; 4] {
    static COUNTER: AtomicU64 = AtomicU64::new(0x9e37_79b9_7f4a_7c15);
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).map(|elapsed| elapsed.as_nanos() as u64).unwrap_or(0);
    let mixed = (nanos ^ COUNTER.fetch_add(0x9e37_79b9_7f4a_7c15, Ordering::Relaxed)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    let bytes = (mixed ^ (mixed >> 31)).to_le_bytes();
    [bytes[0], bytes[1], bytes[2], bytes[3]]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    #[test]
    fn endpoints_need_a_host_and_a_valid_port() {
        let endpoint = Endpoint::from_json(&parse(r#"{"host":" 192.168.1.7 ","port":5005}"#).unwrap()).unwrap();
        assert_eq!(endpoint, Endpoint { host: "192.168.1.7".into(), port: 5005 });
        assert_eq!(endpoint.url(), "ws://192.168.1.7:5005/");
        assert_eq!(Endpoint::from_json(&endpoint.to_json()), Ok(endpoint));
        assert_eq!(Endpoint::from_json(&parse(r#"{"host":"::1","port":9090}"#).unwrap()).unwrap().url(), "ws://[::1]:9090/");
        for bad in [r#"{"host":"","port":5005}"#, r#"{"host":"a b","port":5005}"#, r#"{"host":"mbot","port":0}"#, r#"{"host":"mbot","port":5005.5}"#, r#"{"host":"mbot"}"#, "null"] {
            assert!(Endpoint::from_json(&parse(bad).unwrap()).is_err(), "{bad}");
        }
    }

    #[test]
    fn client_frames_are_masked_with_the_right_length_encoding() {
        let mask = [1, 2, 3, 4];
        let frame = masked_frame(TEXT, b"hi", mask);
        assert_eq!(frame, vec![0x81, 0x82, 1, 2, 3, 4, b'h' ^ 1, b'i' ^ 2]);
        let medium = masked_frame(TEXT, &[0; 300], mask);
        assert_eq!(&medium[..4], &[0x81, 0xfe, 0x01, 0x2c]);
        assert_eq!(medium.len(), 4 + 4 + 300);
        let large = masked_frame(TEXT, &vec![0; 70000], mask);
        assert_eq!(&large[..2], &[0x81, 0xff]);
        assert_eq!(u64::from_be_bytes(large[2..10].try_into().unwrap()), 70000);
    }
}
