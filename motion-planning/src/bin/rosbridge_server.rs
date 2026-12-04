use std::net::TcpListener;
use std::sync::Arc;
use motion_planning::broker::Broker;
use motion_planning::server::serve;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    let listener = TcpListener::bind(ADDR).expect("failed to bind 127.0.0.1:9095");
    println!("rosbridge_server listening on {}", ADDR);
    serve(listener, Arc::new(Broker::new()));
}
