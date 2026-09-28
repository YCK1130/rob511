use pendularm::nodes::ik_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("ik_node connecting to {}", ADDR);
    ik_node::run(ADDR);
}
