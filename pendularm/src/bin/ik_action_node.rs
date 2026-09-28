use pendularm::nodes::ik_action_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("ik_action_node connecting to {}", ADDR);
    ik_action_node::run(ADDR);
}
