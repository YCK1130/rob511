use pendularm::nodes::ik_trial_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("ik_trial_node connecting to {}", ADDR);
    ik_trial_node::run(ADDR);
}
