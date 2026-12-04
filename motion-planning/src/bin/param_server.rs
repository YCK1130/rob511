use motion_planning::nodes::param_server_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("param_server connecting to {}", ADDR);
    param_server_node::run(ADDR);
}
