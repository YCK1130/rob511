use urdf_fk::nodes::mbot_bridge_client_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("mbot_bridge_client connecting to {}", ADDR);
    mbot_bridge_client_node::run(ADDR);
}
