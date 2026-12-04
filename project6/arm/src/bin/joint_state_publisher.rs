use urdf_fk::nodes::joint_state_publisher_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("joint_state_publisher connecting to {}", ADDR);
    joint_state_publisher_node::run(ADDR);
}
