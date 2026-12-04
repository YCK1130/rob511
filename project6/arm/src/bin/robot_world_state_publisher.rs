use urdf_fk::nodes::robot_world_state_publisher_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("robot_world_state_publisher connecting to {}", ADDR);
    robot_world_state_publisher_node::run(ADDR);
}
