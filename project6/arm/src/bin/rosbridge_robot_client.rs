use urdf_fk::nodes::rosbridge_robot_client_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("rosbridge_robot_client connecting to {}", ADDR);
    rosbridge_robot_client_node::run(ADDR);
}
