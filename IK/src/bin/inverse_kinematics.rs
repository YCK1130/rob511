use robot_ik::nodes::inverse_kinematics_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("inverse_kinematics connecting to {}", ADDR);
    inverse_kinematics_node::run(ADDR);
}
