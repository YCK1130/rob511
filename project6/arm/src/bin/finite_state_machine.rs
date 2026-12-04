use urdf_fk::nodes::finite_state_machine_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("finite_state_machine connecting to {}", ADDR);
    finite_state_machine_node::run(ADDR);
}
