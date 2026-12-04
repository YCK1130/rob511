use motion_planning::nodes::motion_planner_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("motion_planner connecting to {}", ADDR);
    motion_planner_node::run(ADDR);
}
