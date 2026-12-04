use motion_planning::nodes::path_planner_2d_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("path_planner_2d connecting to {}", ADDR);
    path_planner_2d_node::run(ADDR);
}
