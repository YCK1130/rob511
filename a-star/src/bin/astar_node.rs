use astar_project::nodes::planner_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("astar_node connecting to {}", ADDR);
    planner_node::run(ADDR);
}
