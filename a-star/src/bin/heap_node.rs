use astar_project::nodes::heap_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    println!("heap_node connecting to {}", ADDR);
    heap_node::run(ADDR);
}
