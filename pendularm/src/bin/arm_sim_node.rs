use pendularm::nodes::arm_sim_node;

const ADDR: &str = "127.0.0.1:9095";

fn main() {
    // `ARM_SIM_LINKS` picks a 2- or 3-link arm; anything else means 2.
    let links = match std::env::var("ARM_SIM_LINKS").as_deref() {
        Ok("3") => 3,
        _ => 2,
    };
    println!("arm_sim_node ({} links) connecting to {}", links, ADDR);
    arm_sim_node::run(ADDR, links);
}
