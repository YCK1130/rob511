use motion_planning::demo_recording::{record_arm, record_plane};
use std::fs;
use std::path::Path;

const SEED: u64 = 2;

fn main() {
    let mut args = std::env::args().skip(1);
    let directory = args.next().unwrap_or_else(|| "demo".into());
    let seed = args.next().and_then(|text| text.parse().ok()).unwrap_or(SEED);
    fs::create_dir_all(&directory).expect("create the demo directory");
    for (name, recording) in [("rrt_connect_2d.json", record_plane(seed)), ("arm_plan.json", record_arm(seed))] {
        let path = Path::new(&directory).join(name);
        fs::write(&path, format!("{}\n", recording)).expect("write the demo recording");
        println!("wrote {}", path.display());
    }
}
