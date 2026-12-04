use crate::collision::{Scene, Sphere};
use crate::configuration_space::{ConfigurationSpace, Range};
use crate::json::Json;
use crate::plane::{Circle, Rectangle, World};
use crate::random::Xorshift;
use crate::robot_model::{RobotModel, Validity};
use crate::rrt_connect::{rrt_connect, Budget, Outcome, Search, State, Tree};
use crate::transform::Vec3;
use crate::urdf::parse_robot;
use std::f64::consts::PI;
use std::time::{Duration, Instant};

pub const DEMO_ARM: &str = r#"<robot name="demo_arm">
  <link name="base_link"><collision><geometry><box size="0.3 0.3 0.1"/></geometry></collision></link>
  <link name="upper_arm"><collision><origin xyz="0.5 0 0"/><geometry><box size="1.0 0.12 0.12"/></geometry></collision></link>
  <link name="forearm"><collision><origin xyz="0.4 0 0"/><geometry><box size="0.8 0.1 0.1"/></geometry></collision></link>
  <joint name="shoulder" type="revolute"><parent link="base_link"/><child link="upper_arm"/><axis xyz="0 0 1"/><limit lower="-3.1" upper="3.1"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper_arm"/><child link="forearm"/><origin xyz="1.0 0 0"/><axis xyz="0 0 1"/><limit lower="-2.8" upper="2.8"/></joint>
</robot>"#;

const GRID_CELLS: usize = 96;
const TIME_LIMIT: Duration = Duration::from_secs(15);

pub fn plane_world() -> World {
    let mut obstacles: Vec<Circle> = (0..=12)
        .map(|k| 0.25 + 0.5 * k as f64)
        .filter(|y| !(3.4..=4.4).contains(y))
        .map(|y| Circle { center: [4.0, y], radius: 0.3 })
        .collect();
    obstacles.extend([
        Circle { center: [2.0, 1.6], radius: 0.7 },
        Circle { center: [2.2, 4.6], radius: 0.6 },
        Circle { center: [6.4, 2.0], radius: 0.8 },
        Circle { center: [7.6, 4.4], radius: 0.6 },
        Circle { center: [5.6, 5.2], radius: 0.4 },
    ]);
    World { boundary: Rectangle { min: [0.0, 0.0], max: [10.0, 6.0] }, obstacles }
}

pub fn record_plane(seed: u64) -> Json {
    let world = plane_world();
    let (start, goal, step_size) = ([0.8, 1.0], [9.2, 5.0], 0.35);
    let search = rrt_connect(&world, &start, &goal, &budget(5000, step_size), &mut Xorshift::seeded(seed));
    Json::obj(vec![
        ("kind", Json::String("rrt_connect_2d".into())),
        ("seed", Json::Number(seed as f64)),
        (
            "world",
            Json::obj(vec![
                ("boundary", Json::obj(vec![("min", numbers(&world.boundary.min)), ("max", numbers(&world.boundary.max))])),
                (
                    "obstacles",
                    Json::Array(world.obstacles.iter().map(|c| Json::obj(vec![("center", numbers(&c.center)), ("radius", number(c.radius))])).collect()),
                ),
                ("start", numbers(&start)),
                ("goal", numbers(&goal)),
                ("step_size", number(step_size)),
            ]),
        ),
        ("iterations", Json::Number(search.iterations as f64)),
        ("trees", trees_json(&search)),
        ("path", path_json(&search)),
    ])
}

pub fn arm_scene() -> Scene {
    Scene {
        boundary: Rectangle { min: [-2.5, -2.5], max: [2.5, 2.5] },
        spheres: vec![
            Sphere { center: Vec3::new(1.45, 0.35, 0.0), radius: 0.25 },
            Sphere { center: Vec3::new(-0.2, 1.5, 0.0), radius: 0.3 },
            Sphere { center: Vec3::new(-1.3, -0.9, 0.0), radius: 0.3 },
        ],
    }
}

pub fn record_arm(seed: u64) -> Json {
    let model = RobotModel::new(parse_robot(DEMO_ARM).expect("demo arm parses"));
    let scene = arm_scene();
    let space = ConfigurationSpace::new(&model, &scene, false);
    let (start, goal): (State, State) = (vec![-0.4, 0.3], vec![2.3, -0.4]);
    let search = rrt_connect(&space, &start, &goal, &budget(2000, 0.2), &mut Xorshift::seeded(seed));
    let dense = match &search.outcome {
        Outcome::Found(path) => space.densify(path),
        Outcome::NoPath(_) => vec![],
    };
    let boxed: Vec<usize> = (0..model.robot.links.len()).filter(|&link| model.boxes[link].is_some()).collect();
    Json::obj(vec![
        ("kind", Json::String("rrt_connect_arm".into())),
        ("seed", Json::Number(seed as f64)),
        ("robot_description", Json::String(DEMO_ARM.into())),
        (
            "scene",
            Json::obj(vec![
                ("boundary", Json::obj(vec![("min", numbers(&[-2.5, -2.5, -1.0])), ("max", numbers(&[2.5, 2.5, 1.0]))])),
                (
                    "spheres",
                    Json::Array(scene.spheres.iter().map(|s| Json::obj(vec![("center", numbers(&s.center.to_array())), ("radius", number(s.radius))])).collect()),
                ),
            ]),
        ),
        ("joint_names", Json::Array(space.names().into_iter().map(Json::String).collect())),
        ("start", numbers(&start)),
        ("goal", numbers(&goal)),
        ("iterations", Json::Number(search.iterations as f64)),
        ("trees", trees_json(&search)),
        ("path", path_json(&search)),
        ("trajectory", Json::Array(dense.iter().map(|point| numbers(point)).collect())),
        (
            "links",
            Json::Array(
                boxed
                    .iter()
                    .map(|&link| {
                        let aabb = model.boxes[link].unwrap();
                        Json::obj(vec![
                            ("name", Json::String(model.robot.links[link].name.clone())),
                            ("box_min", numbers(&aabb.min.to_array())),
                            ("box_max", numbers(&aabb.max.to_array())),
                        ])
                    })
                    .collect(),
            ),
        ),
        (
            "frames",
            Json::Array(
                dense
                    .iter()
                    .map(|point| {
                        let state = space.robot_state(point);
                        let poses = model.link_poses(&state.joints, &state.base);
                        Json::Array(boxed.iter().map(|&link| numbers(&poses[link].to_column_major())).collect())
                    })
                    .collect(),
            ),
        ),
        ("cspace_grid", cspace_grid(&space)),
    ])
}

fn cspace_grid(space: &ConfigurationSpace) -> Json {
    let ranges: Vec<(f64, f64)> = space
        .coordinates
        .iter()
        .map(|coordinate| match coordinate.range {
            Range::Bounded(lower, upper) => (lower, upper),
            Range::Circular => (-PI, PI),
        })
        .collect();
    let at = |range: (f64, f64), cell: usize| range.0 + (range.1 - range.0) * (cell as f64 + 0.5) / GRID_CELLS as f64;
    let rows: Vec<Json> = (0..GRID_CELLS)
        .map(|row| {
            let cells: String = (0..GRID_CELLS)
                .map(|column| if space.validity(&[at(ranges[0], column), at(ranges[1], row)]) == Validity::Valid { '0' } else { '1' })
                .collect();
            Json::String(cells)
        })
        .collect();
    Json::obj(vec![
        ("cells", Json::Number(GRID_CELLS as f64)),
        ("x_range", numbers(&[ranges[0].0, ranges[0].1])),
        ("y_range", numbers(&[ranges[1].0, ranges[1].1])),
        ("rows", Json::Array(rows)),
    ])
}

fn budget(max_iterations: u64, step_size: f64) -> Budget {
    Budget { max_iterations, step_size, deadline: Instant::now() + TIME_LIMIT }
}

fn trees_json(search: &Search) -> Json {
    Json::obj(vec![("start", tree_json(&search.start_tree)), ("goal", tree_json(&search.goal_tree))])
}

fn tree_json(tree: &Tree) -> Json {
    Json::Array(
        tree.vertices
            .iter()
            .map(|vertex| {
                Json::obj(vec![
                    ("p", numbers(&vertex.state)),
                    ("parent", vertex.parent.map_or(Json::Null, |parent| Json::Number(parent as f64))),
                    ("order", Json::Number(vertex.added as f64)),
                ])
            })
            .collect(),
    )
}

fn path_json(search: &Search) -> Json {
    match &search.outcome {
        Outcome::Found(path) => Json::Array(path.iter().map(|point| numbers(point)).collect()),
        Outcome::NoPath(_) => Json::Null,
    }
}

fn number(value: f64) -> Json {
    Json::Number((value * 1e5).round() / 1e5)
}

fn numbers(values: &[f64]) -> Json {
    Json::Array(values.iter().map(|value| number(*value)).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rrt_connect::Space;

    #[test]
    fn demo_worlds_are_solved_and_start_and_goal_are_valid() {
        let world = plane_world();
        assert!(world.point_valid([0.8, 1.0]) && world.point_valid([9.2, 5.0]));
        assert!(!world.segment_valid([0.8, 1.0], [9.2, 5.0]));
        let plane = record_plane(1);
        assert!(matches!(plane.get("path"), Some(Json::Array(_))));
        let arm = record_arm(1);
        assert!(matches!(arm.get("path"), Some(Json::Array(path)) if path.len() > 2));
    }

    #[test]
    fn arm_start_and_goal_cannot_be_joined_directly() {
        let model = RobotModel::new(parse_robot(DEMO_ARM).unwrap());
        let scene = arm_scene();
        let space = ConfigurationSpace::new(&model, &scene, false);
        assert_eq!(space.validity(&[-0.4, 0.3]), Validity::Valid);
        assert_eq!(space.validity(&[2.3, -0.4]), Validity::Valid);
        assert!(!space.motion_valid(&[-0.4, 0.3], &[2.3, -0.4]));
    }
}
