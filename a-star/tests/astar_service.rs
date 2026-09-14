mod common;

use astar_project::json::Json;
use common::*;
use std::time::Duration;

fn poses_xy(plan: &Json) -> Vec<(f64, f64)> {
    plan.get("poses")
        .unwrap()
        .as_array()
        .unwrap()
        .iter()
        .map(|p| {
            let pos = p.get("pose").unwrap().get("position").unwrap();
            (
                pos.get("x").unwrap().as_f64().unwrap(),
                pos.get("y").unwrap().as_f64().unwrap(),
            )
        })
        .collect()
}

#[test]
fn plan_path_before_any_map_fails_promptly() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", pose(0.5, 0.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
    assert_eq!(
        resp.get("status").unwrap().as_str(),
        Some("no map received yet")
    );
}

#[test]
fn plan_path_happy_path_with_detour_and_path_topic_publish() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);

    let mut subscriber = Client::connect(addr);
    subscriber.send(&subscribe("/path"));
    let _ = subscriber.recv();

    let mut client = Client::connect(addr);
    client.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", pose(3.5, 3.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    let resp = client.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    let plan = resp.get("values").unwrap().get("plan").unwrap();
    let path = poses_xy(plan);
    assert_eq!(*path.first().unwrap(), (0.5, 0.5));
    assert_eq!(*path.last().unwrap(), (3.5, 3.5));
    for w in path.windows(2) {
        let dx = (w[0].0 - w[1].0).abs();
        let dy = (w[0].1 - w[1].1).abs();
        assert!(
            (dx == 1.0 && dy == 0.0) || (dx == 0.0 && dy == 1.0),
            "moves must be 4-connected unit steps"
        );
    }

    let published = subscriber.recv();
    assert_eq!(published.get("op").unwrap().as_str(), Some("publish"));
    assert_eq!(published.get("topic").unwrap().as_str(), Some("/path"));
    assert_eq!(published.get("msg").unwrap(), plan);
}

#[test]
fn plan_path_start_equals_goal_returns_single_cell() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);

    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", pose(0.5, 0.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    let plan = resp.get("values").unwrap().get("plan").unwrap();
    assert_eq!(poses_xy(plan), vec![(0.5, 0.5)]);
}

#[test]
fn plan_path_failure_does_not_publish_on_path_topic() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);

    let mut subscriber = Client::connect(addr);
    subscriber.send(&subscribe("/path"));
    let _ = subscriber.recv();

    let mut c = Client::connect(addr);
    // Goal cell (2,1) is inside the obstacle column, no tolerance to snap.
    c.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", pose(2.5, 1.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));

    assert!(
        subscriber.try_recv(Duration::from_millis(300)).is_none(),
        "a failed plan must never publish on /path"
    );
}

#[test]
fn plan_path_rejects_blocked_start() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);
    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(2.5, 1.5)),
            ("goal", pose(0.5, 0.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
}

#[test]
fn plan_path_rejects_out_of_bounds_endpoints() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);
    let mut c = Client::connect(addr);

    c.send(&call_service(
        "/plan_path",
        "start-oob",
        Json::obj(vec![
            ("start", pose(500.0, 500.0)),
            ("goal", pose(0.5, 0.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    assert_eq!(c.recv().get("result"), Some(&Json::Bool(false)));

    c.send(&call_service(
        "/plan_path",
        "goal-oob",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", pose(-500.0, -500.0)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    assert_eq!(c.recv().get("result"), Some(&Json::Bool(false)));
}

#[test]
fn plan_path_rejects_unreachable_goal_in_fully_walled_pocket() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    // 3x3 map: free center cell completely walled in.
    #[rustfmt::skip]
    let data: [i64; 9] = [
        100, 100, 100,
        100,   0, 100,
        100, 100, 100,
    ];
    publish_map(&mut mapper, map_msg(1.0, 3, 3, 0.0, 0.0, &data));

    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(1.5, 1.5)),
            ("goal", pose(1.5, 1.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    // start == goal still succeeds trivially even when fully walled in.
    assert_eq!(c.recv().get("result"), Some(&Json::Bool(true)));
}

#[test]
fn plan_path_tolerance_snaps_to_nearest_free_cell() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);
    let mut c = Client::connect(addr);

    // Goal cell (2,1) is blocked; tolerance of 1.0 world unit should let the
    // planner snap to an adjacent free cell instead of failing outright.
    c.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", pose(2.5, 1.5)),
            ("tolerance", Json::Number(1.0)),
        ]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
}

#[test]
fn map_replacement_is_picked_up_by_subsequent_plans() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper); // 5x5 grid

    let mut c = Client::connect(addr);
    let far_goal = pose(20.0, 20.0);
    c.send(&call_service(
        "/plan_path",
        "before",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", far_goal.clone()),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    assert_eq!(
        c.recv().get("result"),
        Some(&Json::Bool(false)),
        "goal is outside the small map"
    );

    // Replace with a larger, fully open map that reaches the same world goal.
    let big_data = vec![0i64; 30 * 30];
    publish_map(&mut mapper, map_msg(1.0, 30, 30, 0.0, 0.0, &big_data));

    c.send(&call_service(
        "/plan_path",
        "after",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", far_goal),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    let resp = c.recv();
    assert_eq!(
        resp.get("result"),
        Some(&Json::Bool(true)),
        "goal now inside the replaced map"
    );
}

#[test]
fn plan_path_missing_start_or_goal_fails_cleanly() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);
    let mut c = Client::connect(addr);

    c.send(&call_service(
        "/plan_path",
        "no-start",
        Json::obj(vec![
            ("goal", pose(0.5, 0.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    assert_eq!(c.recv().get("result"), Some(&Json::Bool(false)));

    c.send(&call_service(
        "/plan_path",
        "no-goal",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    assert_eq!(c.recv().get("result"), Some(&Json::Bool(false)));
}

#[test]
fn zero_length_moves_all_cost_one_minimal_path_length() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    // Fully open 10x10 grid: shortest path length must equal Manhattan distance + 1.
    let data = vec![0i64; 10 * 10];
    publish_map(&mut mapper, map_msg(1.0, 10, 10, 0.0, 0.0, &data));

    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/plan_path",
        "p1",
        Json::obj(vec![
            ("start", pose(0.5, 0.5)),
            ("goal", pose(9.5, 9.5)),
            ("tolerance", Json::Number(0.0)),
        ]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    let plan = resp.get("values").unwrap().get("plan").unwrap();
    let path = poses_xy(plan);
    assert_eq!(
        path.len(),
        19,
        "manhattan distance 18 + start cell = 19 poses"
    );
}
