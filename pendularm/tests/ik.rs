mod common;

use common::*;
use pendularm::ik;

#[test]
fn solve_reads_fresh_link_lengths_from_arm_sim() {
    let mut c = Client::connect(start_runtime(3));
    let solved = c.call("/ik/solve", args(r#"{"x":1.2,"y":1.4,"phi":0.5}"#));
    assert!(succeeded(&solved));
    let q = numbers(values(&solved).get("positions").unwrap());
    let (x, y) = ik::forward_kinematics(&[1.0, 1.0, 1.0], &q);
    assert!((x - 1.2).abs() < 1e-9 && (y - 1.4).abs() < 1e-9);

    assert!(succeeded(&c.call("/arm_sim/set_params", args(r#"{"lengths":[0.5,0.5,0.5]}"#))));
    let shrunk = c.call("/ik/solve", args(r#"{"x":1.2,"y":1.4,"phi":0.5}"#));
    assert!(!succeeded(&shrunk), "the shrunk arm can no longer reach");
}

#[test]
fn solve_rejects_bad_requests_with_a_status() {
    let mut c = Client::connect(start_runtime(2));
    for request in [r#"{"y":1}"#, r#"{"x":"1","y":0}"#, r#"{"x":9,"y":0}"#] {
        let response = c.call("/ik/solve", args(request));
        assert!(!succeeded(&response) && !response.get("status").unwrap().as_str().unwrap().is_empty(), "{request}");
    }
}
