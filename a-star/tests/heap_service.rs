mod common;

use astar_project::json::Json;
use common::*;

fn call_and_get(client: &mut Client, service: &str, args: Json) -> Json {
    client.send(&call_service(service, "id", args));
    client.recv()
}

fn nums(values: &[f64]) -> Vec<Json> {
    values.iter().map(|&v| Json::Number(v)).collect()
}

fn as_f64_vec(j: &Json) -> Vec<f64> {
    j.as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_f64().unwrap())
        .collect()
}

fn is_min_heap(a: &[f64]) -> bool {
    for i in 0..a.len() {
        let l = 2 * i + 1;
        let r = 2 * i + 2;
        if l < a.len() && a[i] > a[l] {
            return false;
        }
        if r < a.len() && a[i] > a[r] {
            return false;
        }
    }
    true
}

fn multiset_sorted(v: &[f64]) -> Vec<f64> {
    let mut v = v.to_vec();
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v
}

#[test]
fn heapify_example_from_spec() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let resp = call_and_get(
        &mut c,
        "/heapify",
        Json::obj(vec![("values", Json::Array(nums(&[3.0, 1.0, 2.0])))]),
    );
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    let heap = as_f64_vec(resp.get("values").unwrap().get("heap").unwrap());
    assert!(is_min_heap(&heap));
    assert_eq!(multiset_sorted(&heap), vec![1.0, 2.0, 3.0]);
}

#[test]
fn heapify_empty_input() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let resp = call_and_get(
        &mut c,
        "/heapify",
        Json::obj(vec![("values", Json::Array(vec![]))]),
    );
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    assert_eq!(
        resp.get("values")
            .unwrap()
            .get("heap")
            .unwrap()
            .as_array()
            .unwrap()
            .len(),
        0
    );
}

#[test]
fn heapify_with_duplicates_preserves_multiset() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let input = [5.0, 5.0, 5.0, -1.0, -1.0, 0.0];
    let resp = call_and_get(
        &mut c,
        "/heapify",
        Json::obj(vec![("values", Json::Array(nums(&input)))]),
    );
    let heap = as_f64_vec(resp.get("values").unwrap().get("heap").unwrap());
    assert!(is_min_heap(&heap));
    assert_eq!(multiset_sorted(&heap), multiset_sorted(&input));
}

#[test]
fn heap_sort_example_from_spec() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&[3.0, 1.0, 2.0])))]),
    );
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    assert_eq!(
        as_f64_vec(resp.get("values").unwrap().get("sorted").unwrap()),
        vec![1.0, 2.0, 3.0]
    );
}

#[test]
fn heap_sort_empty_input() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(vec![]))]),
    );
    assert_eq!(
        resp.get("values")
            .unwrap()
            .get("sorted")
            .unwrap()
            .as_array()
            .unwrap()
            .len(),
        0
    );
}

#[test]
fn heap_sort_negative_and_fractional_values() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let input = [3.5, -2.25, 0.0, -100.1, 42.42, -0.001];
    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&input)))]),
    );
    let sorted = as_f64_vec(resp.get("values").unwrap().get("sorted").unwrap());
    assert_eq!(sorted, multiset_sorted(&input));
    assert_eq!(sorted, vec![-100.1, -2.25, -0.001, 0.0, 3.5, 42.42]);
}

#[test]
fn heap_sort_single_element() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&[7.0])))]),
    );
    assert_eq!(
        as_f64_vec(resp.get("values").unwrap().get("sorted").unwrap()),
        vec![7.0]
    );
}

#[test]
fn heap_sort_all_duplicates() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let input = vec![4.0; 20];
    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&input)))]),
    );
    assert_eq!(
        as_f64_vec(resp.get("values").unwrap().get("sorted").unwrap()),
        input
    );
}

#[test]
fn heap_sort_already_sorted_and_reverse_sorted() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let ascending: Vec<f64> = (0..50).map(|i| i as f64).collect();
    let descending: Vec<f64> = ascending.iter().rev().cloned().collect();

    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&ascending)))]),
    );
    assert_eq!(
        as_f64_vec(resp.get("values").unwrap().get("sorted").unwrap()),
        ascending
    );

    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&descending)))]),
    );
    assert_eq!(
        as_f64_vec(resp.get("values").unwrap().get("sorted").unwrap()),
        ascending
    );
}

#[test]
fn heapify_missing_field_fails_without_crashing_connection() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let resp = call_and_get(&mut c, "/heapify", Json::obj(vec![]));
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));

    // connection still alive
    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&[1.0])))]),
    );
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
}

#[test]
fn heap_sort_rejects_non_numeric_array_entries() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![(
            "numbers",
            Json::Array(vec![Json::Number(1.0), Json::Bool(true), Json::Number(2.0)]),
        )]),
    );
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
}

#[test]
fn heap_sort_large_random_array_matches_sort() {
    let addr = start_server();
    let mut c = Client::connect(addr);

    // Deterministic xorshift so the test is reproducible without a rand crate.
    let mut state: u32 = 0xDEADBEEF;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        ((state % 20001) as f64 - 10000.0) / 7.0
    };
    let input: Vec<f64> = (0..3000).map(|_| next()).collect();

    let resp = call_and_get(
        &mut c,
        "/heap_sort",
        Json::obj(vec![("numbers", Json::Array(nums(&input)))]),
    );
    let sorted = as_f64_vec(resp.get("values").unwrap().get("sorted").unwrap());
    assert_eq!(sorted, multiset_sorted(&input));
    assert!(sorted.windows(2).all(|w| w[0] <= w[1]));
}
