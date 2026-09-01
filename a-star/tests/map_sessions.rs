//! Tests for the opt-in private map session feature: a `/map` publish that
//! includes a top-level `id` updates only that session's private map,
//! invisible to other clients; a `/plan_path` call reusing the same `id`
//! sees its own session's map. Omitting `id` (what `make map` and every
//! existing client already does) keeps using the one shared map, so this
//! is purely additive.

mod common;

use astar_project::json::Json;
use common::*;

fn call_service_with_id(service: &str, id: &str, args: Json) -> Json {
    Json::obj(vec![
        ("op", Json::String("call_service".into())),
        ("service", Json::String(service.into())),
        ("id", Json::String(id.into())),
        ("args", args),
    ])
}

fn publish_with_id(topic: &str, id: &str, msg: Json) -> Json {
    Json::obj(vec![
        ("op", Json::String("publish".into())),
        ("id", Json::String(id.into())),
        ("topic", Json::String(topic.into())),
        ("msg", msg),
    ])
}

fn plan_args(sx: f64, sy: f64, gx: f64, gy: f64) -> Json {
    Json::obj(vec![("start", pose(sx, sy)), ("goal", pose(gx, gy)), ("tolerance", Json::Number(0.0))])
}

#[test]
fn no_id_publish_still_updates_the_shared_map() {
    // Exactly what make map's publish_map binary sends: no top-level id.
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper);

    // A totally separate client, whose own call_service id has no matching
    // private session, must still see the shared map.
    let mut client = Client::connect(addr);
    client.send(&call_service("/plan_path", "whatever-id", plan_args(0.5, 0.5, 3.5, 3.5)));
    let resp = client.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)), "no-id publish must still be globally visible");
}

#[test]
fn private_session_publish_is_invisible_to_other_sessions() {
    let addr = start_server();

    // Session "alice" publishes a fully-open 3x3 map privately.
    let mut alice = Client::connect(addr);
    let open_3x3 = map_msg(1.0, 3, 3, 0.0, 0.0, &[0, 0, 0, 0, 0, 0, 0, 0, 0]);
    alice.send(&publish_with_id("/map", "alice", open_3x3));

    // A different client, with a different id (no matching private
    // session, and no shared map ever published), must see "no map yet" --
    // NOT alice's private map.
    let mut bob = Client::connect(addr);
    bob.send(&call_service("/plan_path", "bob-call", plan_args(0.5, 0.5, 2.5, 2.5)));
    let resp = bob.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
    assert_eq!(resp.get("status").unwrap().as_str(), Some("no map received yet"));
}

#[test]
fn plan_path_reusing_the_same_id_sees_its_own_private_map() {
    let addr = start_server();
    let mut client = Client::connect(addr);

    let open_3x3 = map_msg(1.0, 3, 3, 0.0, 0.0, &[0, 0, 0, 0, 0, 0, 0, 0, 0]);
    client.send(&publish_with_id("/map", "my-session", open_3x3));

    client.send(&call_service_with_id("/plan_path", "my-session", plan_args(0.5, 0.5, 2.5, 2.5)));
    let resp = client.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    assert_eq!(resp.get("values").unwrap().get("plan").unwrap().get("poses").unwrap().as_array().unwrap().len(), 5);
}

#[test]
fn private_session_is_immune_to_a_conflicting_shared_map_publish() {
    let addr = start_server();

    // Session publishes a private, fully-open 5x5 map.
    let mut session_client = Client::connect(addr);
    let open_5x5 = map_msg(1.0, 5, 5, 0.0, 0.0, &vec![0; 25]);
    session_client.send(&publish_with_id("/map", "isolated", open_5x5));

    // A completely different, unrelated client publishes a conflicting
    // SHARED (no-id) map that would make the session's goal invalid.
    let mut other = Client::connect(addr);
    let tiny_2x2 = map_msg(1.0, 2, 2, 0.0, 0.0, &[0, 0, 0, 0]);
    other.send(&publish("/map", tiny_2x2));

    // The session's own plan_path call (same id as its own publish) must
    // still use ITS OWN 5x5 map, unaffected by the other client's publish.
    session_client.send(&call_service_with_id("/plan_path", "isolated", plan_args(0.5, 0.5, 4.5, 4.5)));
    let resp = session_client.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)), "private session must be immune to another client's shared-map publish");
    assert_eq!(resp.get("values").unwrap().get("plan").unwrap().get("poses").unwrap().as_array().unwrap().len(), 9);
}

#[test]
fn two_private_sessions_never_see_each_others_maps() {
    let addr = start_server();

    let mut a = Client::connect(addr);
    a.send(&publish_with_id("/map", "session-a", map_msg(1.0, 5, 5, 0.0, 0.0, &vec![0; 25])));

    let mut b = Client::connect(addr);
    // session-b's map is too small for session-a's goal coordinates.
    b.send(&publish_with_id("/map", "session-b", map_msg(1.0, 2, 2, 0.0, 0.0, &[0, 0, 0, 0])));

    a.send(&call_service_with_id("/plan_path", "session-a", plan_args(0.5, 0.5, 4.5, 4.5)));
    let resp_a = a.recv();
    assert_eq!(resp_a.get("result"), Some(&Json::Bool(true)), "session-a must use its own 5x5 map, not session-b's 2x2");

    b.send(&call_service_with_id("/plan_path", "session-b", plan_args(0.5, 0.5, 1.5, 1.5)));
    let resp_b = b.recv();
    assert_eq!(resp_b.get("result"), Some(&Json::Bool(true)));
    assert_eq!(resp_b.get("values").unwrap().get("plan").unwrap().get("poses").unwrap().as_array().unwrap().len(), 3);
}

#[test]
fn private_session_map_persists_across_reconnects_on_a_new_connection() {
    let addr = start_server();

    let mut publisher = Client::connect(addr);
    publisher.send(&publish_with_id("/map", "persistent-session", map_msg(1.0, 3, 3, 0.0, 0.0, &[0; 9])));
    drop(publisher); // connection closes; the session id itself is not tied to any one socket

    let mut planner = Client::connect(addr); // brand new connection
    planner.send(&call_service_with_id("/plan_path", "persistent-session", plan_args(0.5, 0.5, 2.5, 2.5)));
    let resp = planner.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
}

#[test]
fn malformed_private_map_publish_reports_error_and_does_not_touch_shared_map() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    publish_corridor_map(&mut mapper); // establishes a valid shared map first

    let mut bad = Client::connect(addr);
    bad.send(&publish_with_id("/map", "broken-session", Json::obj(vec![("info", Json::Object(vec![]))])));
    let status = bad.recv();
    assert_eq!(status.get("level").unwrap().as_str(), Some("error"));

    // Shared map must be untouched by the failed private-session publish.
    let mut client = Client::connect(addr);
    client.send(&call_service("/plan_path", "unrelated-id", plan_args(0.5, 0.5, 3.5, 3.5)));
    let resp = client.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
}
