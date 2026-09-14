mod common;

use astar_project::json::Json;
use common::*;
use std::time::Duration;

#[test]
fn publish_delivers_to_subscriber() {
    let addr = start_server();
    let mut sub = Client::connect(addr);
    sub.send(&subscribe("/chatter"));
    let ack = sub.recv();
    assert_eq!(ack.get("op").unwrap().as_str(), Some("status"));

    let mut publisher = Client::connect(addr);
    publisher.send(&advertise("/chatter"));
    let payload = Json::obj(vec![("data", Json::String("hello".into()))]);
    publisher.send(&publish("/chatter", payload.clone()));

    let received = sub.recv();
    assert_eq!(received.get("op").unwrap().as_str(), Some("publish"));
    assert_eq!(received.get("topic").unwrap().as_str(), Some("/chatter"));
    assert_eq!(received.get("msg").unwrap(), &payload);
}

#[test]
fn unsubscribe_stops_delivery() {
    let addr = start_server();
    let mut sub = Client::connect(addr);
    sub.send(&subscribe("/chatter"));
    let _ack = sub.recv();

    sub.send(&Json::obj(vec![
        ("op", Json::String("unsubscribe".into())),
        ("topic", Json::String("/chatter".into())),
    ]));

    // Barrier: prove the unsubscribe was processed before we publish, by
    // round-tripping a service call on the same connection.
    sub.send(&call_service(
        "/heapify",
        "barrier",
        Json::obj(vec![("values", Json::Array(vec![]))]),
    ));
    let _ = sub.recv();

    let mut publisher = Client::connect(addr);
    publisher.send(&advertise("/chatter"));
    publisher.send(&publish(
        "/chatter",
        Json::obj(vec![("data", Json::String("hello".into()))]),
    ));

    assert!(
        sub.try_recv(Duration::from_millis(300)).is_none(),
        "should not receive publishes after unsubscribing"
    );
}

#[test]
fn topic_isolation_across_clients() {
    let addr = start_server();
    let mut sub_a = Client::connect(addr);
    sub_a.send(&subscribe("/a"));
    let _ = sub_a.recv();

    let mut sub_b = Client::connect(addr);
    sub_b.send(&subscribe("/b"));
    let _ = sub_b.recv();

    let mut publisher = Client::connect(addr);
    publisher.send(&advertise("/a"));
    publisher.send(&publish("/a", Json::obj(vec![("data", Json::Number(1.0))])));

    let received = sub_a.recv();
    assert_eq!(received.get("topic").unwrap().as_str(), Some("/a"));
    assert!(
        sub_b.try_recv(Duration::from_millis(300)).is_none(),
        "subscriber to /b must not see a publish on /a"
    );
}

#[test]
fn multiple_subscribers_on_same_topic_all_receive() {
    let addr = start_server();
    let mut subs: Vec<Client> = (0..5)
        .map(|_| {
            let mut c = Client::connect(addr);
            c.send(&subscribe("/fanout"));
            let _ = c.recv();
            c
        })
        .collect();

    let mut publisher = Client::connect(addr);
    publisher.send(&advertise("/fanout"));
    publisher.send(&publish(
        "/fanout",
        Json::obj(vec![("data", Json::Number(42.0))]),
    ));

    for sub in subs.iter_mut() {
        let msg = sub.recv();
        assert_eq!(msg.get("topic").unwrap().as_str(), Some("/fanout"));
    }
}

#[test]
fn unknown_op_gets_an_error_status_and_connection_stays_usable() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send(&Json::obj(vec![("op", Json::String("frobnicate".into()))]));
    let resp = c.recv();
    assert_eq!(resp.get("op").unwrap().as_str(), Some("status"));
    assert_eq!(resp.get("level").unwrap().as_str(), Some("error"));

    // Connection must still work after receiving an unknown op.
    c.send(&call_service(
        "/heapify",
        "still-alive",
        Json::obj(vec![("values", Json::Array(vec![Json::Number(1.0)]))]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
}

#[test]
fn malformed_json_line_does_not_crash_server_or_connection() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send_raw("{not valid json至all");
    let resp = c.recv();
    assert_eq!(resp.get("op").unwrap().as_str(), Some("status"));
    assert_eq!(resp.get("level").unwrap().as_str(), Some("error"));

    // The server (and this connection) must still be alive afterward.
    c.send(&call_service(
        "/heapify",
        "after-garbage",
        Json::obj(vec![("values", Json::Array(vec![]))]),
    ));
    let resp = c.recv();
    assert_eq!(
        resp.get("id").and_then(|v| v.as_str()),
        Some("after-garbage")
    );
}

#[test]
fn blank_lines_are_skipped() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send_raw("");
    c.send_raw("   ");
    c.send(&call_service(
        "/heapify",
        "after-blanks",
        Json::obj(vec![("values", Json::Array(vec![]))]),
    ));
    let resp = c.recv();
    assert_eq!(
        resp.get("id").and_then(|v| v.as_str()),
        Some("after-blanks")
    );
}

#[test]
fn service_response_id_correlates_with_request_id() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    for i in 0..10 {
        let id = format!("call-{}", i);
        c.send(&call_service(
            "/heapify",
            &id,
            Json::obj(vec![("values", Json::Array(vec![Json::Number(i as f64)]))]),
        ));
    }
    let expected: std::collections::HashSet<String> =
        (0..10).map(|i| format!("call-{}", i)).collect();
    let mut received = std::collections::HashSet::new();
    for _ in 0..10 {
        let resp = c.recv();
        let id = resp
            .get("id")
            .and_then(|v| v.as_str())
            .expect("service response must contain an id")
            .to_string();
        received.insert(id);
    }
    assert_eq!(received, expected);
}

#[test]
fn concurrent_clients_each_get_correctly_correlated_responses() {
    use std::thread;
    let addr = start_server();
    let handles: Vec<_> = (0..20)
        .map(|client_idx| {
            thread::spawn(move || {
                let mut c = Client::connect(addr);
                for call_idx in 0..15 {
                    let id = format!("c{}-{}", client_idx, call_idx);
                    let n = (client_idx * 100 + call_idx) as f64;
                    c.send(&call_service(
                        "/heapify",
                        &id,
                        Json::obj(vec![("values", Json::Array(vec![Json::Number(n)]))]),
                    ));
                    let resp = c.recv();
                    assert_eq!(resp.get("id").and_then(|v| v.as_str()), Some(id.as_str()));
                    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
                }
            })
        })
        .collect();
    for h in handles {
        h.join().unwrap();
    }
}

#[test]
fn connection_cleanup_on_disconnect_does_not_affect_other_subscribers() {
    let addr = start_server();
    {
        let mut doomed = Client::connect(addr);
        doomed.send(&subscribe("/chatter"));
        let _ = doomed.recv();
        // `doomed` drops here, closing the TCP connection.
    }

    let mut survivor = Client::connect(addr);
    survivor.send(&subscribe("/chatter"));
    let _ = survivor.recv();

    let mut publisher = Client::connect(addr);
    publisher.send(&advertise("/chatter"));
    publisher.send(&publish(
        "/chatter",
        Json::obj(vec![("data", Json::Number(1.0))]),
    ));

    let received = survivor.recv();
    assert_eq!(received.get("topic").unwrap().as_str(), Some("/chatter"));
}

#[test]
fn advertise_and_advertise_service_are_accepted_without_error() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send(&advertise("/map")); // topic advertise: no ack expected
    c.send(&Json::obj(vec![
        ("op", Json::String("advertise_service".into())),
        ("service", Json::String("/custom".into())),
        ("type", Json::String("x".into())),
    ]));
    let ack = c.recv();
    assert_eq!(ack.get("op").unwrap().as_str(), Some("status"));
    assert_eq!(ack.get("level").unwrap().as_str(), Some("info"));

    // Prove liveness with the independently running heap provider.
    c.send(&call_service(
        "/heapify",
        "still-fine",
        Json::obj(vec![("values", Json::Array(vec![]))]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("id").and_then(|v| v.as_str()), Some("still-fine"));
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
}

#[test]
fn publish_without_advertising_is_not_delivered() {
    let addr = start_server();
    let mut sub = Client::connect(addr);
    sub.send(&subscribe("/chatter"));
    let _ = sub.recv();

    let mut publisher = Client::connect(addr);
    // No advertise sent: the server must refuse to deliver this publish.
    publisher.send(&publish(
        "/chatter",
        Json::obj(vec![("data", Json::Number(1.0))]),
    ));

    assert!(
        sub.try_recv(Duration::from_millis(300)).is_none(),
        "should not receive a publish from a connection that never advertised the topic"
    );
}

#[test]
fn unadvertise_revokes_publish_rights_on_that_connection() {
    // The exact scenario that catches an implementation which lets any
    // connection publish regardless of advertise state: A advertises,
    // B subscribes and confirms it, A unadvertises, then A immediately
    // tries to publish again on the same connection -- B must see nothing.
    let addr = start_server();

    let mut a = Client::connect(addr);
    a.send(&advertise("/chatter"));

    let mut b = Client::connect(addr);
    b.send(&subscribe("/chatter"));
    let ack = b.recv();
    assert_eq!(ack.get("op").unwrap().as_str(), Some("status"));

    a.send(&unadvertise("/chatter"));
    a.send(&publish(
        "/chatter",
        Json::obj(vec![("data", Json::Number(1.0))]),
    ));

    assert!(
        b.try_recv(Duration::from_millis(300)).is_none(),
        "should not receive a publish sent after the publisher unadvertised the topic"
    );
}

#[test]
fn heartbeat_timeout_notifies_subscribers_of_node_disconnect() {
    let addr = start_server();
    let mut subscriber = Client::connect(addr);
    subscriber.send(&subscribe("/watched"));
    let _ = subscriber.recv();

    let mut node = Client::connect(addr);
    node.send(&register_node("temporary_node", 100.0));
    assert_eq!(
        node.recv().get("level").and_then(|value| value.as_str()),
        Some("info")
    );
    node.send(&advertise("/watched"));

    let notification = subscriber.recv();
    assert_eq!(
        notification.get("op").and_then(|value| value.as_str()),
        Some("node_disconnect")
    );
    assert_eq!(
        notification.get("node_id").and_then(|value| value.as_str()),
        Some("temporary_node")
    );
    assert_eq!(
        notification.get("reason").and_then(|value| value.as_str()),
        Some("heartbeat_timeout")
    );
}

#[test]
fn node_shutdown_notifies_subscribers_and_cleans_services() {
    let addr = start_server();
    let mut subscriber = Client::connect(addr);
    subscriber.send(&subscribe("/watched"));
    let _ = subscriber.recv();

    let mut node = Client::connect(addr);
    node.send(&register_node("explicit_node", 1000.0));
    let _ = node.recv();
    node.send(&advertise("/watched"));
    node.send(&shutdown_node("explicit_node"));

    let notification = subscriber.recv();
    assert_eq!(
        notification.get("op").and_then(|value| value.as_str()),
        Some("node_disconnect")
    );
    assert_eq!(
        notification.get("node_id").and_then(|value| value.as_str()),
        Some("explicit_node")
    );
    assert_eq!(
        notification.get("reason").and_then(|value| value.as_str()),
        Some("node_shutdown")
    );
}

#[test]
fn service_shutdown_notifies_subscribers_of_the_node() {
    let addr = start_server();
    let mut subscriber = Client::connect(addr);
    subscriber.send(&subscribe("/watched"));
    let _ = subscriber.recv();

    let mut node = Client::connect(addr);
    node.send(&register_node("service_node", 1000.0));
    let _ = node.recv();
    node.send(&advertise("/watched"));
    node.send(&Json::obj(vec![
        ("op", Json::String("advertise_service".into())),
        ("service", Json::String("/temporary".into())),
        ("type", Json::String("x".into())),
    ]));
    let _ = node.recv();
    node.send(&Json::obj(vec![
        ("op", Json::String("unadvertise_service".into())),
        ("service", Json::String("/temporary".into())),
    ]));

    let notification = subscriber.recv();
    assert_eq!(
        notification.get("op").and_then(|value| value.as_str()),
        Some("service_shutdown")
    );
    assert_eq!(
        notification.get("node_id").and_then(|value| value.as_str()),
        Some("service_node")
    );
    assert_eq!(
        notification.get("service").and_then(|value| value.as_str()),
        Some("/temporary")
    );
}
