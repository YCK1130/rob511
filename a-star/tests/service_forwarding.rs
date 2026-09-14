//! Tests for the generic rosbridge service mechanism: a client can
//! advertise an arbitrary service name (not one of the four built-ins),
//! and a different client's call_service for that name gets forwarded to
//! the advertiser and the reply routed back to the original caller. This
//! is the "registration, forwarding, and response correlation" behavior
//! ROSBRIDGE_PROTOCOL.md describes with its /echo example.

mod common;

use astar_project::json::Json;
use common::*;
use std::thread;
use std::time::Duration;

fn advertise_service(service: &str) -> Json {
    Json::obj(vec![
        ("op", Json::String("advertise_service".into())),
        ("service", Json::String(service.into())),
        ("type", Json::String("x".into())),
    ])
}

/// Runs a tiny echo "node" on its own connection: reads one incoming
/// call_service and replies with values = the same args it received,
/// result: true. Returns the join handle so the caller can wait for it.
fn spawn_echo_provider(
    addr: std::net::SocketAddr,
    service: &'static str,
) -> thread::JoinHandle<Json> {
    thread::spawn(move || {
        let mut provider = Client::connect(addr);
        provider.send(&advertise_service(service));
        let ack = provider.recv();
        assert_eq!(ack.get("op").unwrap().as_str(), Some("status"));

        let forwarded_call = provider.recv();
        assert_eq!(
            forwarded_call.get("op").unwrap().as_str(),
            Some("call_service")
        );
        assert_eq!(
            forwarded_call.get("service").unwrap().as_str(),
            Some(service)
        );
        let forwarded_id = forwarded_call.get("id").unwrap().clone();
        let args = forwarded_call.get("args").unwrap().clone();

        provider.send(&Json::obj(vec![
            ("op", Json::String("service_response".into())),
            ("service", Json::String(service.into())),
            ("id", forwarded_id),
            ("values", args),
            ("result", Json::Bool(true)),
            ("status", Json::String(String::new())),
        ]));
        forwarded_call
    })
}

#[test]
fn advertised_service_call_is_forwarded_and_response_correlated() {
    let addr = start_server();
    let echo_handle = spawn_echo_provider(addr, "/echo");
    thread::sleep(Duration::from_millis(100)); // let the provider's advertise land first

    let mut caller = Client::connect(addr);
    let payload = Json::obj(vec![("data", Json::String("hello".into()))]);
    caller.send(&call_service("/echo", "call-17", payload.clone()));
    let resp = caller.recv();

    assert_eq!(resp.get("op").unwrap().as_str(), Some("service_response"));
    assert_eq!(resp.get("service").unwrap().as_str(), Some("/echo"));
    // The original caller's own id comes back, not the provider's
    // internal forwarding id.
    assert_eq!(resp.get("id").unwrap().as_str(), Some("call-17"));
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    assert_eq!(resp.get("values").unwrap(), &payload);

    let forwarded_call = echo_handle.join().unwrap();
    // The forwarded call's own id must NOT be the original caller's id
    // (that would risk collisions between concurrent callers).
    assert_ne!(forwarded_call.get("id").unwrap().as_str(), Some("call-17"));
}

#[test]
fn calling_a_service_with_no_provider_fails_cleanly() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/never_advertised",
        "x1",
        Json::Object(vec![]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
    assert!(resp
        .get("status")
        .unwrap()
        .as_str()
        .unwrap()
        .contains("unknown service"));
}

#[test]
fn standalone_heap_provider_handles_heapify() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/heapify",
        "h1",
        Json::obj(vec![(
            "values",
            Json::Array(vec![Json::Number(3.0), Json::Number(1.0)]),
        )]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    assert!(
        resp.get("values").unwrap().get("heap").is_some(),
        "the standalone heap node must provide /heapify"
    );
}

#[test]
fn unadvertise_makes_the_service_unknown_again() {
    let addr = start_server();
    let mut provider = Client::connect(addr);
    provider.send(&advertise_service("/temp"));
    let _ack = provider.recv();
    provider.send(&Json::obj(vec![
        ("op", Json::String("unadvertise_service".into())),
        ("service", Json::String("/temp".into())),
    ]));

    let mut caller = Client::connect(addr);
    caller.send(&call_service("/temp", "c1", Json::Object(vec![])));
    let resp = caller.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
}

#[test]
fn provider_disconnecting_makes_its_service_unknown_again() {
    let addr = start_server();
    {
        let mut provider = Client::connect(addr);
        provider.send(&advertise_service("/gone"));
        let _ack = provider.recv();
        // provider drops here, closing its connection
    }
    thread::sleep(Duration::from_millis(100));

    let mut caller = Client::connect(addr);
    caller.send(&call_service("/gone", "c1", Json::Object(vec![])));
    let resp = caller.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
    assert!(resp
        .get("status")
        .unwrap()
        .as_str()
        .unwrap()
        .contains("unknown service"));
}

#[test]
fn provider_disconnect_fails_pending_call_immediately() {
    let addr = start_server();
    let mut provider = Client::connect(addr);
    provider.send(&advertise_service("/disconnects_during_call"));
    let _ack = provider.recv();

    let mut caller = Client::connect(addr);
    caller.send(&call_service(
        "/disconnects_during_call",
        "caller-1",
        Json::Object(vec![]),
    ));
    let _forwarded = provider.recv();
    drop(provider);

    let started = std::time::Instant::now();
    let response = caller.recv();
    assert_eq!(response.get("result"), Some(&Json::Bool(false)));
    assert_eq!(
        response.get("id").and_then(|value| value.as_str()),
        Some("caller-1")
    );
    assert_eq!(
        response.get("status").and_then(|value| value.as_str()),
        Some("provider node disconnected")
    );
    assert!(started.elapsed() < Duration::from_millis(500));
}

/// Like spawn_echo_provider, but serves `num_calls` forwarded calls in a
/// loop instead of just one.
fn spawn_echo_provider_loop(
    addr: std::net::SocketAddr,
    service: &'static str,
    num_calls: usize,
) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        let mut provider = Client::connect(addr);
        provider.send(&advertise_service(service));
        let _ack = provider.recv();
        for _ in 0..num_calls {
            let forwarded_call = provider.recv();
            let forwarded_id = forwarded_call.get("id").unwrap().clone();
            let args = forwarded_call.get("args").unwrap().clone();
            provider.send(&Json::obj(vec![
                ("op", Json::String("service_response".into())),
                ("service", Json::String(service.into())),
                ("id", forwarded_id),
                ("values", args),
                ("result", Json::Bool(true)),
                ("status", Json::String(String::new())),
            ]));
        }
    })
}

#[test]
fn multiple_concurrent_callers_get_correctly_correlated_forwarded_responses() {
    let addr = start_server();
    const N: usize = 20;
    // One provider serves all N forwarded calls sequentially; the server
    // must still route each reply back to the right one of N concurrent,
    // independently-connected callers despite that serialization.
    let provider_handle = spawn_echo_provider_loop(addr, "/echo_concurrent", N);
    thread::sleep(Duration::from_millis(100));

    let callers: Vec<_> = (0..N)
        .map(|i| {
            thread::spawn(move || {
                let mut c = Client::connect(addr);
                let id = format!("caller-{}", i);
                c.send(&call_service(
                    "/echo_concurrent",
                    &id,
                    Json::obj(vec![("who", Json::Number(i as f64))]),
                ));
                let resp = c.recv();
                assert_eq!(resp.get("id").unwrap().as_str(), Some(id.as_str()));
                assert_eq!(
                    resp.get("values").unwrap().get("who").unwrap().as_f64(),
                    Some(i as f64)
                );
            })
        })
        .collect();

    for c in callers {
        c.join().unwrap();
    }
    provider_handle.join().unwrap();
}

#[test]
fn service_response_from_the_wrong_connection_is_ignored() {
    // ROSBRIDGE_PROTOCOL.md: "A service_response is valid only for an
    // outstanding provider-side call on that connection." A forwarded
    // call's correlation id is just a small sequential integer, so a
    // different, unrelated connection sending a service_response with a
    // guessed/matching id must NOT be able to resolve someone else's call.
    let addr = start_server();

    let mut real_provider = Client::connect(addr);
    real_provider.send(&advertise_service("/guarded"));
    let _ack = real_provider.recv();

    let mut caller = Client::connect(addr);
    caller.send(&call_service(
        "/guarded",
        "caller-id",
        Json::obj(vec![("data", Json::Number(1.0))]),
    ));

    // The real provider receives the forwarded call and learns its
    // correlation id, but an unrelated bystander connection guesses the
    // same id and tries to answer first.
    let forwarded = real_provider.recv();
    let correlation_id = forwarded.get("id").unwrap().clone();

    let mut impostor = Client::connect(addr);
    impostor.send(&Json::obj(vec![
        ("op", Json::String("service_response".into())),
        ("service", Json::String("/guarded".into())),
        ("id", correlation_id.clone()),
        ("values", Json::obj(vec![("spoofed", Json::Bool(true))])),
        ("result", Json::Bool(true)),
        ("status", Json::String(String::new())),
    ]));

    // Give the impostor's message time to be processed and (incorrectly,
    // if the bug were present) delivered before the real provider replies.
    thread::sleep(Duration::from_millis(150));

    // The real provider now answers legitimately.
    real_provider.send(&Json::obj(vec![
        ("op", Json::String("service_response".into())),
        ("service", Json::String("/guarded".into())),
        ("id", correlation_id),
        ("values", Json::obj(vec![("spoofed", Json::Bool(false))])),
        ("result", Json::Bool(true)),
        ("status", Json::String(String::new())),
    ]));

    let resp = caller.recv();
    assert_eq!(resp.get("id").unwrap().as_str(), Some("caller-id"));
    assert_eq!(
        resp.get("values").unwrap().get("spoofed"),
        Some(&Json::Bool(false)),
        "an unrelated connection must never be able to resolve someone else's forwarded call"
    );
}

#[test]
fn unresponsive_provider_fails_promptly_and_boundedly() {
    let addr = start_server();
    let mut provider = Client::connect(addr);
    provider.send(&advertise_service("/never_replies"));
    let _ack = provider.recv();
    // provider deliberately never reads or replies to the forwarded call;
    // the connection stays open (a disconnected provider is a different,
    // already-covered case).

    let mut caller = Client::connect(addr);
    let started = std::time::Instant::now();
    caller.send(&call_service("/never_replies", "c1", Json::Object(vec![])));
    let resp = caller.recv();
    let elapsed = started.elapsed();

    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
    assert_eq!(resp.get("id").unwrap().as_str(), Some("c1"));
    assert!(
        elapsed < Duration::from_secs(2),
        "an unresponsive provider must fail promptly and boundedly, took {:?}",
        elapsed
    );
}

#[test]
fn calling_the_service_you_yourself_advertise_times_out_instead_of_hanging() {
    // A degenerate but real edge case: a connection advertises a service
    // and then calls it on that SAME connection. Since one connection
    // processes its own lines strictly in sequence, it can't read the
    // forwarded call while blocked waiting for its own reply -- this must
    // resolve as a bounded failure, not an indefinite hang.
    let addr = start_server();
    let mut c = Client::connect(addr);
    c.send(&advertise_service("/self_referential"));
    let _ack = c.recv();

    let started = std::time::Instant::now();
    c.send(&call_service(
        "/self_referential",
        "c1",
        Json::Object(vec![]),
    ));
    // Since this connection is its own provider, the server writes it the
    // forwarded call_service (asking it to perform the service) before
    // blocking for a reply -- that arrives on this same socket first.
    let forwarded_to_self = c.recv();
    assert_eq!(
        forwarded_to_self.get("op").unwrap().as_str(),
        Some("call_service")
    );
    // The actual timeout failure follows once the bounded wait expires.
    let resp = c.recv();
    let elapsed = started.elapsed();

    assert_eq!(resp.get("op").unwrap().as_str(), Some("service_response"));
    assert_eq!(resp.get("result"), Some(&Json::Bool(false)));
    assert!(elapsed < Duration::from_secs(2), "took {:?}", elapsed);
}
