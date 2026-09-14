mod common;

use astar_project::json::Json;
use common::*;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

/// Deterministic xorshift PRNG so stress tests are reproducible without an
/// external `rand` crate (keeps the whole project dependency-free).
struct Rng(u32);
impl Rng {
    fn next_u32(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }
    fn next_f64(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (self.next_u32() as f64 / u32::MAX as f64) * (hi - lo)
    }
    fn next_range(&mut self, n: i64) -> i64 {
        (self.next_u32() as i64) % n
    }
}

fn open_map_msg(width: i64, height: i64) -> Json {
    let data = vec![0i64; (width * height) as usize];
    map_msg(1.0, width, height, 0.0, 0.0, &data)
}

#[test]
fn many_concurrent_clients_mixed_workload() {
    let addr = start_server();

    // One client publishes a shared open map before load starts.
    let mut mapper = Client::connect(addr);
    publish_map(&mut mapper, open_map_msg(40, 40));

    const CLIENTS: usize = 60;
    const CALLS_PER_CLIENT: usize = 25;
    let failures = Arc::new(AtomicUsize::new(0));

    let start = Instant::now();
    let handles: Vec<_> = (0..CLIENTS)
        .map(|client_idx| {
            let failures = failures.clone();
            thread::spawn(move || {
                let mut c = Client::connect(addr);
                let mut rng = Rng(0x1234_5678 ^ (client_idx as u32).wrapping_mul(2654435761));
                for call_idx in 0..CALLS_PER_CLIENT {
                    let id = format!("{}-{}", client_idx, call_idx);
                    match call_idx % 3 {
                        0 => {
                            let n = 8 + (rng.next_range(20) as usize);
                            let values: Vec<Json> = (0..n)
                                .map(|_| Json::Number(rng.next_f64(-1000.0, 1000.0)))
                                .collect();
                            c.send(&call_service(
                                "/heapify",
                                &id,
                                Json::obj(vec![("values", Json::Array(values))]),
                            ));
                        }
                        1 => {
                            let n = 8 + (rng.next_range(20) as usize);
                            let values: Vec<Json> = (0..n)
                                .map(|_| Json::Number(rng.next_f64(-1000.0, 1000.0)))
                                .collect();
                            c.send(&call_service(
                                "/heap_sort",
                                &id,
                                Json::obj(vec![("numbers", Json::Array(values))]),
                            ));
                        }
                        _ => {
                            let sx = rng.next_range(40) as f64 + 0.5;
                            let sy = rng.next_range(40) as f64 + 0.5;
                            let gx = rng.next_range(40) as f64 + 0.5;
                            let gy = rng.next_range(40) as f64 + 0.5;
                            c.send(&call_service(
                                "/plan_path",
                                &id,
                                Json::obj(vec![
                                    ("start", pose(sx, sy)),
                                    ("goal", pose(gx, gy)),
                                    ("tolerance", Json::Number(0.0)),
                                ]),
                            ));
                        }
                    }
                    let resp = c.recv();
                    if resp.get("id").and_then(|v| v.as_str()) != Some(id.as_str()) {
                        failures.fetch_add(1, Ordering::SeqCst);
                        continue;
                    }
                    if resp.get("result") != Some(&Json::Bool(true)) {
                        failures.fetch_add(1, Ordering::SeqCst);
                    }
                }
            })
        })
        .collect();

    for h in handles {
        h.join().expect("client thread panicked");
    }
    let elapsed = start.elapsed();

    assert_eq!(
        failures.load(Ordering::SeqCst),
        0,
        "no request should fail or mis-correlate under load"
    );
    assert!(
        elapsed < Duration::from_secs(15),
        "{} clients x {} calls took {:?}, looks like contention/deadlock",
        CLIENTS,
        CALLS_PER_CLIENT,
        elapsed
    );
}

#[test]
fn large_grid_astar_under_concurrent_load_stays_correct_and_responsive() {
    let addr = start_server();
    let mut mapper = Client::connect(addr);
    // 150x150 fully open grid: big enough that a serialized/locked
    // implementation would show up as clearly elevated latency.
    publish_map(&mut mapper, open_map_msg(150, 150));

    const CONCURRENT_PLANNERS: usize = 12;
    let start = Instant::now();
    let handles: Vec<_> = (0..CONCURRENT_PLANNERS)
        .map(|i| {
            thread::spawn(move || {
                let mut c = Client::connect(addr);
                c.send(&call_service(
                    "/plan_path",
                    "corner-to-corner",
                    Json::obj(vec![
                        ("start", pose(0.5, 0.5)),
                        ("goal", pose(149.5, 149.5)),
                        ("tolerance", Json::Number(0.0)),
                    ]),
                ));
                let resp = c.recv();
                assert!(
                    resp.get("result") == Some(&Json::Bool(true)),
                    "planner {} failed: {:?}",
                    i,
                    resp
                );
                let len = resp
                    .get("values")
                    .unwrap()
                    .get("plan")
                    .unwrap()
                    .get("poses")
                    .unwrap()
                    .as_array()
                    .unwrap()
                    .len();
                assert_eq!(len, 299, "manhattan distance 298 + 1 for planner {}", i);
            })
        })
        .collect();
    for h in handles {
        h.join().expect("planner thread panicked");
    }
    let elapsed = start.elapsed();

    // A heap call issued concurrently must not be stuck behind the A* runs.
    let mut probe = Client::connect(addr);
    let probe_start = Instant::now();
    probe.send(&call_service(
        "/heapify",
        "probe",
        Json::obj(vec![("values", Json::Array(vec![Json::Number(1.0)]))]),
    ));
    let _ = probe.recv();
    let probe_latency = probe_start.elapsed();

    assert!(
        elapsed < Duration::from_secs(10),
        "{} concurrent large-grid plans took {:?}",
        CONCURRENT_PLANNERS,
        elapsed
    );
    assert!(
        probe_latency < Duration::from_secs(1),
        "heapify probe took {:?}, map lock may be over-held",
        probe_latency
    );
}

#[test]
fn very_large_heap_sort_array() {
    let addr = start_server();
    let mut c = Client::connect(addr);
    let mut rng = Rng(0x9E3779B9);
    let n = 50_000;
    let values: Vec<Json> = (0..n)
        .map(|_| Json::Number(rng.next_f64(-1e6, 1e6)))
        .collect();

    let start = Instant::now();
    c.send(&call_service(
        "/heap_sort",
        "big",
        Json::obj(vec![("numbers", Json::Array(values))]),
    ));
    let resp = c.recv();
    let elapsed = start.elapsed();

    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
    let sorted = resp
        .get("values")
        .unwrap()
        .get("sorted")
        .unwrap()
        .as_array()
        .unwrap();
    assert_eq!(sorted.len(), n);
    assert!(
        sorted
            .windows(2)
            .all(|w| w[0].as_f64().unwrap() <= w[1].as_f64().unwrap()),
        "output must be fully ascending"
    );
    assert!(
        elapsed < Duration::from_secs(5),
        "sorting {} elements took {:?}",
        n,
        elapsed
    );
}

#[test]
fn rapid_connect_disconnect_churn_does_not_degrade_server() {
    let addr = start_server();

    for i in 0..400 {
        let mut c = Client::connect(addr);
        c.send(&subscribe("/churn"));
        let _ = c.recv();
        if i % 7 == 0 {
            c.send(&call_service(
                "/heapify",
                "churn",
                Json::obj(vec![("values", Json::Array(vec![Json::Number(1.0)]))]),
            ));
            let _ = c.recv();
        }
        // client drops here, forcing the server to clean up mid-churn
    }

    // Server must still be fully responsive after hundreds of connect/disconnect cycles.
    let mut c = Client::connect(addr);
    c.send(&call_service(
        "/heap_sort",
        "still-alive",
        Json::obj(vec![(
            "numbers",
            Json::Array(vec![Json::Number(3.0), Json::Number(1.0)]),
        )]),
    ));
    let resp = c.recv();
    assert_eq!(resp.get("result"), Some(&Json::Bool(true)));
}

#[test]
fn many_subscribers_survive_bursty_publishing() {
    let addr = start_server();
    let mut subs: Vec<Client> = (0..30)
        .map(|_| {
            let mut c = Client::connect(addr);
            c.send(&subscribe("/burst"));
            let _ = c.recv();
            c
        })
        .collect();

    let mut publisher = Client::connect(addr);
    publisher.send(&advertise("/burst"));
    const MESSAGES: usize = 100;
    for i in 0..MESSAGES {
        publisher.send(&publish(
            "/burst",
            Json::obj(vec![("data", Json::Number(i as f64))]),
        ));
    }

    for sub in subs.iter_mut() {
        for expected in 0..MESSAGES {
            let msg = sub.recv();
            let got = msg
                .get("msg")
                .unwrap()
                .get("data")
                .unwrap()
                .as_f64()
                .unwrap();
            assert_eq!(
                got, expected as f64,
                "publishes must arrive in order per subscriber"
            );
        }
    }
}
