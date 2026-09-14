use crate::json::Json;
use crate::nodes::client::NodeClient;
use crate::services::{self, ServiceResult};
use std::io::Write;
use std::thread;

const HEAP_SERVICES: [&str; 2] = ["/heapify", "/heap_sort"];

pub fn heapify(args: &Json) -> ServiceResult {
    let values = match args.get("values").and_then(|value| value.as_array()) {
        Some(values) => values,
        None => return services::err("missing 'values' array"),
    };
    let numbers: Vec<f64> = values.iter().filter_map(|value| value.as_f64()).collect();
    if numbers.len() != values.len() {
        return services::err("'values' must be an array of numbers");
    }
    let heap = crate::heap::heapify(numbers);
    services::ok(Json::obj(vec![(
        "heap",
        Json::Array(heap.into_iter().map(Json::Number).collect()),
    )]))
}

pub fn heap_sort(args: &Json) -> ServiceResult {
    let numbers = match args.get("numbers").and_then(|value| value.as_array()) {
        Some(numbers) => numbers,
        None => return services::err("missing 'numbers' array"),
    };
    let number_count = numbers.len();
    let numbers: Vec<f64> = numbers.iter().filter_map(|value| value.as_f64()).collect();
    if numbers.len() != number_count {
        return services::err("'numbers' must be an array of numbers");
    }
    let sorted = crate::heap::heap_sort(numbers);
    services::ok(Json::obj(vec![(
        "sorted",
        Json::Array(sorted.into_iter().map(Json::Number).collect()),
    )]))
}

pub fn run(server_addr: &str) {
    let mut client = NodeClient::connect(
        server_addr,
        "heap_node",
        std::time::Duration::from_secs(1),
        std::time::Duration::from_secs(10),
    );
    for service in HEAP_SERVICES {
        client.advertise_service(service, "x");
    }

    loop {
        let message = match client.next_message() {
            Some(message) => message,
            None => return,
        };
        if message.get("op").and_then(|value| value.as_str()) != Some("call_service") {
            continue;
        }
        let service = message
            .get("service")
            .and_then(|value| value.as_str())
            .unwrap_or("");
        if !HEAP_SERVICES.contains(&service) {
            continue;
        }
        let service = service.to_string();
        let args = message.get("args").cloned().unwrap_or(Json::Object(vec![]));
        let call_id = message.get("id").cloned().unwrap_or(Json::Null);
        let writer = client.writer();
        thread::spawn(move || {
            let outcome = match service.as_str() {
                "/heapify" => heapify(&args),
                "/heap_sort" => heap_sort(&args),
                _ => services::err("unknown heap service"),
            };
            let response = NodeClient::service_response_message(
                &service,
                call_id,
                outcome.result,
                outcome.status,
                outcome.values,
            );
            let line = response.to_string();
            let mut stream = match writer.lock() {
                Ok(stream) => stream,
                Err(poisoned) => poisoned.into_inner(),
            };
            if writeln!(stream, "{}", line).is_err() {
                return;
            }
            let _ = stream.flush();
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    fn is_min_heap(values: &[f64]) -> bool {
        for i in 0..values.len() {
            let left = 2 * i + 1;
            let right = 2 * i + 2;
            if left < values.len() && values[i] > values[left] {
                return false;
            }
            if right < values.len() && values[i] > values[right] {
                return false;
            }
        }
        true
    }

    #[test]
    fn heapify_happy_path() {
        let result = heapify(&parse(r#"{"values":[3.0,1.0,2.0]}"#).unwrap());
        let values: Vec<f64> = result
            .values
            .get("heap")
            .unwrap()
            .as_array()
            .unwrap()
            .iter()
            .map(|value| value.as_f64().unwrap())
            .collect();
        assert!(result.result);
        assert!(is_min_heap(&values));
    }

    #[test]
    fn heapify_rejects_invalid_input() {
        assert!(!heapify(&parse(r#"{}"#).unwrap()).result);
        assert!(!heapify(&parse(r#"{"values":[1.0,"oops"]}"#).unwrap()).result);
    }

    #[test]
    fn heap_sort_happy_path() {
        let result = heap_sort(&parse(r#"{"numbers":[3.0,1.0,2.0,-5.5]}"#).unwrap());
        assert!(result.result);
        assert_eq!(
            result
                .values
                .get("sorted")
                .unwrap()
                .as_array()
                .unwrap()
                .iter()
                .map(|value| value.as_f64().unwrap())
                .collect::<Vec<_>>(),
            vec![-5.5, 1.0, 2.0, 3.0]
        );
    }
}
