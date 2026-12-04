use crate::json::Json;

#[derive(Debug, Clone)]
pub struct ServiceResult {
    pub result: bool,
    pub status: String,
    pub values: Json,
    pub publishes: Vec<(&'static str, Json)>,
}

impl ServiceResult {
    pub fn publishing(mut self, topic: &'static str, message: Json) -> Self {
        self.publishes.push((topic, message));
        self
    }
}

pub fn ok(values: Json) -> ServiceResult {
    ServiceResult { result: true, status: String::new(), values, publishes: vec![] }
}

pub fn err(status: impl Into<String>) -> ServiceResult {
    rejected(status, Json::Object(vec![]))
}

pub fn rejected(status: impl Into<String>, values: Json) -> ServiceResult {
    ServiceResult { result: false, status: status.into(), values, publishes: vec![] }
}

pub fn number(args: &Json, field: &str) -> Result<f64, String> {
    args.get(field)
        .and_then(Json::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| format!("'{}' must be a finite number", field))
}

pub fn optional_number(args: &Json, field: &str) -> Result<Option<f64>, String> {
    match args.get(field) {
        None => Ok(None),
        Some(_) => number(args, field).map(Some),
    }
}

pub fn numbers_json(values: &[f64]) -> Json {
    Json::Array(values.iter().copied().map(Json::Number).collect())
}

pub fn parse_numbers(value: &Json) -> Option<Vec<f64>> {
    value.as_array()?.iter().map(Json::as_f64).collect()
}

pub fn number_list(value: Option<&Json>, length: usize, what: &str) -> Result<Vec<f64>, String> {
    let malformed = || format!("{} must be a list of exactly {} numbers", what, length);
    let numbers = value.and_then(parse_numbers).ok_or_else(malformed)?;
    if numbers.len() != length || numbers.iter().any(|value| !value.is_finite()) {
        return Err(malformed());
    }
    Ok(numbers)
}

pub fn iteration_limit(args: &Json, default: u64) -> Result<u64, String> {
    match args.get("max_iterations") {
        None => Ok(default),
        Some(value) => value
            .as_f64()
            .filter(|count| count.is_finite() && *count >= 1.0)
            .map(|count| count.floor() as u64)
            .ok_or_else(|| "'max_iterations' must be an integer of at least 1".to_string()),
    }
}

pub fn positive_number(args: &Json, field: &str, default: f64) -> Result<f64, String> {
    match optional_number(args, field)? {
        None => Ok(default),
        Some(value) if value > 0.0 => Ok(value),
        Some(_) => Err(format!("'{}' must be positive", field)),
    }
}

pub fn seed(args: &Json, default: u64) -> u64 {
    args.get("seed").and_then(Json::as_f64).filter(|value| value.is_finite()).map_or(default, |value| value.to_bits())
}
