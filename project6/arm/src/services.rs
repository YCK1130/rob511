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
