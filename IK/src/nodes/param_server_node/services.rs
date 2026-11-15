use crate::json::Json;
use crate::services::{err, ok, rejected, ServiceResult};
use std::collections::HashMap;

pub const SET_PARAM: &str = "/param_server/set_param";
pub const GET_PARAM: &str = "/param_server/get_param";
pub const GET_PARAM_VERSION: &str = "/param_server/get_param_version";

#[derive(Default)]
pub struct ParamStore {
    entries: HashMap<String, (Json, u64)>,
}

impl ParamStore {
    pub fn handle(&mut self, service: &str, args: &Json) -> Option<ServiceResult> {
        match service {
            SET_PARAM => Some(self.set(args)),
            GET_PARAM => Some(self.get(args)),
            GET_PARAM_VERSION => Some(self.version(args)),
            _ => None,
        }
    }

    fn set(&mut self, args: &Json) -> ServiceResult {
        let Some(name) = parameter_name(args) else { return err("'name' must be a string") };
        let value = args.get("value").cloned().unwrap_or(Json::Null);
        let entry = self.entries.entry(name.to_string()).or_insert((Json::Null, 0));
        entry.0 = value;
        entry.1 += 1;
        ok(Json::obj(vec![("version", Json::Number(entry.1 as f64))]))
    }

    fn get(&self, args: &Json) -> ServiceResult {
        let Some(name) = parameter_name(args) else { return never_set("'name' must be a string") };
        match self.entries.get(name) {
            Some((value, version)) => ok(value_and_version(value.clone(), *version)),
            None => never_set(&format!("parameter '{}' has never been set", name)),
        }
    }

    fn version(&self, args: &Json) -> ServiceResult {
        let Some(name) = parameter_name(args) else { return err("'name' must be a string") };
        let version = self.entries.get(name).map_or(0, |(_, version)| *version);
        ok(Json::obj(vec![("version", Json::Number(version as f64))]))
    }
}

fn parameter_name(args: &Json) -> Option<&str> {
    args.get("name").and_then(Json::as_str)
}

fn value_and_version(value: Json, version: u64) -> Json {
    Json::obj(vec![("value", value), ("version", Json::Number(version as f64))])
}

fn never_set(status: &str) -> ServiceResult {
    rejected(status, value_and_version(Json::Null, 0))
}

pub fn get_request(name: &str) -> Json {
    Json::obj(vec![("name", Json::String(name.into()))])
}

pub fn parse_version(values: &Json) -> Option<u64> {
    values.get("version").and_then(Json::as_f64).map(|version| version as u64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    fn call(store: &mut ParamStore, service: &str, args: &str) -> ServiceResult {
        store.handle(service, &parse(args).unwrap()).unwrap()
    }

    #[test]
    fn versions_count_per_name_from_one() {
        let mut store = ParamStore::default();
        assert_eq!(parse_version(&call(&mut store, SET_PARAM, r#"{"name":"a","value":1}"#).values), Some(1));
        assert_eq!(parse_version(&call(&mut store, SET_PARAM, r#"{"name":"a","value":2}"#).values), Some(2));
        assert_eq!(parse_version(&call(&mut store, SET_PARAM, r#"{"name":"b","value":3}"#).values), Some(1));
        let got = call(&mut store, GET_PARAM, r#"{"name":"a"}"#);
        assert!(got.result);
        assert_eq!(got.values.get("value"), Some(&Json::Number(2.0)));
        assert_eq!(parse_version(&got.values), Some(2));
    }

    #[test]
    fn values_are_stored_exactly_and_never_interpreted() {
        let mut store = ParamStore::default();
        for value in [r#"{"nested":[1,null,"<robot>"]}"#, "null", r#""<not xml""#, "[]"] {
            call(&mut store, SET_PARAM, &format!(r#"{{"name":"p","value":{value}}}"#));
            assert_eq!(call(&mut store, GET_PARAM, r#"{"name":"p"}"#).values.get("value"), Some(&parse(value).unwrap()));
        }
        call(&mut store, SET_PARAM, r#"{"name":"missing_value"}"#);
        assert_eq!(call(&mut store, GET_PARAM, r#"{"name":"missing_value"}"#).values.get("value"), Some(&Json::Null));
    }

    #[test]
    fn invalid_names_are_rejected_and_store_nothing() {
        let mut store = ParamStore::default();
        for args in [r#"{"value":1}"#, r#"{"name":3,"value":1}"#, r#"{"name":null,"value":1}"#, r#"{"name":["a"],"value":1}"#] {
            let response = call(&mut store, SET_PARAM, args);
            assert!(!response.result && !response.status.is_empty(), "{args}");
        }
        assert!(store.entries.is_empty());
    }

    #[test]
    fn version_queries_skip_the_value() {
        let mut store = ParamStore::default();
        assert_eq!(call(&mut store, GET_PARAM_VERSION, r#"{"name":"robot_description"}"#).values.to_string(), r#"{"version":0}"#);
        call(&mut store, SET_PARAM, r#"{"name":"robot_description","value":"<robot/>"}"#);
        call(&mut store, SET_PARAM, r#"{"name":"robot_description","value":"<robot/>"}"#);
        assert_eq!(call(&mut store, GET_PARAM_VERSION, r#"{"name":"robot_description"}"#).values.to_string(), r#"{"version":2}"#);
        assert!(!call(&mut store, GET_PARAM_VERSION, r#"{"name":7}"#).result);
    }

    #[test]
    fn never_set_names_report_null_and_version_zero() {
        let mut store = ParamStore::default();
        let response = call(&mut store, GET_PARAM, r#"{"name":"robot_description"}"#);
        assert!(!response.result && !response.status.is_empty());
        assert_eq!(response.values.to_string(), r#"{"value":null,"version":0}"#);
    }
}
