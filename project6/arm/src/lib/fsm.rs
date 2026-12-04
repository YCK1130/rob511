use crate::json::Json;
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, PartialEq)]
pub struct Target {
    pub joint_names: Vec<String>,
    pub positions: Vec<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Transition {
    pub name: String,
    pub next_state: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct State {
    pub name: String,
    pub target: Target,
    pub epsilon: f64,
    pub on_arrival: Option<String>,
    pub transitions: Vec<Transition>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FsmDocument {
    pub initial_state: String,
    pub states: Vec<State>,
}

fn string_field(value: &Json, field: &str) -> Result<String, String> {
    value.get(field).and_then(Json::as_str).map(str::to_string).ok_or_else(|| format!("'{}' must be a string", field))
}

fn array_field<'a>(value: &'a Json, field: &str) -> Result<&'a Vec<Json>, String> {
    value.get(field).and_then(Json::as_array).ok_or_else(|| format!("'{}' must be an array", field))
}

fn strings_json(values: &[String]) -> Json {
    Json::Array(values.iter().cloned().map(Json::String).collect())
}

impl Target {
    fn from_json(value: &Json) -> Result<Target, String> {
        let joint_names = array_field(value, "joint_names")?
            .iter()
            .map(|name| name.as_str().map(str::to_string).ok_or("'joint_names' must hold strings"))
            .collect::<Result<Vec<_>, _>>()?;
        let positions = array_field(value, "positions")?
            .iter()
            .map(|q| q.as_f64().filter(|q| q.is_finite()).ok_or("'positions' must hold finite numbers"))
            .collect::<Result<Vec<_>, _>>()?;
        if joint_names.len() != positions.len() {
            return Err("'joint_names' and 'positions' differ in length".into());
        }
        Ok(Target { joint_names, positions })
    }

    fn to_json(&self) -> Json {
        Json::obj(vec![
            ("joint_names", strings_json(&self.joint_names)),
            ("positions", Json::Array(self.positions.iter().copied().map(Json::Number).collect())),
        ])
    }

    pub fn pairs(&self) -> Vec<(String, f64)> {
        self.joint_names.iter().cloned().zip(self.positions.iter().copied()).collect()
    }

    fn reached(&self, positions: &HashMap<String, f64>, epsilon: f64) -> bool {
        self.joint_names
            .iter()
            .zip(&self.positions)
            .all(|(name, target)| positions.get(name).is_some_and(|q| (q - target).abs() <= epsilon))
    }
}

impl State {
    fn from_json(value: &Json) -> Result<State, String> {
        let name = string_field(value, "name")?;
        let target = Target::from_json(value.get("target").ok_or_else(|| format!("state '{}' has no target", name))?)?;
        let epsilon = value.get("epsilon").and_then(Json::as_f64).ok_or_else(|| format!("state '{}' has no numeric epsilon", name))?;
        let on_arrival = match value.get("on_arrival") {
            None | Some(Json::Null) => None,
            Some(_) => Some(string_field(value, "on_arrival")?),
        };
        let transitions = match value.get("transitions") {
            None => vec![],
            Some(_) => array_field(value, "transitions")?
                .iter()
                .map(|transition| Ok(Transition { name: string_field(transition, "name")?, next_state: string_field(transition, "next_state")? }))
                .collect::<Result<Vec<_>, String>>()?,
        };
        Ok(State { name, target, epsilon, on_arrival, transitions })
    }

    fn to_json(&self) -> Json {
        let mut fields = vec![
            ("name", Json::String(self.name.clone())),
            ("target", self.target.to_json()),
            ("epsilon", Json::Number(self.epsilon)),
        ];
        if let Some(on_arrival) = &self.on_arrival {
            fields.push(("on_arrival", Json::String(on_arrival.clone())));
        }
        let transitions = self
            .transitions
            .iter()
            .map(|transition| Json::obj(vec![("name", Json::String(transition.name.clone())), ("next_state", Json::String(transition.next_state.clone()))]))
            .collect();
        fields.push(("transitions", Json::Array(transitions)));
        Json::obj(fields)
    }

    fn transition(&self, name: &str) -> Option<&Transition> {
        self.transitions.iter().find(|transition| transition.name == name)
    }
}

impl FsmDocument {
    pub fn from_json(value: &Json) -> Result<FsmDocument, String> {
        let document = FsmDocument {
            initial_state: string_field(value, "initial_state")?,
            states: array_field(value, "states")?.iter().map(State::from_json).collect::<Result<_, _>>()?,
        };
        document.validate()?;
        Ok(document)
    }

    pub fn to_json(&self) -> Json {
        Json::obj(vec![
            ("initial_state", Json::String(self.initial_state.clone())),
            ("states", Json::Array(self.states.iter().map(State::to_json).collect())),
        ])
    }

    fn validate(&self) -> Result<(), String> {
        if self.states.is_empty() {
            return Err("an FSM needs at least one state".into());
        }
        let mut names = HashSet::new();
        for state in &self.states {
            if !names.insert(state.name.as_str()) {
                return Err(format!("state '{}' is defined twice", state.name));
            }
        }
        for state in &self.states {
            if !(state.epsilon >= 0.0) {
                return Err(format!("state '{}' has a negative epsilon", state.name));
            }
            let mut transitions = HashSet::new();
            for transition in &state.transitions {
                if !transitions.insert(transition.name.as_str()) {
                    return Err(format!("state '{}' defines transition '{}' twice", state.name, transition.name));
                }
                if !names.contains(transition.next_state.as_str()) {
                    return Err(format!("transition '{}' leads to unknown state '{}'", transition.name, transition.next_state));
                }
            }
            if let Some(on_arrival) = &state.on_arrival {
                if !transitions.contains(on_arrival.as_str()) {
                    return Err(format!("state '{}' has no transition '{}' for on_arrival", state.name, on_arrival));
                }
            }
        }
        if !names.contains(self.initial_state.as_str()) {
            return Err(format!("initial_state '{}' is not a state", self.initial_state));
        }
        Ok(())
    }

    fn index_of(&self, name: &str) -> usize {
        self.states.iter().position(|state| state.name == name).expect("validated state name")
    }
}

#[derive(Debug, Clone)]
pub struct Fsm {
    document: FsmDocument,
    current: usize,
    entered_at: f64,
    last_transition: Option<String>,
}

impl Fsm {
    pub fn start(document: FsmDocument, now: f64) -> Fsm {
        let current = document.index_of(&document.initial_state);
        Fsm { document, current, entered_at: now, last_transition: None }
    }

    pub fn document(&self) -> &FsmDocument {
        &self.document
    }

    pub fn current_state(&self) -> &State {
        &self.document.states[self.current]
    }

    pub fn current_target(&self) -> Vec<(String, f64)> {
        self.current_state().target.pairs()
    }

    pub fn time_in_state(&self, now: f64) -> f64 {
        (now - self.entered_at).max(0.0)
    }

    pub fn last_transition(&self) -> Option<&str> {
        self.last_transition.as_deref()
    }

    pub fn fire(&mut self, transition: &str, now: f64) -> Result<Vec<(String, f64)>, String> {
        let state = self.current_state();
        let next = state.transition(transition).ok_or_else(|| format!("state '{}' has no transition '{}'", state.name, transition))?;
        self.current = self.document.index_of(&next.next_state);
        self.entered_at = now;
        self.last_transition = Some(transition.to_string());
        Ok(self.current_target())
    }

    pub fn on_joint_states(&mut self, positions: &HashMap<String, f64>, now: f64) -> Option<Vec<(String, f64)>> {
        let state = self.current_state();
        let on_arrival = state.on_arrival.clone()?;
        if !state.target.reached(positions, state.epsilon) {
            return None;
        }
        self.fire(&on_arrival, now).ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;

    const WAVE: &str = r#"{"initial_state":"home","states":[
        {"name":"home","target":{"joint_names":["shoulder","elbow"],"positions":[0,0]},"epsilon":0.02,"on_arrival":"to_wave","transitions":[{"name":"to_wave","next_state":"wave"}]},
        {"name":"wave","target":{"joint_names":["shoulder","elbow"],"positions":[0.8,-0.5]},"epsilon":0.02,"on_arrival":"to_home","transitions":[{"name":"to_home","next_state":"home"},{"name":"stay","next_state":"wave"}]}]}"#;

    fn document() -> FsmDocument {
        FsmDocument::from_json(&parse(WAVE).unwrap()).unwrap()
    }

    fn positions(pairs: &[(&str, f64)]) -> HashMap<String, f64> {
        pairs.iter().map(|(name, q)| (name.to_string(), *q)).collect()
    }

    #[test]
    fn documents_round_trip() {
        let document = document();
        assert_eq!(FsmDocument::from_json(&document.to_json()), Ok(document));
    }

    #[test]
    fn invalid_documents_are_rejected() {
        let cases = [
            WAVE.replace(r#""initial_state":"home""#, r#""initial_state":"nowhere""#),
            WAVE.replace(r#""name":"wave","#, r#""name":"home","#),
            WAVE.replace(r#""next_state":"wave"}]"#, r#""next_state":"gone"}]"#),
            WAVE.replace(r#""on_arrival":"to_home""#, r#""on_arrival":"missing""#),
            WAVE.replace(r#""name":"stay""#, r#""name":"to_home""#),
            WAVE.replace(r#""epsilon":0.02,"on_arrival":"to_wave""#, r#""epsilon":-1,"on_arrival":"to_wave""#),
            WAVE.replace("[0.8,-0.5]", "[0.8]"),
            r#"{"initial_state":"a","states":[]}"#.to_string(),
        ];
        for case in cases {
            assert!(FsmDocument::from_json(&parse(&case).unwrap()).is_err(), "{case}");
        }
    }

    #[test]
    fn arrival_follows_on_arrival_and_publishes_the_next_target() {
        let mut fsm = Fsm::start(document(), 1.0);
        assert_eq!(fsm.current_target(), vec![("shoulder".to_string(), 0.0), ("elbow".to_string(), 0.0)]);
        assert_eq!(fsm.on_joint_states(&positions(&[("shoulder", 0.5), ("elbow", 0.0)]), 2.0), None);
        assert_eq!(fsm.on_joint_states(&positions(&[("shoulder", 0.0)]), 2.0), None);
        let next = fsm.on_joint_states(&positions(&[("shoulder", 0.01), ("elbow", -0.01)]), 3.0);
        assert_eq!(next, Some(vec![("shoulder".to_string(), 0.8), ("elbow".to_string(), -0.5)]));
        assert_eq!((fsm.current_state().name.as_str(), fsm.last_transition()), ("wave", Some("to_wave")));
        assert_eq!(fsm.time_in_state(3.5), 0.5);
    }

    #[test]
    fn fire_takes_only_transitions_of_the_current_state() {
        let mut fsm = Fsm::start(document(), 0.0);
        assert!(fsm.fire("to_home", 1.0).is_err());
        assert!(fsm.fire("to_wave", 1.0).is_ok());
        assert!(fsm.fire("stay", 2.0).is_ok());
        assert_eq!(fsm.current_state().name, "wave");
    }
}
