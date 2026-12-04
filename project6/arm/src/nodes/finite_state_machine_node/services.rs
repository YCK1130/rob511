use crate::fsm::{Fsm, FsmDocument};
use crate::json::{self, Json};
use crate::msgs::{joint_trajectory_message, parse_joint_state};
use crate::services::{err, ok, ServiceResult};
use std::fs;
use std::path::{Path, PathBuf};

pub const JOINT_STATES: &str = "/joint_states";
pub const JOINT_TRAJECTORY: &str = "/joint_trajectory";
pub const FSM_STATUS: &str = "/fsm/status";
pub const UPDATE_LOGIC: &str = "/fsm/update_logic";
pub const GET_LOGIC: &str = "/fsm/get_logic";
pub const SET_RUNNING: &str = "/fsm/set_running";
pub const FIRE_TRANSITION: &str = "/fsm/fire_transition";
pub const SAVE_TO_FILE: &str = "/fsm/save_to_file";
pub const LOAD_FROM_FILE: &str = "/fsm/load_from_file";
pub const LIST_SAVED: &str = "/fsm/list_saved";

pub const FSM_SERVICES: [(&str, &str); 7] = [
    (UPDATE_LOGIC, "fsm/UpdateLogic"),
    (GET_LOGIC, "fsm/GetLogic"),
    (SET_RUNNING, "std_srvs/SetBool"),
    (FIRE_TRANSITION, "fsm/FireTransition"),
    (SAVE_TO_FILE, "fsm/SaveToFile"),
    (LOAD_FROM_FILE, "fsm/LoadFromFile"),
    (LIST_SAVED, "fsm/ListSaved"),
];

pub struct FsmNode {
    machine: Option<Fsm>,
    running: bool,
    directory: PathBuf,
}

fn valid_identifier(identifier: &str) -> bool {
    (1..=64).contains(&identifier.len()) && identifier.bytes().all(|byte| byte.is_ascii_alphanumeric() || byte == b'_' || byte == b'-')
}

fn identifier(args: &Json) -> Result<&str, String> {
    args.get("identifier")
        .and_then(Json::as_str)
        .filter(|identifier| valid_identifier(identifier))
        .ok_or_else(|| "'identifier' must match [A-Za-z0-9_-]{1,64}".to_string())
}

fn optional_string(value: Option<&str>) -> Json {
    value.map(|text| Json::String(text.to_string())).unwrap_or(Json::Null)
}

fn document_fields(args: &Json) -> Json {
    Json::obj(vec![
        ("initial_state", args.get("initial_state").cloned().unwrap_or(Json::Null)),
        ("states", args.get("states").cloned().unwrap_or(Json::Null)),
    ])
}

impl FsmNode {
    pub fn new(directory: PathBuf) -> FsmNode {
        FsmNode { machine: None, running: false, directory }
    }

    pub fn handle(&mut self, service: &str, args: &Json, now: f64) -> Option<ServiceResult> {
        Some(match service {
            UPDATE_LOGIC => self.update_logic(args, now),
            GET_LOGIC => self.get_logic(),
            SET_RUNNING => self.set_running(args),
            FIRE_TRANSITION => self.fire_transition(args, now),
            SAVE_TO_FILE => self.save_to_file(args),
            LOAD_FROM_FILE => self.load_from_file(args),
            LIST_SAVED => self.list_saved(),
            _ => return None,
        })
    }

    pub fn on_joint_states(&mut self, message: &Json, now: f64) -> Option<Json> {
        if !self.running {
            return None;
        }
        let positions = parse_joint_state(message)?.positions.into_iter().collect();
        let targets = self.machine.as_mut()?.on_joint_states(&positions, now)?;
        Some(joint_trajectory_message(&targets))
    }

    pub fn status(&self, now: f64) -> Json {
        let machine = self.machine.as_ref();
        Json::obj(vec![
            ("current_state", optional_string(machine.map(|fsm| fsm.current_state().name.as_str()))),
            ("time_in_state", Json::Number(machine.map_or(0.0, |fsm| fsm.time_in_state(now)))),
            ("last_transition", optional_string(machine.and_then(Fsm::last_transition))),
            ("running", Json::Bool(self.running)),
        ])
    }

    fn current_trajectory(&self) -> Option<Json> {
        self.machine.as_ref().map(|fsm| joint_trajectory_message(&fsm.current_target()))
    }

    fn with_current_target(&self, outcome: ServiceResult) -> ServiceResult {
        match self.current_trajectory() {
            Some(trajectory) => outcome.publishing(JOINT_TRAJECTORY, trajectory),
            None => outcome,
        }
    }

    fn update_logic(&mut self, args: &Json, now: f64) -> ServiceResult {
        let document = match FsmDocument::from_json(args) {
            Ok(document) => document,
            Err(error) => return err(error),
        };
        let fsm = Fsm::start(document, now);
        let current = Json::String(fsm.current_state().name.clone());
        self.machine = Some(fsm);
        self.running = true;
        self.with_current_target(ok(Json::obj(vec![("current_state", current)])))
    }

    fn get_logic(&self) -> ServiceResult {
        match &self.machine {
            Some(fsm) => ok(fsm.document().to_json()),
            None => err("no FSM has been deployed"),
        }
    }

    fn set_running(&mut self, args: &Json) -> ServiceResult {
        let resumed = match args.get("data") {
            None => false,
            Some(data) => match data.as_bool() {
                Some(running) => {
                    let resumed = running && !self.running;
                    self.running = running;
                    resumed
                }
                None => return err("'data' must be a boolean"),
            },
        };
        let outcome = ok(Json::obj(vec![("running", Json::Bool(self.running))]));
        if resumed {
            self.with_current_target(outcome)
        } else {
            outcome
        }
    }

    fn fire_transition(&mut self, args: &Json, now: f64) -> ServiceResult {
        if !self.running {
            return err("the FSM is stopped");
        }
        let Some(transition) = args.get("transition").and_then(Json::as_str) else { return err("'transition' must be a string") };
        let Some(fsm) = self.machine.as_mut() else { return err("no FSM has been deployed") };
        match fsm.fire(transition, now) {
            Ok(targets) => {
                let current = Json::String(fsm.current_state().name.clone());
                ok(Json::obj(vec![("current_state", current)])).publishing(JOINT_TRAJECTORY, joint_trajectory_message(&targets))
            }
            Err(error) => err(error),
        }
    }

    fn path_for(&self, identifier: &str) -> PathBuf {
        self.directory.join(format!("{}.json", identifier))
    }

    fn save_to_file(&self, args: &Json) -> ServiceResult {
        let identifier = match identifier(args) {
            Ok(identifier) => identifier,
            Err(error) => return err(error),
        };
        let path = self.path_for(identifier);
        let written = fs::create_dir_all(&self.directory).and_then(|_| fs::write(&path, format!("{}\n", document_fields(args))));
        match written {
            Ok(()) => ok(Json::obj(vec![("path", Json::String(path.display().to_string()))])),
            Err(error) => err(format!("could not write {}: {}", path.display(), error)),
        }
    }

    fn load_from_file(&self, args: &Json) -> ServiceResult {
        let identifier = match identifier(args) {
            Ok(identifier) => identifier,
            Err(error) => return err(error),
        };
        let path = self.path_for(identifier);
        let Ok(text) = fs::read_to_string(&path) else { return err(format!("no saved FSM '{}'", identifier)) };
        match json::parse(text.trim()) {
            Ok(document) => ok(document_fields(&document)),
            Err(_) => err(format!("{} is not valid JSON", path.display())),
        }
    }

    fn list_saved(&self) -> ServiceResult {
        let mut identifiers: Vec<String> = fs::read_dir(&self.directory)
            .map(|entries| entries.filter_map(|entry| saved_identifier(&entry.ok()?.path())).collect())
            .unwrap_or_default();
        identifiers.sort();
        ok(Json::obj(vec![("identifiers", Json::Array(identifiers.into_iter().map(Json::String).collect()))]))
    }
}

fn saved_identifier(path: &Path) -> Option<String> {
    if path.extension()? != "json" {
        return None;
    }
    let stem = path.file_stem()?.to_str()?;
    valid_identifier(stem).then(|| stem.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::json::parse;
    use crate::msgs::parse_joint_trajectory;

    const WAVE: &str = r#"{"initial_state":"home","states":[
        {"name":"home","target":{"joint_names":["j"],"positions":[0]},"epsilon":0.1,"on_arrival":"go","transitions":[{"name":"go","next_state":"up"}]},
        {"name":"up","target":{"joint_names":["j"],"positions":[1]},"epsilon":0.1,"transitions":[{"name":"back","next_state":"home"}]}]}"#;

    fn call(node: &mut FsmNode, service: &str, args: &str) -> ServiceResult {
        node.handle(service, &parse(args).unwrap(), 0.0).unwrap()
    }

    fn published_target(outcome: &ServiceResult) -> Vec<(String, f64)> {
        let (topic, message) = &outcome.publishes[0];
        assert_eq!(*topic, JOINT_TRAJECTORY);
        parse_joint_trajectory(message).unwrap()
    }

    fn joint_state(q: f64) -> Json {
        parse(&format!(r#"{{"name":["j"],"position":[{}]}}"#, q)).unwrap()
    }

    fn scratch_directory(name: &str) -> PathBuf {
        let directory = std::env::temp_dir().join(format!("urdf_fk_fsm_{}_{}", name, std::process::id()));
        let _ = fs::remove_dir_all(&directory);
        directory
    }

    #[test]
    fn update_logic_deploys_runs_and_publishes_the_initial_target() {
        let mut node = FsmNode::new(scratch_directory("update"));
        let deployed = call(&mut node, UPDATE_LOGIC, WAVE);
        assert_eq!(deployed.values.to_string(), r#"{"current_state":"home"}"#);
        assert_eq!(published_target(&deployed), vec![("j".to_string(), 0.0)]);
        assert!(!call(&mut node, UPDATE_LOGIC, r#"{"initial_state":"x","states":[]}"#).result);
        assert_eq!(call(&mut node, GET_LOGIC, "{}").values.get("initial_state").and_then(Json::as_str), Some("home"));
        let next = node.on_joint_states(&joint_state(0.05), 1.0).unwrap();
        assert_eq!(parse_joint_trajectory(&next), Some(vec![("j".to_string(), 1.0)]));
        assert_eq!(node.on_joint_states(&joint_state(1.0), 2.0), None);
        assert_eq!(node.status(2.5).to_string(), r#"{"current_state":"up","time_in_state":1.5,"last_transition":"go","running":true}"#);
    }

    #[test]
    fn stopping_freezes_arrivals_and_rejects_fired_transitions() {
        let mut node = FsmNode::new(scratch_directory("stop"));
        assert_eq!(node.status(0.0).to_string(), r#"{"current_state":null,"time_in_state":0,"last_transition":null,"running":false}"#);
        call(&mut node, UPDATE_LOGIC, WAVE);
        assert_eq!(call(&mut node, SET_RUNNING, r#"{"data":false}"#).values.to_string(), r#"{"running":false}"#);
        assert_eq!(node.on_joint_states(&joint_state(0.0), 1.0), None);
        assert!(!call(&mut node, FIRE_TRANSITION, r#"{"transition":"go"}"#).result);
        assert_eq!(call(&mut node, SET_RUNNING, "{}").values.to_string(), r#"{"running":false}"#);
        let resumed = call(&mut node, SET_RUNNING, r#"{"data":true}"#);
        assert_eq!(published_target(&resumed), vec![("j".to_string(), 0.0)]);
        let fired = call(&mut node, FIRE_TRANSITION, r#"{"transition":"go"}"#);
        assert_eq!(published_target(&fired), vec![("j".to_string(), 1.0)]);
        assert!(!call(&mut node, FIRE_TRANSITION, r#"{"transition":"go"}"#).result);
    }

    #[test]
    fn saved_documents_round_trip_unvalidated_and_list_sorted() {
        let directory = scratch_directory("files");
        let mut node = FsmNode::new(directory.clone());
        assert_eq!(call(&mut node, LIST_SAVED, "{}").values.to_string(), r#"{"identifiers":[]}"#);
        let saved = call(&mut node, SAVE_TO_FILE, r#"{"identifier":"zeta","initial_state":"draft","states":[]}"#);
        assert!(saved.result);
        call(&mut node, SAVE_TO_FILE, &WAVE.replacen('{', r#"{"identifier":"alpha-1","#, 1));
        assert_eq!(call(&mut node, LIST_SAVED, "{}").values.to_string(), r#"{"identifiers":["alpha-1","zeta"]}"#);
        assert_eq!(call(&mut node, LOAD_FROM_FILE, r#"{"identifier":"zeta"}"#).values.to_string(), r#"{"initial_state":"draft","states":[]}"#);
        assert_eq!(node.status(0.0).get("current_state"), Some(&Json::Null));
        for bad in [r#"{"identifier":"../x"}"#, r#"{"identifier":""}"#, r#"{"identifier":"missing"}"#, "{}"] {
            assert!(!call(&mut node, LOAD_FROM_FILE, bad).result, "{bad}");
        }
        assert!(!call(&mut node, SAVE_TO_FILE, r#"{"identifier":"a/b","states":[]}"#).result);
        let _ = fs::remove_dir_all(directory);
    }
}
