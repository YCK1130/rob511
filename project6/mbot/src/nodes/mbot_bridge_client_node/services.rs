use crate::grid_planner::{headings, plan, DEFAULT_CLEARANCE};
use crate::json::Json;
use crate::mbot_bridge::MbotLink;
use crate::mbot_msgs::{parse_path, path_message, slam_reset_message, stop_message, Pose2D, DEFAULT_SLAM_RESET_CHANNEL, SLAM_MAP, SLAM_POSE};
use crate::occupancy::OccupancyGrid;
use crate::services::{err, ok, optional_number, ServiceResult};
use crate::websocket::Endpoint;
use super::mission::{Delivery, Mission, DEFAULT_TOLERANCE, TOLERANCE_RANGE, WAYPOINT_TIMEOUT};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

pub const GLOBAL_POSE: &str = "/global_pose";
pub const STATUS: &str = "/mbot/status";
pub const GET_MAP: &str = "/mbot/get_map";
pub const PLAN_PATH: &str = "/mbot/plan_path";
pub const SEND_PATH: &str = "/mbot/send_path";
pub const STOP: &str = "/mbot/stop";
pub const RESET_SLAM: &str = "/mbot/reset_slam";
pub const SERVICES: [(&str, &str); 5] = [(GET_MAP, "mbot/GetMap"), (PLAN_PATH, "mbot/PlanPath"), (SEND_PATH, "mbot/SendPath"), (STOP, "std_srvs/Empty"), (RESET_SLAM, "mbot/ResetSlam")];

const MAX_CLEARANCE: f64 = 1.0;
const STOP_REPEATS: usize = 4;
const STOP_SPACING: Duration = Duration::from_millis(50);

#[derive(Default)]
pub struct Navigator {
    endpoint: Option<Endpoint>,
    pose: Option<Pose2D>,
    odometry: Option<Pose2D>,
    connected: bool,
    error: String,
    mission: Option<Mission>,
}

impl Navigator {
    pub fn set_endpoint(&mut self, value: &Json) {
        match Endpoint::from_json(value) {
            Ok(endpoint) if self.endpoint.as_ref() == Some(&endpoint) => {}
            Ok(endpoint) => {
                self.endpoint = Some(endpoint);
                self.forget("connecting");
            }
            Err(reason) => {
                self.endpoint = None;
                self.forget(&format!("external_robot: {reason}"));
            }
        }
    }

    fn forget(&mut self, reason: &str) {
        self.pose = None;
        self.odometry = None;
        self.connected = false;
        self.error = reason.to_string();
        self.mission = None;
    }

    pub fn endpoint(&self) -> Option<Endpoint> {
        self.endpoint.clone()
    }

    pub fn record_pose(&mut self, endpoint: &Endpoint, outcome: Result<Json, String>) -> Option<Json> {
        if self.endpoint.as_ref() != Some(endpoint) {
            return None;
        }
        let pose = outcome.and_then(|data| Pose2D::from_json(&data).ok_or_else(|| "SLAM_POSE has no finite x and y".to_string()));
        match pose {
            Ok(pose) => {
                self.pose = Some(pose);
                self.connected = true;
                self.error.clear();
                Some(pose.global_pose())
            }
            Err(reason) => {
                self.connected = false;
                self.error = reason;
                None
            }
        }
    }

    pub fn record_odometry(&mut self, endpoint: &Endpoint, outcome: Result<Json, String>) {
        if self.endpoint.as_ref() == Some(endpoint) {
            self.odometry = outcome.ok().and_then(|data| Pose2D::from_json(&data));
        }
    }

    pub fn status_message(&self) -> Json {
        Json::obj(vec![
            ("connected", Json::Bool(self.connected)),
            ("url", Json::String(self.endpoint.as_ref().map(Endpoint::url).unwrap_or_default())),
            ("error", Json::String(self.error.clone())),
            ("pose", self.pose.map(Pose2D::to_json).unwrap_or(Json::Null)),
            ("odometry", self.odometry.map(Pose2D::to_json).unwrap_or(Json::Null)),
            ("mission", self.mission.as_ref().map(Mission::to_json).unwrap_or(Json::Null)),
        ])
    }

    pub fn advance(&mut self, now: Instant) -> Vec<Json> {
        match (self.pose, self.mission.as_mut()) {
            (Some(pose), Some(mission)) if self.connected => mission.advance(pose, now),
            _ => vec![],
        }
    }

    pub fn handle(&mut self, service: &str, args: &Json, link: Option<&dyn MbotLink>) -> Option<ServiceResult> {
        if !SERVICES.iter().any(|(name, _)| *name == service) {
            return None;
        }
        let Some(link) = link else { return Some(err("set external_robot to the MBot Bridge host and port first")) };
        let outcome = match service {
            GET_MAP => get_map(link),
            PLAN_PATH => self.plan_path(link, args),
            SEND_PATH => self.send_path(link, args),
            RESET_SLAM => self.reset_slam(link, args),
            _ => self.stop(link),
        };
        Some(outcome.unwrap_or_else(err))
    }

    fn stop(&mut self, link: &dyn MbotLink) -> Result<ServiceResult, String> {
        if let Some(mission) = self.mission.as_mut() {
            mission.stop();
        }
        link.publish(&stop_message())?;
        let fresh = link.request(SLAM_POSE).ok().and_then(|data| Pose2D::from_json(&data));
        let hold = fresh.or(self.pose).map(Pose2D::wrapped);
        if let Some(pose) = hold {
            link.publish(&path_message(&[pose]))?;
        }
        for _ in 0..STOP_REPEATS {
            thread::sleep(STOP_SPACING);
            link.publish(&stop_message())?;
        }
        Ok(ok(Json::obj(vec![("held_at", hold.map(Pose2D::to_json).unwrap_or(Json::Null))])))
    }

    fn reset_slam(&mut self, link: &dyn MbotLink, args: &Json) -> Result<ServiceResult, String> {
        let channel = match args.get("channel") {
            None => DEFAULT_SLAM_RESET_CHANNEL,
            Some(value) => value.as_str().map(str::trim).filter(|name| !name.is_empty()).ok_or("'channel' must be a non-empty LCM channel name")?,
        };
        if let Some(mission) = self.mission.as_mut() {
            mission.stop();
        }
        let utime = SystemTime::now().duration_since(UNIX_EPOCH).map(|elapsed| elapsed.as_micros() as f64).unwrap_or(0.0);
        link.publish(&slam_reset_message(channel, utime))?;
        self.pose = None;
        Ok(ok(Json::obj(vec![("channel", Json::String(channel.into()))])))
    }

    fn plan_path(&mut self, link: &dyn MbotLink, args: &Json) -> Result<ServiceResult, String> {
        let goal = args.get("goal").and_then(Pose2D::from_json).ok_or("'goal' must be {x, y} in the SLAM map frame")?;
        let clearance = optional_number(args, "clearance")?.unwrap_or(DEFAULT_CLEARANCE);
        if !(0.0..=MAX_CLEARANCE).contains(&clearance) {
            return Err(format!("'clearance' must be from 0 to {MAX_CLEARANCE} m"));
        }
        let grid = fetch_map(link)?;
        let pose = Pose2D::from_json(&link.request(SLAM_POSE)?).ok_or("SLAM_POSE has no finite x and y")?;
        self.pose = Some(pose);
        let points = plan(&grid, (pose.x, pose.y), (goal.x, goal.y), clearance)?;
        let path: Vec<Json> = points.iter().zip(headings(&points, pose.theta)).map(|((x, y), theta)| Pose2D { x: *x, y: *y, theta }.wrapped().to_json()).collect();
        Ok(ok(Json::obj(vec![("path", Json::Array(path)), ("clearance", Json::Number(clearance))])))
    }
}

impl Navigator {
    fn send_path(&mut self, link: &dyn MbotLink, args: &Json) -> Result<ServiceResult, String> {
        let path = parse_path(args.get("path").unwrap_or(&Json::Null))?;
        let delivery = Delivery::from_json(args.get("mode"))?;
        let hold_heading = match args.get("hold_heading") {
            None => true,
            Some(value) => value.as_bool().ok_or("'hold_heading' must be true or false")?,
        };
        let tolerance = optional_number(args, "tolerance")?.unwrap_or(DEFAULT_TOLERANCE);
        if !(TOLERANCE_RANGE.0..=TOLERANCE_RANGE.1).contains(&tolerance) {
            return Err(format!("'tolerance' must be from {} to {} m", TOLERANCE_RANGE.0, TOLERANCE_RANGE.1));
        }
        let grid = fetch_map(link)?;
        for (index, pose) in path.iter().enumerate() {
            grid.check_free(pose.x, pose.y).map_err(|reason| format!("waypoint {}: {reason}", index + 1))?;
        }
        let pose = Pose2D::from_json(&link.request(SLAM_POSE)?).ok_or("SLAM_POSE has no finite x and y")?;
        self.pose = Some(pose);
        self.connected = true;
        let path = match delivery {
            Delivery::Whole if hold_heading => with_held_heading(path, pose.theta),
            _ => path,
        };
        let mut mission = Mission::new(path, tolerance, WAYPOINT_TIMEOUT, delivery);
        for message in mission.advance(pose, Instant::now()) {
            link.publish(&message)?;
        }
        let progress = mission.to_json();
        self.mission = Some(mission);
        Ok(ok(progress))
    }
}

fn with_held_heading(mut path: Vec<Pose2D>, theta: f64) -> Vec<Pose2D> {
    let last = path.len() - 1;
    for waypoint in &mut path[..last] {
        waypoint.theta = theta;
    }
    path
}

fn fetch_map(link: &dyn MbotLink) -> Result<OccupancyGrid, String> {
    OccupancyGrid::from_json(&link.request(SLAM_MAP)?)
}

fn get_map(link: &dyn MbotLink) -> Result<ServiceResult, String> {
    let data = link.request(SLAM_MAP)?;
    OccupancyGrid::from_json(&data)?;
    Ok(ok(data))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::base64;
    use crate::json::parse;
    use crate::mbot_msgs::CONTROLLER_PATH;
    use std::cell::RefCell;

    struct FakeBridge {
        pose: Result<Json, String>,
        map: Json,
        published: RefCell<Vec<Json>>,
    }

    impl FakeBridge {
        fn new(rows: &[&str]) -> FakeBridge {
            let cells: Vec<u8> = rows.iter().rev().flat_map(|row| row.bytes().map(|symbol| if symbol == b'#' { 100u8 } else { (-50i8) as u8 })).collect();
            let map = parse(&format!(
                r#"{{"utime":1,"origin_x":0,"origin_y":0,"meters_per_cell":0.1,"width":{},"height":{},"num_cells":{},"cells":"{}"}}"#,
                rows[0].len(),
                rows.len(),
                cells.len(),
                base64::encode(&cells)
            ))
            .unwrap();
            FakeBridge { pose: Ok(parse(r#"{"utime":1,"x":0.05,"y":0.05,"theta":0.25}"#).unwrap()), map, published: RefCell::new(vec![]) }
        }
    }

    impl MbotLink for FakeBridge {
        fn request(&self, (channel, _): (&str, &str)) -> Result<Json, String> {
            match channel {
                "SLAM_POSE" => self.pose.clone(),
                "SLAM_MAP" => Ok(self.map.clone()),
                other => Err(format!("No data on channel: {other}")),
            }
        }

        fn publish(&self, message: &Json) -> Result<(), String> {
            self.published.borrow_mut().push(message.clone());
            Ok(())
        }
    }

    fn connected() -> Navigator {
        let mut navigator = Navigator::default();
        navigator.set_endpoint(&parse(r#"{"host":"mbot.local","port":5005}"#).unwrap());
        navigator
    }

    #[test]
    fn services_need_an_endpoint_and_ignore_foreign_names() {
        let mut navigator = Navigator::default();
        let refused = navigator.handle(STOP, &Json::Null, None).unwrap();
        assert!(!refused.result && refused.status.contains("external_robot"));
        assert!(navigator.handle("/other", &Json::Null, None).is_none());
        navigator.set_endpoint(&parse(r#"{"host":"mbot.local","port":99999}"#).unwrap());
        assert_eq!(navigator.endpoint(), None);
        assert!(navigator.status_message().get("error").unwrap().as_str().unwrap().contains("port"));
    }

    #[test]
    fn slam_poses_become_global_poses_and_status() {
        let mut navigator = connected();
        let endpoint = navigator.endpoint().unwrap();
        assert!(navigator.record_pose(&endpoint, Ok(parse(r#"{"x":1,"y":2,"theta":0}"#).unwrap())).is_some());
        assert_eq!(navigator.status_message().to_string(), r#"{"connected":true,"url":"ws://mbot.local:5005/","error":"","pose":{"x":1,"y":2,"theta":0},"odometry":null,"mission":null}"#);
        assert_eq!(navigator.record_pose(&endpoint, Err("MBot Bridge: Data on channel SLAM_POSE is old.".into())), None);
        let status = navigator.status_message();
        assert_eq!(status.get("connected"), Some(&Json::Bool(false)));
        assert_eq!(status.get("error").unwrap().as_str(), Some("MBot Bridge: Data on channel SLAM_POSE is old."));
        let stale = Endpoint { host: "old".into(), port: 1 };
        assert_eq!(navigator.record_pose(&stale, Ok(parse(r#"{"x":9,"y":9}"#).unwrap())), None);
    }

    #[test]
    fn planned_paths_start_at_the_robot_and_are_sent_one_waypoint_at_a_time() {
        let bridge = FakeBridge::new(&["..........", "..........", "....#.....", "....#.....", "....#.....", "..........", ".........."]);
        let mut navigator = connected();
        let planned = navigator.handle(PLAN_PATH, &parse(r#"{"goal":{"x":0.85,"y":0.35},"clearance":0}"#).unwrap(), Some(&bridge)).unwrap();
        assert!(planned.result, "{}", planned.status);
        let path = planned.values.get("path").unwrap().clone();
        let first = Pose2D::from_json(&path.as_array().unwrap()[0]).unwrap();
        assert_eq!(first, Pose2D { x: 0.05, y: 0.05, theta: 0.25 });
        let waypoints: Vec<Pose2D> = path.as_array().unwrap().iter().map(|point| Pose2D::from_json(point).unwrap()).collect();
        assert!(waypoints.len() >= 3, "{path}");
        let sent = navigator.handle(SEND_PATH, &Json::obj(vec![("path", path.clone())]), Some(&bridge)).unwrap();
        assert!(sent.result, "{}", sent.status);
        assert_eq!(sent.values.to_string(), format!(r#"{{"mode":"stepwise","waypoint":2,"total":{},"state":"driving","error":""}}"#, waypoints.len()));
        let segment = |message: &Json| -> Vec<Pose2D> {
            assert_eq!(message.get("channel").unwrap().as_str(), Some(CONTROLLER_PATH.0));
            message.get("data").unwrap().get("path").unwrap().as_array().unwrap().iter().map(|point| Pose2D::from_json(point).unwrap()).collect()
        };
        assert_eq!(bridge.published.borrow().len(), 1);
        assert_eq!(segment(&bridge.published.borrow()[0]), vec![first, waypoints[1]]);

        let endpoint = navigator.endpoint().unwrap();
        navigator.record_pose(&endpoint, Ok(parse(r#"{"x":0.2,"y":0.1,"theta":0.25}"#).unwrap()));
        assert!(navigator.advance(Instant::now()).is_empty());
        let arrived = Pose2D { theta: 0.5, ..waypoints[1] };
        navigator.record_pose(&endpoint, Ok(arrived.to_json()));
        let next = navigator.advance(Instant::now());
        assert_eq!(segment(&next[0]), vec![arrived, waypoints[2]]);

        assert!(navigator.handle(STOP, &Json::Null, Some(&bridge)).unwrap().result);
        navigator.record_pose(&endpoint, Ok(waypoints[2].to_json()));
        assert!(navigator.advance(Instant::now()).is_empty());
        assert_eq!(navigator.status_message().get("mission").unwrap().get("state").unwrap().as_str(), Some("stopped"));
    }

    #[test]
    fn whole_mode_sends_every_waypoint_at_once_holding_the_current_heading() {
        let bridge = FakeBridge::new(&["....", "...."]);
        let mut navigator = connected();
        let path = r#"[{"x":0.05,"y":0.05,"theta":0.25},{"x":0.35,"y":0.05,"theta":0},{"x":0.35,"y":0.15,"theta":1.57}]"#;
        let held = navigator.handle(SEND_PATH, &parse(&format!(r#"{{"mode":"whole","path":{path}}}"#)).unwrap(), Some(&bridge)).unwrap();
        assert!(held.result, "{}", held.status);
        assert_eq!(held.values.get("mode").unwrap().as_str(), Some("whole"));
        let start = Pose2D { x: 0.05, y: 0.05, theta: 0.25 };
        let expected = [start, Pose2D { x: 0.35, y: 0.05, theta: 0.25 }, Pose2D { x: 0.35, y: 0.15, theta: 1.57 }];
        assert_eq!(bridge.published.borrow().clone(), vec![path_message(&expected)]);
        assert!(navigator.advance(Instant::now()).is_empty());

        let planned = navigator.handle(SEND_PATH, &parse(&format!(r#"{{"mode":"whole","hold_heading":false,"path":{path}}}"#)).unwrap(), Some(&bridge)).unwrap();
        assert!(planned.result);
        let expected = [start, Pose2D { x: 0.35, y: 0.05, theta: 0.0 }, Pose2D { x: 0.35, y: 0.15, theta: 1.57 }];
        assert_eq!(bridge.published.borrow()[1], path_message(&expected));
        let bad = navigator.handle(SEND_PATH, &parse(&format!(r#"{{"mode":"all","path":{path}}}"#)).unwrap(), Some(&bridge)).unwrap();
        assert!(!bad.result && bad.status.contains("'mode'"));
    }

    #[test]
    fn unsafe_paths_are_never_published() {
        let bridge = FakeBridge::new(&["..#", "..."]);
        let mut navigator = connected();
        let blocked = navigator.handle(SEND_PATH, &parse(r#"{"path":[{"x":0.05,"y":0.05},{"x":0.25,"y":0.15}]}"#).unwrap(), Some(&bridge)).unwrap();
        assert_eq!(blocked.status, "waypoint 2: (0.250, 0.150) is occupied");
        let outside = navigator.handle(SEND_PATH, &parse(r#"{"path":[{"x":5,"y":0}]}"#).unwrap(), Some(&bridge)).unwrap();
        assert_eq!(outside.status, "waypoint 1: (5.000, 0.000) is outside the map");
        let bad_goal = navigator.handle(PLAN_PATH, &parse(r#"{"goal":{"x":0.25,"y":0.15}}"#).unwrap(), Some(&bridge)).unwrap();
        assert!(!bad_goal.result);
        let bad_clearance = navigator.handle(PLAN_PATH, &parse(r#"{"goal":{"x":0.05,"y":0.15},"clearance":2}"#).unwrap(), Some(&bridge)).unwrap();
        assert!(!bad_clearance.result);
        assert!(bridge.published.borrow().is_empty());
    }

    #[test]
    fn stop_replaces_the_path_with_the_current_pose_and_zeroes_velocity() {
        let bridge = FakeBridge::new(&["..."]);
        let mut navigator = connected();
        let stopped = navigator.handle(STOP, &Json::Null, Some(&bridge)).unwrap();
        assert!(stopped.result);
        let published = bridge.published.borrow().clone();
        let hold = Pose2D { x: 0.05, y: 0.05, theta: 0.25 };
        assert_eq!(published[0], stop_message());
        assert_eq!(published[1], path_message(&[hold]));
        assert_eq!(published[2..], vec![stop_message(); STOP_REPEATS][..]);
        assert_eq!(stopped.values.get("held_at"), Some(&hold.to_json()));
    }

    #[test]
    fn stop_still_zeroes_velocity_without_a_pose_and_paths_use_wrapped_headings() {
        let mut bridge = FakeBridge::new(&["....", "...."]);
        bridge.pose = Err("No data on channel: SLAM_POSE".into());
        let mut navigator = connected();
        assert!(navigator.handle(STOP, &Json::Null, Some(&bridge)).unwrap().result);
        assert!(bridge.published.borrow().iter().all(|message| *message == stop_message()));
        bridge.pose = Ok(parse(r#"{"x":0.05,"y":0.05,"theta":14.365}"#).unwrap());
        let planned = navigator.handle(PLAN_PATH, &parse(r#"{"goal":{"x":0.35,"y":0.15},"clearance":0}"#).unwrap(), Some(&bridge)).unwrap();
        let thetas: Vec<f64> = planned.values.get("path").unwrap().as_array().unwrap().iter().map(|point| point.get("theta").unwrap().as_f64().unwrap()).collect();
        assert!(thetas.iter().all(|theta| theta.abs() <= std::f64::consts::PI), "{thetas:?}");
        assert!((thetas[0] - 14.365f64.sin().atan2(14.365f64.cos())).abs() < 1e-12);
    }

    #[test]
    fn odometry_is_reported_beside_the_slam_pose() {
        let mut navigator = connected();
        let endpoint = navigator.endpoint().unwrap();
        navigator.record_odometry(&endpoint, Ok(parse(r#"{"x":0.5,"y":-0.2,"theta":1}"#).unwrap()));
        assert_eq!(navigator.status_message().get("odometry"), Some(&parse(r#"{"x":0.5,"y":-0.2,"theta":1}"#).unwrap()));
        navigator.record_odometry(&endpoint, Err("No data on channel: MBOT_ODOMETRY".into()));
        assert_eq!(navigator.status_message().get("odometry"), Some(&Json::Null));
    }

    #[test]
    fn reset_slam_publishes_only_the_reset_and_ends_the_mission() {
        let bridge = FakeBridge::new(&["...."]);
        let mut navigator = connected();
        navigator.handle(SEND_PATH, &parse(r#"{"path":[{"x":0.35,"y":0.05}]}"#).unwrap(), Some(&bridge)).unwrap();
        bridge.published.borrow_mut().clear();
        let reset = navigator.handle(RESET_SLAM, &parse(r#"{"channel":" CUSTOM_RESET "}"#).unwrap(), Some(&bridge)).unwrap();
        assert!(reset.result, "{}", reset.status);
        assert_eq!(reset.values.get("channel").unwrap().as_str(), Some("CUSTOM_RESET"));
        let published = bridge.published.borrow().clone();
        assert_eq!(published.len(), 1);
        assert_eq!(published[0].get("channel").unwrap().as_str(), Some("CUSTOM_RESET"));
        assert_eq!(published[0].get("dtype").unwrap().as_str(), Some("mbot_slam_reset_t"));
        assert!(navigator.advance(Instant::now()).is_empty());
        assert_eq!(navigator.status_message().get("mission").unwrap().get("state").unwrap().as_str(), Some("stopped"));
        let defaulted = navigator.handle(RESET_SLAM, &Json::Null, Some(&bridge)).unwrap();
        assert_eq!(defaulted.values.get("channel").unwrap().as_str(), Some(DEFAULT_SLAM_RESET_CHANNEL));
        assert!(!navigator.handle(RESET_SLAM, &parse(r#"{"channel":""}"#).unwrap(), Some(&bridge)).unwrap().result);
    }

    #[test]
    fn get_map_returns_the_bridge_data() {
        let bridge = FakeBridge::new(&["..."]);
        let mut navigator = connected();
        let map = navigator.handle(GET_MAP, &Json::Null, Some(&bridge)).unwrap();
        assert_eq!(map.values, bridge.map);
    }
}
