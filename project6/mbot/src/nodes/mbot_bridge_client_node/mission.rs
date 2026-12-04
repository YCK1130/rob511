use crate::json::Json;
use crate::mbot_msgs::{path_message, stop_message, Pose2D};
use std::time::{Duration, Instant};

pub const DEFAULT_TOLERANCE: f64 = 0.08;
pub const TOLERANCE_RANGE: (f64, f64) = (0.02, 0.5);
pub const WAYPOINT_TIMEOUT: Duration = Duration::from_secs(30);

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Delivery {
    Stepwise,
    Whole,
}

impl Delivery {
    pub fn from_json(value: Option<&Json>) -> Result<Delivery, String> {
        match value.map(|mode| mode.as_str()) {
            None | Some(Some("stepwise")) => Ok(Delivery::Stepwise),
            Some(Some("whole")) => Ok(Delivery::Whole),
            _ => Err("'mode' must be \"stepwise\" or \"whole\"".into()),
        }
    }

    fn name(self) -> &'static str {
        match self {
            Delivery::Stepwise => "stepwise",
            Delivery::Whole => "whole",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Progress {
    Driving,
    Arrived,
    Stopped,
    Failed(String),
}

pub struct Mission {
    path: Vec<Pose2D>,
    index: usize,
    tolerance: f64,
    timeout: Duration,
    delivery: Delivery,
    sent_at: Option<Instant>,
    progress: Progress,
}

impl Mission {
    pub fn new(path: Vec<Pose2D>, tolerance: f64, timeout: Duration, delivery: Delivery) -> Mission {
        Mission { path, index: 0, tolerance, timeout, delivery, sent_at: None, progress: Progress::Driving }
    }

    pub fn progress(&self) -> &Progress {
        &self.progress
    }

    pub fn advance(&mut self, pose: Pose2D, now: Instant) -> Vec<Json> {
        if self.progress != Progress::Driving {
            return vec![];
        }
        let before = self.index;
        if self.delivery == Delivery::Whole {
            if let Some(furthest) = (self.index..self.path.len()).rev().find(|&index| reached(pose, self.path[index], self.tolerance)) {
                self.index = furthest + 1;
            }
        }
        while self.index < self.path.len() && reached(pose, self.path[self.index], self.tolerance) {
            self.index += 1;
        }
        if self.index == self.path.len() {
            self.progress = Progress::Arrived;
            return vec![];
        }
        let waiting_since = match self.sent_at {
            Some(sent_at) if self.index == before => sent_at,
            previous => {
                self.sent_at = Some(now);
                return match (self.delivery, previous) {
                    (Delivery::Stepwise, _) => vec![path_message(&[pose.wrapped(), self.path[self.index].wrapped()])],
                    (Delivery::Whole, None) => vec![path_message(&self.remaining_from(pose))],
                    (Delivery::Whole, Some(_)) => vec![],
                };
            }
        };
        if now.duration_since(waiting_since) > self.timeout {
            self.progress = Progress::Failed(format!("waypoint {} was not reached within {} s", self.index + 1, self.timeout.as_secs()));
            return vec![stop_message(), path_message(&[pose.wrapped()])];
        }
        vec![]
    }

    fn remaining_from(&self, pose: Pose2D) -> Vec<Pose2D> {
        std::iter::once(pose).chain(self.path[self.index..].iter().copied()).map(Pose2D::wrapped).collect()
    }

    pub fn stop(&mut self) {
        if self.progress == Progress::Driving {
            self.progress = Progress::Stopped;
        }
    }

    pub fn to_json(&self) -> Json {
        let (state, error) = match &self.progress {
            Progress::Driving => ("driving", ""),
            Progress::Arrived => ("arrived", ""),
            Progress::Stopped => ("stopped", ""),
            Progress::Failed(reason) => ("failed", reason.as_str()),
        };
        Json::obj(vec![
            ("mode", Json::String(self.delivery.name().into())),
            ("waypoint", Json::Number((self.index + 1).min(self.path.len()) as f64)),
            ("total", Json::Number(self.path.len() as f64)),
            ("state", Json::String(state.into())),
            ("error", Json::String(error.into())),
        ])
    }
}

fn reached(pose: Pose2D, target: Pose2D, tolerance: f64) -> bool {
    (pose.x - target.x).hypot(pose.y - target.y) <= tolerance
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(x: f64, y: f64) -> Pose2D {
        Pose2D { x, y, theta: 0.0 }
    }

    fn sent_segment(messages: &[Json]) -> Vec<(f64, f64)> {
        assert_eq!(messages.len(), 1, "{messages:?}");
        let data = messages[0].get("data").unwrap();
        assert_eq!(data.get("path_length").unwrap().as_f64(), Some(2.0));
        data.get("path").unwrap().as_array().unwrap().iter().map(|point| (point.get("x").unwrap().as_f64().unwrap(), point.get("y").unwrap().as_f64().unwrap())).collect()
    }

    #[test]
    fn each_waypoint_is_sent_only_after_the_previous_one_is_reached() {
        let start = Instant::now();
        let mut mission = Mission::new(vec![at(0.0, 0.0), at(1.0, 0.0), at(1.0, 1.0)], 0.1, WAYPOINT_TIMEOUT, Delivery::Stepwise);
        assert_eq!(sent_segment(&mission.advance(at(0.0, 0.0), start)), vec![(0.0, 0.0), (1.0, 0.0)]);
        assert!(mission.advance(at(0.5, 0.0), start + Duration::from_secs(1)).is_empty());
        assert_eq!(mission.to_json().get("waypoint").unwrap().as_f64(), Some(2.0));
        assert_eq!(sent_segment(&mission.advance(at(0.95, 0.02), start + Duration::from_secs(2))), vec![(0.95, 0.02), (1.0, 1.0)]);
        assert!(mission.advance(at(1.0, 0.5), start + Duration::from_secs(3)).is_empty());
        assert!(mission.advance(at(1.0, 0.95), start + Duration::from_secs(4)).is_empty());
        assert_eq!(mission.progress(), &Progress::Arrived);
        assert_eq!(mission.to_json().to_string(), r#"{"mode":"stepwise","waypoint":3,"total":3,"state":"arrived","error":""}"#);
        assert!(mission.advance(at(5.0, 5.0), start + Duration::from_secs(5)).is_empty());
    }

    #[test]
    fn a_waypoint_that_is_never_reached_aborts_and_holds_position() {
        let start = Instant::now();
        let mut mission = Mission::new(vec![at(1.0, 0.0)], 0.1, Duration::from_secs(5), Delivery::Stepwise);
        assert_eq!(sent_segment(&mission.advance(at(0.0, 0.0), start)), vec![(0.0, 0.0), (1.0, 0.0)]);
        assert!(mission.advance(at(0.3, 0.0), start + Duration::from_secs(5)).is_empty());
        let abort = mission.advance(at(0.3, 0.0), start + Duration::from_secs(6));
        assert_eq!(abort, vec![stop_message(), path_message(&[at(0.3, 0.0)])]);
        assert_eq!(mission.progress(), &Progress::Failed("waypoint 1 was not reached within 5 s".into()));
    }

    #[test]
    fn stopping_ends_the_mission() {
        let start = Instant::now();
        let mut mission = Mission::new(vec![at(1.0, 0.0), at(2.0, 0.0)], 0.1, WAYPOINT_TIMEOUT, Delivery::Stepwise);
        mission.advance(at(0.0, 0.0), start);
        mission.stop();
        assert!(mission.advance(at(1.0, 0.0), start).is_empty());
        assert_eq!(mission.to_json().get("state").unwrap().as_str(), Some("stopped"));
    }

    #[test]
    fn whole_mode_publishes_the_path_once_and_tracks_progress_past_skipped_waypoints() {
        let start = Instant::now();
        let mut mission = Mission::new(vec![at(0.0, 0.0), at(1.0, 0.0), at(1.0, 1.0), at(2.0, 1.0)], 0.1, Duration::from_secs(5), Delivery::Whole);
        let sent = mission.advance(at(0.0, 0.0), start);
        assert_eq!(sent, vec![path_message(&[at(0.0, 0.0), at(1.0, 0.0), at(1.0, 1.0), at(2.0, 1.0)])]);
        assert_eq!(mission.to_json().get("waypoint").unwrap().as_f64(), Some(2.0));
        assert!(mission.advance(at(1.0, 0.98), start + Duration::from_secs(4)).is_empty());
        assert_eq!(mission.to_json().get("waypoint").unwrap().as_f64(), Some(4.0));
        assert!(mission.advance(at(1.5, 1.0), start + Duration::from_secs(8)).is_empty());
        assert_eq!(mission.progress(), &Progress::Driving);
        assert!(mission.advance(at(1.95, 1.0), start + Duration::from_secs(9)).is_empty());
        assert_eq!(mission.progress(), &Progress::Arrived);
        assert_eq!(Delivery::from_json(None), Ok(Delivery::Stepwise));
        assert!(Delivery::from_json(Some(&Json::String("fast".into()))).is_err());
    }
}
