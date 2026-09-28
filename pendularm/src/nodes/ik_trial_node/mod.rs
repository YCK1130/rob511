//! The `ik_trial` node: serves `/ik_trial/start`, `/ik_trial/skip`, and
//! `/ik_trial/stop`, and publishes `/ik_trial/status` periodically.
//!
//! Purely a client of `/ik_action/*`: it submits and cancels goals through
//! those services and follows them on `/ik_action/feedback` and
//! `/ik_action/result`, never touching `/joint_states` or
//! `/joint_trajectory`. With no joint-state stream to take simulation time
//! from, the trial window is measured in wall-clock time.

pub mod services;

use crate::ik_trial::IkTrial;
use crate::json::Json;
use crate::nodes::client::{Inbound, NodeClient, HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT};
use crate::nodes::arm_sim_node;
use crate::nodes::ik_action_node::{self, services::{parse_feedback, parse_result}};
use crate::rng::Rng;
use crate::services::{err, ok, ServiceResult};
use std::sync::mpsc::RecvTimeoutError;
use std::time::{Duration, Instant};

const STATUS_HZ: f64 = 20.0;

struct Node {
    client: NodeClient,
    trial: IkTrial,
    rng: Rng,
    clock: Instant,
}

pub fn run(server_addr: &str) {
    let (client, messages) = NodeClient::connect(server_addr, "ik_trial", HEARTBEAT_TIMEOUT, SERVICE_TIMEOUT);
    client.advertise_topic("/ik_trial/status", "pendularm/IkTrialStatus");
    client.subscribe("/ik_action/feedback", "pendularm/IkActionFeedback");
    client.subscribe("/ik_action/result", "pendularm/IkActionResult");
    // Services last: once they answer, the node's topics are wired too.
    for service in ["/ik_trial/start", "/ik_trial/skip", "/ik_trial/stop"] {
        client.advertise_service(service, "pendularm/IkTrialControl");
    }

    let mut node = Node { client, trial: IkTrial::new(), rng: Rng::from_entropy(), clock: Instant::now() };
    let period = Duration::from_secs_f64(1.0 / STATUS_HZ);
    let mut next_status = Instant::now();
    loop {
        match messages.recv_timeout(next_status.saturating_duration_since(Instant::now())) {
            Ok(message) => node.handle(&message),
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return,
        }
        if Instant::now() >= next_status {
            node.publish_status();
            next_status = Instant::now() + period;
        }
    }
}

impl Node {
    fn now(&self) -> f64 {
        self.clock.elapsed().as_secs_f64()
    }

    fn handle(&mut self, message: &Json) {
        match Inbound::from(message) {
            Inbound::Call { service, id, args } => {
                let result = match service {
                    "/ik_trial/start" => self.start(&args),
                    "/ik_trial/skip" => self.trial.skip().map_err(String::from).and_then(|()| self.submit_next()),
                    "/ik_trial/stop" => self.stop(),
                    _ => return,
                };
                let outcome: ServiceResult = result.map_or_else(err, |()| ok(Json::Object(vec![])));
                self.client.respond(service, id, outcome);
            }
            Inbound::Publish { topic: "/ik_action/feedback", msg } => {
                if let Some((goal_id, positions, distance)) = parse_feedback(msg) {
                    self.trial.on_feedback(goal_id, positions, distance);
                }
            }
            Inbound::Publish { topic: "/ik_action/result", msg } => {
                let reached = parse_result(msg).is_some_and(|(goal_id, outcome, distance)| self.trial.on_result(goal_id, outcome, distance));
                if reached {
                    // A failure has already stopped the trial; its status says so.
                    let _ = self.submit_next();
                }
            }
            _ => {}
        }
    }

    fn start(&mut self, args: &Json) -> Result<(), String> {
        let request = services::parse_start(args)?;
        let now = self.now();
        self.trial.start(now, request.duration, request.epsilon, request.success_hold)?;
        // The first submission preempts any goal left over from before.
        self.submit_next()
    }

    fn stop(&mut self) -> Result<(), String> {
        if let Some(goal_id) = self.trial.stop()? {
            self.cancel(&goal_id);
        }
        Ok(())
    }

    /// Samples a target for the arm's current link lengths and submits it
    /// through `/ik_action/send_goal`; any failure ends the trial.
    fn submit_next(&mut self) -> Result<(), String> {
        let submitted = arm_sim_node::fetch_link_lengths(&self.client).and_then(|lengths| {
            let goal = self.trial.next_goal(&lengths, &mut self.rng);
            ik_action_node::send_goal(&self.client, &goal.target, goal.epsilon, goal.success_hold)
        });
        match submitted {
            Ok(goal_id) => {
                self.trial.goal_accepted(goal_id);
                Ok(())
            }
            Err(error) => {
                self.trial.goal_rejected();
                Err(format!("could not submit a target: {}", error))
            }
        }
    }

    /// Cancels an abandoned goal. A rejection just means it already
    /// concluded, which is fine.
    fn cancel(&self, goal_id: &str) {
        let _ = ik_action_node::cancel_goal(&self.client, goal_id);
    }

    fn publish_status(&mut self) {
        let now = self.now();
        if let Some(goal_id) = self.trial.tick(now) {
            self.cancel(&goal_id);
        }
        self.client.publish("/ik_trial/status", &services::status_message(&self.trial));
    }
}
