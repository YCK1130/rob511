//! Pendularm's domain modules. These deliberately do not depend on the
//! rosbridge implementation, so the physics and numerical code stays testable.

pub mod integration;
pub mod integration_service;
pub mod arm;
pub mod arm_service;
pub mod ik;
pub mod ik_service;
pub mod ik_action;
pub mod ik_action_service;
pub mod rng;
pub mod ik_trial;
pub mod ik_trial_service;
