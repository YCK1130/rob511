//! Stateful, transport-free planar arm model.
//!
//! The model owns no sockets or JSON.  It is consequently suitable for both
//! deterministic unit tests and the real-time arm-simulation node.

use crate::pendularm::integration::{self, Integrator, State};

const INTEGRAL_LIMIT: f64 = 20.0;

#[derive(Debug, Clone)]
pub struct Parameters {
    pub gravity: f64,
    pub masses: Vec<f64>,
    pub lengths: Vec<f64>,
}

impl Parameters {
    pub fn new(links: usize) -> Self {
        assert!((2..=3).contains(&links));
        Self { gravity: 9.81, masses: vec![1.0; links], lengths: vec![1.0; links] }
    }
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.gravity < 0.0 { return Err("gravity must be non-negative"); }
        if self.masses.len() != self.lengths.len() || !(2..=3).contains(&self.masses.len()) { return Err("arm must have two or three links"); }
        if self.masses.iter().any(|x| !x.is_finite() || *x <= 0.0) { return Err("masses must be positive finite values"); }
        if self.lengths.iter().any(|x| !x.is_finite() || *x <= 0.0) { return Err("lengths must be positive finite values"); }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub struct Pid {
    pub enabled: bool,
    pub kp: Vec<f64>,
    pub ki: Vec<f64>,
    pub kd: Vec<f64>,
    integral: Vec<f64>,
}

impl Pid {
    fn new(links: usize) -> Self { Self { enabled: false, kp: vec![0.0; links], ki: vec![0.0; links], kd: vec![0.0; links], integral: vec![0.0; links] } }
    pub fn reset(&mut self) { self.integral.fill(0.0); }
    pub fn set_enabled(&mut self, enabled: bool) { if enabled && !self.enabled { self.reset(); } self.enabled = enabled; }
    fn effort(&mut self, setpoint: &[f64], setpoint_velocity: &[f64], position: &[f64], velocity: &[f64], dt: f64) -> Vec<f64> {
        if !self.enabled { return vec![0.0; position.len()]; }
        (0..position.len()).map(|i| {
            let position_error = setpoint[i] - position[i];
            self.integral[i] = (self.integral[i] + position_error * dt).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
            self.kp[i] * position_error + self.ki[i] * self.integral[i] + self.kd[i] * (setpoint_velocity[i] - velocity[i])
        }).collect()
    }
}

#[derive(Debug, Clone)]
pub struct Arm {
    pub params: Parameters,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
    pub setpoint: Vec<f64>,
    pub setpoint_velocity: Vec<f64>,
    pub pid: Pid,
    pub paused: bool,
    pub time: f64,
    pub timestep: f64,
    pub integrator: Integrator,
}

impl Arm {
    pub fn new(links: usize) -> Self {
        let zeros = vec![0.0; links];
        Self { params: Parameters::new(links), position: zeros.clone(), velocity: zeros.clone(), effort: zeros.clone(), setpoint: zeros.clone(), setpoint_velocity: zeros.clone(), pid: Pid::new(links), paused: false, time: 0.0, timestep: 0.005, integrator: Integrator::Rk4 }
    }
    pub fn links(&self) -> usize { self.position.len() }
    pub fn reset(&mut self) {
        self.position.fill(0.0); self.velocity.fill(0.0); self.effort.fill(0.0);
        self.setpoint.fill(0.0); self.setpoint_velocity.fill(0.0); self.pid.reset(); self.time = 0.0;
    }
    /// Applies `kp`, `ki`, and `kd` independently, like [`Arm::set_parameters`]:
    /// a rejected array is left unchanged while any other, valid array in the
    /// same request still applies. Gain changes never touch the PID
    /// integral, unlike [`Pid::set_enabled`].
    pub fn set_gains(&mut self, kp: Option<Vec<f64>>, ki: Option<Vec<f64>>, kd: Option<Vec<f64>>) -> Result<(), &'static str> {
        let is_valid = |gains: &Option<Vec<f64>>| gains.as_ref().map(|values| values.len() == self.links() && values.iter().all(|x| x.is_finite() && *x >= 0.0)).unwrap_or(true);
        let (valid_kp, valid_ki, valid_kd) = (is_valid(&kp), is_valid(&ki), is_valid(&kd));
        if valid_kp { if let Some(value) = kp { self.pid.kp = value; } }
        if valid_ki { if let Some(value) = ki { self.pid.ki = value; } }
        if valid_kd { if let Some(value) = kd { self.pid.kd = value; } }
        if !valid_kp { Err("kp must be a non-negative array with one value per joint") }
        else if !valid_ki { Err("ki must be a non-negative array with one value per joint") }
        else if !valid_kd { Err("kd must be a non-negative array with one value per joint") }
        else { Ok(()) }
    }
    /// Applies every valid optional parameter independently. Invalid fields are
    /// left untouched; the caller can return this error while still reporting
    /// the complete current parameter snapshot required by the service ABI.
    pub fn set_parameters(&mut self, gravity: Option<f64>, masses: Option<Vec<f64>>, lengths: Option<Vec<f64>>) -> Result<(), &'static str> {
        let valid_gravity = gravity.map(|value| value.is_finite() && value >= 0.0).unwrap_or(true);
        let valid_masses = masses.as_ref().map(|values| values.len() == self.links() && values.iter().all(|value| value.is_finite() && *value > 0.0)).unwrap_or(true);
        let valid_lengths = lengths.as_ref().map(|values| values.len() == self.links() && values.iter().all(|value| value.is_finite() && *value > 0.0)).unwrap_or(true);
        if valid_gravity { if let Some(value) = gravity { self.params.gravity = value; } }
        if valid_masses { if let Some(values) = masses { self.params.masses = values; } }
        if valid_lengths { if let Some(values) = lengths { self.params.lengths = values; } }
        if !valid_gravity { Err("gravity must be non-negative") }
        else if !valid_masses { Err("masses must be positive arrays with one value per joint") }
        else if !valid_lengths { Err("lengths must be positive arrays with one value per joint") }
        else { Ok(()) }
    }
    /// Applies `method` and `timestep` independently, exactly like
    /// [`Arm::set_parameters`]: a rejected field is left unchanged while any
    /// other, valid field in the same request still applies.
    pub fn set_integrator(&mut self, method: Option<&str>, timestep: Option<f64>) -> Result<(), &'static str> {
        let parsed_method = method.map(Integrator::parse);
        let valid_method = parsed_method.as_ref().map(Option::is_some).unwrap_or(true);
        let valid_timestep = timestep.map(|value| value.is_finite() && value > 0.0).unwrap_or(true);
        if valid_method { if let Some(Some(value)) = parsed_method { self.integrator = value; } }
        if valid_timestep { if let Some(value) = timestep { self.timestep = value; } }
        if !valid_method { Err("unknown integrator method") }
        else if !valid_timestep { Err("timestep must be positive") }
        else { Ok(()) }
    }
    /// Applies an instantaneous Cartesian impulse `(fx, fy)` at the current
    /// end-effector position, converted to a joint-velocity kick via
    /// `delta_qdot = M(q)^-1 J(q)^T F`.
    ///
    /// This is **not part of the Project 2 grading contract** -- the spec
    /// has no external-disturbance service. It exists solely so the
    /// standalone `pendulum-visualizer` tool can let a user click the arm
    /// and perturb it with a physically real kick, reusing this module's
    /// existing mass matrix and linear solve rather than adding a second
    /// dynamics path.
    pub fn apply_impulse(&mut self, fx: f64, fy: f64) -> Result<(), &'static str> {
        if !fx.is_finite() || !fy.is_finite() { return Err("'fx' and 'fy' must be finite numbers"); }
        let jacobian = end_effector_jacobian(&self.params, &self.position);
        let torque: Vec<f64> = jacobian.iter().map(|(dx, dy)| dx * fx + dy * fy).collect();
        let mass = mass_matrix(&self.params, &self.position);
        let delta_qdot = solve(mass, torque).ok_or("singular mass matrix at the current pose")?;
        for (v, dv) in self.velocity.iter_mut().zip(delta_qdot) { *v += dv; }
        Ok(())
    }
    pub fn set_setpoint(&mut self, position: &[f64], velocity: &[f64]) -> Result<(), &'static str> {
        if position.len() != self.links() { return Err("setpoint position has wrong length"); }
        self.setpoint.clone_from_slice(position);
        if velocity.len() == self.links() { self.setpoint_velocity.clone_from_slice(velocity); } else { self.setpoint_velocity.fill(0.0); }
        Ok(())
    }
    pub fn advance(&mut self) {
        if self.paused { return; }
        let dt = self.timestep;
        self.effort = self.pid.effort(&self.setpoint, &self.setpoint_velocity, &self.position, &self.velocity, dt);
        let params = self.params.clone(); let effort = self.effort.clone(); let n = self.links();
        let initial: Vec<State> = (0..n).map(|i| State { position: self.position[i], velocity: self.velocity[i] }).collect();
        // Every joint is integrated together inside each substage (see
        // `integration::step_n`), so coupling from a non-diagonal mass matrix
        // is preserved exactly as it is for a single DOF.
        let next = integration::step_n(self.integrator, self.time, &initial, dt, |t, states| {
            let q: Vec<f64> = states.iter().map(|s| s.position).collect();
            let qdot: Vec<f64> = states.iter().map(|s| s.velocity).collect();
            acceleration(&params, &q, &qdot, &effort, t)
        });
        for (i, state) in next.into_iter().enumerate() { self.position[i] = state.position; self.velocity[i] = state.velocity; }
        self.time += dt;
    }
}

/// Lagrangian forward dynamics. The mass matrix is assembled from each rod's
/// centre-of-mass Jacobian; its configuration derivatives use a small central
/// difference solely to form the Christoffel term for these 2-3 DOF systems.
pub fn acceleration(params: &Parameters, q: &[f64], qdot: &[f64], effort: &[f64], _: f64) -> Vec<f64> {
    let mass = mass_matrix(params, q); let coriolis = coriolis(params, q, qdot); let gravity = gravity_load(params, q);
    let rhs: Vec<f64> = (0..q.len()).map(|i| effort[i] - coriolis[i] - gravity[i]).collect(); solve(mass, rhs).unwrap_or_else(|| vec![0.0; q.len()])
}

fn mass_matrix(params: &Parameters, q: &[f64]) -> Vec<Vec<f64>> {
    let n=q.len(); let mut mass=vec![vec![0.0;n];n]; let phi=absolute_angles(q);
    for link in 0..n { let mut jac=vec![(0.0,0.0);n]; for joint in 0..=link { for segment in joint..=link { let scale=if segment==link {0.5*params.lengths[segment]} else {params.lengths[segment]}; jac[joint].0-=scale*phi[segment].sin(); jac[joint].1+=scale*phi[segment].cos(); } }
        let inertia=params.masses[link]*params.lengths[link]*params.lengths[link]/12.0;
        for row in 0..=link { for col in 0..=link { mass[row][col]+=params.masses[link]*(jac[row].0*jac[col].0+jac[row].1*jac[col].1)+inertia; } }
    } mass
}
/// `d(x,y)/dq_joint` at the true end-effector (tip of the last link, full
/// length on every segment) -- as opposed to `mass_matrix`'s per-link
/// centre-of-mass Jacobians, which use half the last segment's length.
/// Matches the `x = sum(l_i cos(phi_i))` convention in `ik::forward_kinematics`.
fn end_effector_jacobian(params: &Parameters, q: &[f64]) -> Vec<(f64, f64)> {
    let n = q.len(); let phi = absolute_angles(q);
    (0..n).map(|joint| (joint..n).fold((0.0, 0.0), |(dx, dy), segment| {
        (dx - params.lengths[segment] * phi[segment].sin(), dy + params.lengths[segment] * phi[segment].cos())
    })).collect()
}
fn gravity_load(params:&Parameters,q:&[f64])->Vec<f64>{ let n=q.len(); let phi=absolute_angles(q); (0..n).map(|joint| (joint..n).map(|link| { let downstream: f64=(joint..=link).map(|segment| if segment==link {0.5*params.lengths[segment]} else {params.lengths[segment]}).zip(phi[joint..=link].iter()).map(|(l,a)|l*a.cos()).sum(); params.masses[link]*params.gravity*downstream }).sum()).collect() }
fn coriolis(params: &Parameters, q: &[f64], qdot: &[f64]) -> Vec<f64> {
    let n = q.len();
    let h = 1e-6;
    let mut derivative = vec![vec![vec![0.0; n]; n]; n];
    for axis in 0..n {
        let mut plus = q.to_vec();
        let mut minus = q.to_vec();
        plus[axis] += h;
        minus[axis] -= h;
        let upper = mass_matrix(params, &plus);
        let lower = mass_matrix(params, &minus);
        for row in 0..n {
            for column in 0..n {
                derivative[axis][row][column] = (upper[row][column] - lower[row][column]) / (2.0 * h);
            }
        }
    }
    let mut result = vec![0.0; n];
    for i in 0..n {
        for j in 0..n {
            for k in 0..n {
                let christoffel = 0.5 * (derivative[k][i][j] + derivative[j][i][k] - derivative[i][j][k]);
                result[i] += christoffel * qdot[j] * qdot[k];
            }
        }
    }
    result
}
/// `phi_i = q_1 + ... + q_i`, the absolute link-angle convention shared with
/// `ik::forward_kinematics`.
pub(crate) fn absolute_angles(q:&[f64])->Vec<f64>{let mut running=0.0;q.iter().map(|angle|{running+=angle;running}).collect()}
fn solve(mut a:Vec<Vec<f64>>,mut b:Vec<f64>)->Option<Vec<f64>>{let n=b.len();for column in 0..n{let pivot=(column..n).max_by(|&x,&y|a[x][column].abs().partial_cmp(&a[y][column].abs()).unwrap())?;if a[pivot][column].abs()<1e-12{return None;}a.swap(column,pivot);b.swap(column,pivot);let scale=a[column][column];for j in column..n{a[column][j]/=scale;}b[column]/=scale;for row in 0..n{if row!=column{let f=a[row][column];for j in column..n{a[row][j]-=f*a[column][j];}b[row]-=f*b[column];}}}Some(b)}

#[cfg(test)] mod tests { use super::*;
    #[test] fn gravity_accelerates_a_horizontal_unpowered_arm(){let arm=Arm::new(2);let a=acceleration(&arm.params,&[0.0,0.0],&[0.0,0.0],&[0.0,0.0],0.0);assert!(a[0].abs()>1e-6||a[1].abs()>1e-6);}
    #[test] fn pause_and_reset_have_documented_state_semantics(){let mut arm=Arm::new(2);arm.position[0]=1.0;arm.velocity[0]=2.0;arm.time=3.0;arm.paused=true;arm.advance();assert_eq!(arm.time,3.0);arm.reset();assert_eq!(arm.time,0.0);assert_eq!(arm.position,vec![0.0,0.0]);assert_eq!(arm.velocity,vec![0.0,0.0]);}
    #[test] fn enabling_pid_clears_its_integral(){let mut arm=Arm::new(2);arm.pid.enabled=true;let _=arm.pid.effort(&[1.0,1.0],&[0.0,0.0],&[0.0,0.0],&[0.0,0.0],1.0);arm.pid.enabled=false;arm.pid.set_enabled(true);assert_eq!(arm.pid.integral,vec![0.0,0.0]);}
    #[test] fn invalid_parameters_do_not_overwrite_valid_or_existing_values(){let mut arm=Arm::new(2);let result=arm.set_parameters(Some(4.0),Some(vec![2.0,3.0]),Some(vec![1.0]));assert!(result.is_err());assert_eq!(arm.params.gravity,4.0);assert_eq!(arm.params.masses,vec![2.0,3.0]);assert_eq!(arm.params.lengths,vec![1.0,1.0]);}
    #[test] fn set_integrator_applies_valid_fields_and_rejects_invalid_ones_independently(){let mut arm=Arm::new(2);assert!(arm.set_integrator(Some("midpoint"),Some(0.01)).is_ok());assert_eq!(arm.integrator,Integrator::Midpoint);assert_eq!(arm.timestep,0.01);let result=arm.set_integrator(Some("bogus"),Some(0.02));assert!(result.is_err());assert_eq!(arm.integrator,Integrator::Midpoint,"an unknown method must not change the current one");assert_eq!(arm.timestep,0.02,"a valid timestep in the same request must still apply");let result=arm.set_integrator(Some("rk4"),Some(-1.0));assert!(result.is_err());assert_eq!(arm.integrator,Integrator::Rk4,"a valid method in the same request must still apply");assert_eq!(arm.timestep,0.02,"a non-positive timestep must not change the current one");}
    #[test] fn effort_equal_to_gravity_load_yields_zero_acceleration_at_rest_for_2_and_3_links(){for links in [2,3]{let arm=Arm::new(links);let mut q=vec![0.0;links];q[0]=-std::f64::consts::FRAC_PI_2;let g=gravity_load(&arm.params,&q);let a=acceleration(&arm.params,&q,&vec![0.0;links],&g,0.0);assert!(a.iter().all(|x|x.abs()<1e-9),"{links}-link arm: {a:?}");}}
    #[test] fn one_joints_motion_couples_into_every_other_joint_for_2_and_3_links(){for links in [2,3]{let arm=Arm::new(links);let q=vec![0.3;links];let mut qdot=vec![0.0;links];qdot[0]=2.0;let c=coriolis(&arm.params,&q,&qdot);assert!(c.iter().skip(1).any(|x|x.abs()>1e-9),"{links}-link arm: {c:?}");}}
    #[test] fn pid_converges_to_a_commanded_setpoint_under_gravity(){let mut arm=Arm::new(2);arm.set_gains(Some(vec![60.0,60.0]),Some(vec![5.0,5.0]),Some(vec![12.0,12.0])).unwrap();arm.pid.set_enabled(true);arm.set_setpoint(&[0.4,-0.3],&[0.0,0.0]).unwrap();arm.timestep=0.001;for _ in 0..40_000{arm.advance();}for i in 0..2{assert!((arm.position[i]-arm.setpoint[i]).abs()<0.02,"joint {i} did not converge: {} vs {}",arm.position[i],arm.setpoint[i]);assert!(arm.velocity[i].abs()<0.05,"joint {i} did not settle: velocity {}",arm.velocity[i]);}}
    #[test] fn a_large_timestep_is_not_artificially_stabilized(){let mut arm=Arm::new(2);arm.integrator=Integrator::Euler;arm.timestep=5.0;arm.position[0]=0.1;arm.advance();arm.advance();assert!(arm.position[0].abs()>1.0,"expected forward Euler to visibly overshoot at this timestep, got {}",arm.position[0]);}
    #[test] fn apply_impulse_kicks_the_end_effector_toward_the_pushed_direction(){let mut arm=Arm::new(2);arm.apply_impulse(0.0,1.0).unwrap();assert_ne!(arm.velocity,vec![0.0,0.0]);let jacobian=end_effector_jacobian(&arm.params,&arm.position);let tip_vy:f64=jacobian.iter().zip(&arm.velocity).map(|((_,dy),v)|dy*v).sum();assert!(tip_vy>0.0,"pushing +y should move the tip in +y, got tip vy={tip_vy}");}
    #[test] fn apply_impulse_rejects_non_finite_force(){let mut arm=Arm::new(2);assert!(arm.apply_impulse(f64::NAN,0.0).is_err());assert!(arm.apply_impulse(0.0,f64::INFINITY).is_err());}
}
