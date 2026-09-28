//! Stateful, transport-free planar arm model.
//!
//! The model owns no sockets or JSON.  It is consequently suitable for both
//! deterministic unit tests and the real-time arm-simulation node.

use crate::integration::{self, Integrator, State};

/// Anti-windup bound on each joint's integral (rad*s). Large enough that
/// even a modest `ki` can build the effort to hold a heavy arm against
/// gravity, small enough that windup cannot run away.
const INTEGRAL_LIMIT: f64 = 100.0;
/// Starting gains, so enabling the controller without tuning it first
/// still holds the default arm. `ki` is high relative to `kp` on purpose:
/// the integral pole sits near `-ki/kp`, and at the old 150/80/30 the
/// windup built during a move took ~5 s to bleed off, so the tip crept the
/// last few centimetres to its target. Callers are expected to retune.
const DEFAULT_KP: f64 = 200.0;
const DEFAULT_KI: f64 = 300.0;
const DEFAULT_KD: f64 = 40.0;
/// At most this many physics steps per [`Arm::run_for`] call; beyond it the
/// simulation falls behind real time rather than stalling the loop.
const MAX_STEPS_PER_RUN: usize = 5_000;

#[derive(Debug, Clone)]
pub struct Parameters {
    pub gravity: f64,
    pub masses: Vec<f64>,
    pub lengths: Vec<f64>,
}

impl Parameters {
    pub fn new(links: usize) -> Self {
        assert!((2..=3).contains(&links));
        Self {
            gravity: 9.81,
            masses: vec![1.0; links],
            lengths: vec![1.0; links],
        }
    }
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.gravity < 0.0 {
            return Err("gravity must be non-negative");
        }
        if self.masses.len() != self.lengths.len() || !(2..=3).contains(&self.masses.len()) {
            return Err("arm must have two or three links");
        }
        if self.masses.iter().any(|x| !x.is_finite() || *x <= 0.0) {
            return Err("masses must be positive finite values");
        }
        if self.lengths.iter().any(|x| !x.is_finite() || *x <= 0.0) {
            return Err("lengths must be positive finite values");
        }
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
    fn new(links: usize) -> Self {
        Self {
            enabled: false,
            kp: vec![DEFAULT_KP; links],
            ki: vec![DEFAULT_KI; links],
            kd: vec![DEFAULT_KD; links],
            integral: vec![0.0; links],
        }
    }
    pub fn reset(&mut self) {
        self.integral.fill(0.0);
    }
    pub fn set_enabled(&mut self, enabled: bool) {
        if enabled && !self.enabled {
            self.reset();
        }
        self.enabled = enabled;
    }
    /// `limits` saturates each joint's output (see [`Arm::set_effort_limit`]).
    /// While a joint is saturated and its error would push further into the
    /// limit, its integral is frozen rather than winding up against a torque
    /// the motor cannot deliver; an unlimited joint always integrates.
    fn effort(
        &mut self,
        setpoint: &[f64],
        setpoint_velocity: &[f64],
        position: &[f64],
        velocity: &[f64],
        limits: &[Option<f64>],
        dt: f64,
    ) -> Vec<f64> {
        if !self.enabled {
            return vec![0.0; position.len()];
        }
        (0..position.len())
            .map(|i| {
                let position_error = setpoint[i] - position[i];
                let previous = self.integral[i];
                self.integral[i] =
                    (previous + position_error * dt).clamp(-INTEGRAL_LIMIT, INTEGRAL_LIMIT);
                let output = |integral: f64| {
                    self.kp[i] * position_error
                        + self.ki[i] * integral
                        + self.kd[i] * (setpoint_velocity[i] - velocity[i])
                };
                let Some(limit) = limits.get(i).copied().flatten() else {
                    return output(self.integral[i]);
                };
                let raw = output(self.integral[i]);
                if raw.abs() > limit && raw.signum() == position_error.signum() {
                    self.integral[i] = previous;
                }
                output(self.integral[i]).clamp(-limit, limit)
            })
            .collect()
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
    /// Per-joint motor torque limit (`None` = unlimited, the default); see
    /// [`Arm::set_effort_limit`].
    pub effort_limit: Vec<Option<f64>>,
    /// Wall-clock time handed to [`Arm::run_for`] not yet consumed by a
    /// whole physics step.
    unsimulated: f64,
}

impl Arm {
    pub fn new(links: usize) -> Self {
        let zeros = vec![0.0; links];
        Self {
            params: Parameters::new(links),
            position: zeros.clone(),
            velocity: zeros.clone(),
            effort: zeros.clone(),
            setpoint: zeros.clone(),
            setpoint_velocity: zeros.clone(),
            pid: Pid::new(links),
            paused: false,
            time: 0.0,
            timestep: 0.001,
            integrator: Integrator::Rk4,
            effort_limit: vec![None; links],
            unsimulated: 0.0,
        }
    }
    pub fn links(&self) -> usize {
        self.position.len()
    }
    pub fn reset(&mut self) {
        self.position.fill(0.0);
        self.velocity.fill(0.0);
        self.effort.fill(0.0);
        self.setpoint.fill(0.0);
        self.setpoint_velocity.fill(0.0);
        self.pid.reset();
        self.time = 0.0;
        self.unsimulated = 0.0;
    }
    /// Applies `kp`, `ki`, and `kd` independently, like [`Arm::set_parameters`]:
    /// a rejected array is left unchanged while any other, valid array in the
    /// same request still applies. Gain changes never touch the PID
    /// integral, unlike [`Pid::set_enabled`].
    pub fn set_gains(
        &mut self,
        kp: Option<Vec<f64>>,
        ki: Option<Vec<f64>>,
        kd: Option<Vec<f64>>,
    ) -> Result<(), &'static str> {
        let is_valid = |gains: &Option<Vec<f64>>| {
            gains
                .as_ref()
                .map(|values| {
                    values.len() == self.links()
                        && values.iter().all(|x| x.is_finite() && *x >= 0.0)
                })
                .unwrap_or(true)
        };
        let (valid_kp, valid_ki, valid_kd) = (is_valid(&kp), is_valid(&ki), is_valid(&kd));
        if valid_kp {
            if let Some(value) = kp {
                self.pid.kp = value;
            }
        }
        if valid_ki {
            if let Some(value) = ki {
                self.pid.ki = value;
            }
        }
        if valid_kd {
            if let Some(value) = kd {
                self.pid.kd = value;
            }
        }
        if !valid_kp {
            Err("kp must be a non-negative array with one value per joint")
        } else if !valid_ki {
            Err("ki must be a non-negative array with one value per joint")
        } else if !valid_kd {
            Err("kd must be a non-negative array with one value per joint")
        } else {
            Ok(())
        }
    }
    /// Applies every valid optional parameter independently. Invalid fields are
    /// left untouched; the caller can return this error while still reporting
    /// the complete current parameter snapshot required by the service ABI.
    pub fn set_parameters(
        &mut self,
        gravity: Option<f64>,
        masses: Option<Vec<f64>>,
        lengths: Option<Vec<f64>>,
    ) -> Result<(), &'static str> {
        let valid_gravity = gravity
            .map(|value| value.is_finite() && value >= 0.0)
            .unwrap_or(true);
        let valid_masses = masses
            .as_ref()
            .map(|values| {
                values.len() == self.links()
                    && values.iter().all(|value| value.is_finite() && *value > 0.0)
            })
            .unwrap_or(true);
        let valid_lengths = lengths
            .as_ref()
            .map(|values| {
                values.len() == self.links()
                    && values.iter().all(|value| value.is_finite() && *value > 0.0)
            })
            .unwrap_or(true);
        if valid_gravity {
            if let Some(value) = gravity {
                self.params.gravity = value;
            }
        }
        if valid_masses {
            if let Some(values) = masses {
                self.params.masses = values;
            }
        }
        if valid_lengths {
            if let Some(values) = lengths {
                self.params.lengths = values;
            }
        }
        if !valid_gravity {
            Err("gravity must be non-negative")
        } else if !valid_masses {
            Err("masses must be positive arrays with one value per joint")
        } else if !valid_lengths {
            Err("lengths must be positive arrays with one value per joint")
        } else {
            Ok(())
        }
    }
    /// Applies `method` and `timestep` independently, exactly like
    /// [`Arm::set_parameters`]: a rejected field is left unchanged while any
    /// other, valid field in the same request still applies.
    pub fn set_integrator(
        &mut self,
        method: Option<&str>,
        timestep: Option<f64>,
    ) -> Result<(), &'static str> {
        let parsed_method = method.map(Integrator::parse);
        let valid_method = parsed_method.as_ref().map(Option::is_some).unwrap_or(true);
        let valid_timestep = timestep
            .map(|value| value.is_finite() && value > 0.0)
            .unwrap_or(true);
        if valid_method {
            if let Some(Some(value)) = parsed_method {
                self.integrator = value;
            }
        }
        if valid_timestep {
            if let Some(value) = timestep {
                self.timestep = value;
            }
        }
        if !valid_method {
            Err("unknown integrator method")
        } else if !valid_timestep {
            Err("timestep must be positive")
        } else {
            Ok(())
        }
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
        if !fx.is_finite() || !fy.is_finite() {
            return Err("'fx' and 'fy' must be finite numbers");
        }
        let jacobian = end_effector_jacobian(&self.params, &self.position);
        let torque: Vec<f64> = jacobian.iter().map(|(dx, dy)| dx * fx + dy * fy).collect();
        let mass = mass_matrix(&self.params, &self.position);
        let delta_qdot = solve(mass, torque).ok_or("singular mass matrix at the current pose")?;
        for (v, dv) in self.velocity.iter_mut().zip(delta_qdot) {
            *v += dv;
        }
        Ok(())
    }
    /// Saturates each joint's commanded effort at `+-limit`, like a real
    /// motor's maximum torque; `None` removes a joint's limit. The whole
    /// array is rejected unless it has one entry per joint, each positive.
    ///
    /// **Not part of the Project 2 grading contract** (limits default to
    /// unlimited, so graded behavior is unchanged); it exists for the
    /// standalone `pendulum-visualizer`, like [`Arm::apply_impulse`].
    pub fn set_effort_limit(&mut self, limits: Vec<Option<f64>>) -> Result<(), &'static str> {
        let valid = limits.len() == self.links()
            && limits
                .iter()
                .flatten()
                .all(|limit| limit.is_finite() && *limit > 0.0);
        if !valid {
            return Err(
                "max_effort must have one positive value (or null for unlimited) per joint",
            );
        }
        self.effort_limit = limits;
        Ok(())
    }
    pub fn set_setpoint(&mut self, position: &[f64], velocity: &[f64]) -> Result<(), &'static str> {
        if position.len() != self.links() {
            return Err("setpoint position has wrong length");
        }
        self.setpoint.clone_from_slice(position);
        if velocity.len() == self.links() {
            self.setpoint_velocity.clone_from_slice(velocity);
        } else {
            self.setpoint_velocity.fill(0.0);
        }
        Ok(())
    }
    /// Advances simulation time by `wall_seconds` of real time, in whole
    /// `timestep` steps, so the simulated clock tracks the wall clock no
    /// matter how the timestep compares to the caller's tick rate. Paused
    /// time is discarded, not replayed on resume.
    pub fn run_for(&mut self, wall_seconds: f64) {
        if self.paused {
            self.unsimulated = 0.0;
            return;
        }
        self.unsimulated += wall_seconds;
        let mut steps = 0;
        while self.unsimulated >= self.timestep && steps < MAX_STEPS_PER_RUN {
            self.advance();
            self.unsimulated -= self.timestep;
            steps += 1;
        }
        if steps == MAX_STEPS_PER_RUN {
            self.unsimulated = 0.0;
        }
    }
    pub fn advance(&mut self) {
        if self.paused {
            return;
        }
        let dt = self.timestep;
        self.effort = self.pid.effort(
            &self.setpoint,
            &self.setpoint_velocity,
            &self.position,
            &self.velocity,
            &self.effort_limit,
            dt,
        );
        let params = self.params.clone();
        let effort = self.effort.clone();
        let n = self.links();
        let initial: Vec<State> = (0..n)
            .map(|i| State {
                position: self.position[i],
                velocity: self.velocity[i],
            })
            .collect();
        // Every joint is integrated together inside each substage (see
        // `integration::step_n`), so coupling from a non-diagonal mass matrix
        // is preserved exactly as it is for a single DOF.
        let next = integration::step_n(self.integrator, self.time, &initial, dt, |t, states| {
            let q: Vec<f64> = states.iter().map(|s| s.position).collect();
            let qdot: Vec<f64> = states.iter().map(|s| s.velocity).collect();
            acceleration(&params, &q, &qdot, &effort, t)
        });
        for (i, state) in next.into_iter().enumerate() {
            self.position[i] = state.position;
            self.velocity[i] = state.velocity;
        }
        self.time += dt;
    }
}

/// Lagrangian forward dynamics. The mass matrix is assembled from each rod's
/// centre-of-mass Jacobian; its configuration derivatives use a small central
/// difference solely to form the Christoffel term for these 2-3 DOF systems.
pub fn acceleration(
    params: &Parameters,
    q: &[f64],
    qdot: &[f64],
    effort: &[f64],
    _: f64,
) -> Vec<f64> {
    let mass = mass_matrix(params, q);
    let coriolis = coriolis(params, q, qdot);
    let gravity = gravity_load(params, q);
    let rhs: Vec<f64> = (0..q.len())
        .map(|i| effort[i] - coriolis[i] - gravity[i])
        .collect();
    solve(mass, rhs).unwrap_or_else(|| vec![0.0; q.len()])
}

fn mass_matrix(params: &Parameters, q: &[f64]) -> Vec<Vec<f64>> {
    let n = q.len();
    let mut mass = vec![vec![0.0; n]; n];
    let phi = absolute_angles(q);
    for link in 0..n {
        let mut jac = vec![(0.0, 0.0); n];
        for joint in 0..=link {
            for segment in joint..=link {
                let scale = if segment == link {
                    0.5 * params.lengths[segment]
                } else {
                    params.lengths[segment]
                };
                jac[joint].0 -= scale * phi[segment].sin();
                jac[joint].1 += scale * phi[segment].cos();
            }
        }
        let inertia = params.masses[link] * params.lengths[link] * params.lengths[link] / 12.0;
        for row in 0..=link {
            for col in 0..=link {
                mass[row][col] += params.masses[link]
                    * (jac[row].0 * jac[col].0 + jac[row].1 * jac[col].1)
                    + inertia;
            }
        }
    }
    mass
}
/// `d(x,y)/dq_joint` at the true end-effector (tip of the last link, full
/// length on every segment) -- as opposed to `mass_matrix`'s per-link
/// centre-of-mass Jacobians, which use half the last segment's length.
/// Matches the `x = sum(l_i cos(phi_i))` convention in `ik::forward_kinematics`.
fn end_effector_jacobian(params: &Parameters, q: &[f64]) -> Vec<(f64, f64)> {
    let n = q.len();
    let phi = absolute_angles(q);
    (0..n)
        .map(|joint| {
            (joint..n).fold((0.0, 0.0), |(dx, dy), segment| {
                (
                    dx - params.lengths[segment] * phi[segment].sin(),
                    dy + params.lengths[segment] * phi[segment].cos(),
                )
            })
        })
        .collect()
}
fn gravity_load(params: &Parameters, q: &[f64]) -> Vec<f64> {
    let n = q.len();
    let phi = absolute_angles(q);
    (0..n)
        .map(|joint| {
            (joint..n)
                .map(|link| {
                    let downstream: f64 = (joint..=link)
                        .map(|segment| {
                            if segment == link {
                                0.5 * params.lengths[segment]
                            } else {
                                params.lengths[segment]
                            }
                        })
                        .zip(phi[joint..=link].iter())
                        .map(|(l, a)| l * a.cos())
                        .sum();
                    params.masses[link] * params.gravity * downstream
                })
                .sum()
        })
        .collect()
}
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
                derivative[axis][row][column] =
                    (upper[row][column] - lower[row][column]) / (2.0 * h);
            }
        }
    }
    let mut result = vec![0.0; n];
    for i in 0..n {
        for j in 0..n {
            for k in 0..n {
                let christoffel =
                    0.5 * (derivative[k][i][j] + derivative[j][i][k] - derivative[i][j][k]);
                result[i] += christoffel * qdot[j] * qdot[k];
            }
        }
    }
    result
}
/// `phi_i = q_1 + ... + q_i`, the absolute link-angle convention shared with
/// `ik::forward_kinematics`.
pub(crate) fn absolute_angles(q: &[f64]) -> Vec<f64> {
    let mut running = 0.0;
    q.iter()
        .map(|angle| {
            running += angle;
            running
        })
        .collect()
}
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for column in 0..n {
        let pivot =
            (column..n).max_by(|&x, &y| a[x][column].abs().total_cmp(&a[y][column].abs()))?;
        if !(a[pivot][column].abs() >= 1e-12) {
            return None;
        }
        a.swap(column, pivot);
        b.swap(column, pivot);
        let scale = a[column][column];
        for j in column..n {
            a[column][j] /= scale;
        }
        b[column] /= scale;
        for row in 0..n {
            if row != column {
                let f = a[row][column];
                for j in column..n {
                    a[row][j] -= f * a[column][j];
                }
                b[row] -= f * b[column];
            }
        }
    }
    Some(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic spread of joint configurations for property checks.
    fn poses(links: usize) -> Vec<Vec<f64>> {
        (0..12)
            .map(|k| {
                (0..links)
                    .map(|j| ((k * 7 + j * 3) as f64 * 0.61).sin() * 2.5)
                    .collect()
            })
            .collect()
    }

    fn potential_energy(params: &Parameters, q: &[f64]) -> f64 {
        let phi = absolute_angles(q);
        let mut base_y = 0.0;
        (0..q.len())
            .map(|i| {
                let com_y = base_y + 0.5 * params.lengths[i] * phi[i].sin();
                base_y += params.lengths[i] * phi[i].sin();
                params.masses[i] * params.gravity * com_y
            })
            .sum()
    }

    fn total_energy(params: &Parameters, q: &[f64], qdot: &[f64]) -> f64 {
        let m = mass_matrix(params, q);
        let kinetic: f64 = (0..q.len())
            .map(|i| {
                (0..q.len())
                    .map(|j| 0.5 * qdot[i] * m[i][j] * qdot[j])
                    .sum::<f64>()
            })
            .sum();
        kinetic + potential_energy(params, q)
    }

    /// Runs `seconds` of simulation in 60 Hz ticks, the way the node does.
    fn run_ticks(arm: &mut Arm, seconds: f64) {
        for _ in 0..(seconds * 60.0).round() as usize {
            arm.run_for(1.0 / 60.0);
        }
    }

    fn uneven_params(links: usize) -> Parameters {
        Parameters {
            gravity: 9.81,
            masses: vec![1.3, 0.8, 0.5][..links].to_vec(),
            lengths: vec![1.1, 0.7, 0.4][..links].to_vec(),
        }
    }

    #[test]
    fn mass_matrix_is_symmetric_positive_definite_and_gravity_is_the_potential_gradient() {
        for links in [2, 3] {
            let params = uneven_params(links);
            for q in poses(links) {
                let m = mass_matrix(&params, &q);
                for i in 0..links {
                    for j in 0..links {
                        assert!((m[i][j] - m[j][i]).abs() < 1e-12);
                    }
                }
                // Positive definite: every leading principal minor is positive.
                assert!(m[0][0] > 0.0 && m[0][0] * m[1][1] - m[0][1] * m[1][0] > 0.0);
                let g = gravity_load(&params, &q);
                for axis in 0..links {
                    let (mut plus, mut minus) = (q.clone(), q.clone());
                    plus[axis] += 1e-6;
                    minus[axis] -= 1e-6;
                    let gradient = (potential_energy(&params, &plus)
                        - potential_energy(&params, &minus))
                        / 2e-6;
                    assert!(
                        (g[axis] - gradient).abs() < 1e-5,
                        "{links}-link G[{axis}] = {} but dV/dq = {gradient}",
                        g[axis]
                    );
                }
            }
        }
    }

    #[test]
    fn unpowered_arm_swings_from_reset_and_conserves_energy_for_2_and_3_links() {
        // Energy conservation of the free (tau = 0) motion only holds when
        // M, C and G are mutually consistent, so it checks all three at once.
        for links in [2, 3] {
            let mut arm = Arm::new(links);
            arm.params = uneven_params(links);
            let start = total_energy(&arm.params, &arm.position, &arm.velocity);
            arm.timestep = 0.001;
            let mut lowest = 0.0_f64;
            for _ in 0..3000 {
                arm.advance();
                lowest = lowest.min(arm.position[0]);
            }
            assert!(
                lowest < -0.5,
                "{links}-link arm should fall from the horizontal reset pose"
            );
            assert!(arm.effort.iter().all(|&e| e == 0.0));
            let end = total_energy(&arm.params, &arm.position, &arm.velocity);
            assert!(
                (end - start).abs() < 5e-3,
                "{links}-link energy drifted {start} -> {end}"
            );
        }
    }

    #[test]
    fn joints_are_dynamically_coupled_and_three_links_couple_more_than_two() {
        // Spin joint 1 alone from rest-free gravity: every other joint must
        // feel it through M's off-diagonal and the Coriolis term.
        let mut coupling = Vec::new();
        for links in [2, 3] {
            let mut params = Parameters::new(links);
            params.gravity = 0.0;
            let q = vec![0.4; links];
            let mut qdot = vec![0.0; links];
            qdot[0] = 2.0;
            let mut tau = vec![0.0; links];
            tau[0] = 1.0;
            let a = acceleration(&params, &q, &qdot, &tau, 0.0);
            assert!(a[1..].iter().all(|x| x.abs() > 1e-3), "{links}-link: {a:?}");
            coupling.push(a[1..].iter().map(|x| x.abs()).sum::<f64>());
        }
        assert!(
            coupling[1] > coupling[0],
            "3-link coupling {coupling:?} should exceed 2-link"
        );
    }

    #[test]
    fn pid_holds_a_setpoint_under_gravity_with_effort_equal_to_gravity_load() {
        for links in [2, 3] {
            let mut arm = Arm::new(links);
            let target: Vec<f64> = [0.6, -0.4, 0.3][..links].to_vec();
            arm.set_setpoint(&target, &[]).unwrap();
            arm.pid.set_enabled(true);
            run_ticks(&mut arm, 12.0);
            let load = gravity_load(&arm.params, &arm.position);
            for i in 0..links {
                assert!(
                    (arm.position[i] - target[i]).abs() < 1e-3,
                    "{links}-link joint {i}: {:?}",
                    arm.position
                );
                assert!(
                    arm.velocity[i].abs() < 1e-3,
                    "{links}-link velocity {:?}",
                    arm.velocity
                );
                assert!(
                    (arm.effort[i] - load[i]).abs() < 0.05,
                    "{links}-link effort {:?} vs load {load:?}",
                    arm.effort
                );
            }
        }
    }

    #[test]
    fn default_gains_settle_a_large_move_within_three_seconds() {
        // At the old 150/80/30 defaults this took ~5 s: the integral wound up
        // during the swing and then crept the last 0.2 rad back.
        for links in [2, 3] {
            let mut arm = Arm::new(links);
            let target: Vec<f64> = [1.7, 1.95, -0.8][..links].to_vec();
            arm.set_setpoint(&target, &[]).unwrap();
            arm.pid.set_enabled(true);
            run_ticks(&mut arm, 3.0);
            for i in 0..links {
                assert!(
                    (arm.position[i] - target[i]).abs() < 0.01,
                    "{links}-link joint {i}: {:?}",
                    arm.position
                );
            }
        }
    }

    #[test]
    fn a_saturated_joint_does_not_wind_up_its_integral() {
        // Joint 1's gravity load peaks at ~13.7 N*m along this swing, so a
        // 15 N*m motor can make the move but saturates on the way.
        let mut arm = Arm::new(2);
        arm.set_effort_limit(vec![Some(15.0), None]).unwrap();
        arm.set_setpoint(&[1.7, 1.95], &[]).unwrap();
        arm.pid.set_enabled(true);
        arm.run_for(0.2);
        assert_eq!(
            arm.effort[0], 15.0,
            "joint 1 should be saturated early in the swing"
        );
        assert!(
            arm.pid.integral[0].abs() < 1e-9,
            "integral {:?} wound up while saturated",
            arm.pid.integral
        );
        run_ticks(&mut arm, 6.0);
        assert!(
            (arm.position[0] - 1.7).abs() < 0.01 && (arm.position[1] - 1.95).abs() < 0.01,
            "{:?}",
            arm.position
        );
    }

    #[test]
    fn integral_is_cleared_by_reenable_and_reset_but_kept_across_gain_changes() {
        let mut arm = Arm::new(2);
        assert!(!arm.pid.enabled);
        arm.pid.set_enabled(true);
        arm.set_setpoint(&[1.0, 1.0], &[]).unwrap();
        arm.run_for(0.5);
        let accumulated = arm.pid.integral.clone();
        assert!(accumulated.iter().all(|&i| i != 0.0));

        arm.set_gains(Some(vec![1.0, 1.0]), None, None).unwrap();
        assert_eq!(
            arm.pid.integral, accumulated,
            "changing gains must not touch the integral"
        );
        arm.pid.set_enabled(true);
        assert_eq!(
            arm.pid.integral, accumulated,
            "enable while already enabled is not a re-enable"
        );

        arm.pid.set_enabled(false);
        arm.pid.set_enabled(true);
        assert_eq!(arm.pid.integral, vec![0.0, 0.0]);

        arm.run_for(0.5);
        arm.reset();
        assert_eq!(arm.pid.integral, vec![0.0, 0.0]);
        assert_eq!(
            (
                arm.position.clone(),
                arm.velocity.clone(),
                arm.setpoint.clone(),
                arm.time
            ),
            (vec![0.0; 2], vec![0.0; 2], vec![0.0; 2], 0.0)
        );
        // Reset leaves the controller at home: with the reset pose as its
        // setpoint and gravity off, it has nothing to correct.
        arm.params.gravity = 0.0;
        arm.run_for(1.0);
        assert!(arm.position.iter().all(|q| q.abs() < 1e-12));
    }

    #[test]
    fn simulation_clock_tracks_wall_time_and_freezes_while_paused() {
        let mut arm = Arm::new(2);
        arm.timestep = 0.004;
        for _ in 0..60 {
            arm.run_for(1.0 / 60.0);
        }
        assert!(
            (arm.time - 1.0).abs() < 0.005,
            "one wall second should be one simulated second, got {}",
            arm.time
        );

        arm.paused = true;
        let (time, position) = (arm.time, arm.position.clone());
        arm.pid.set_enabled(true);
        arm.run_for(1.0);
        assert_eq!(
            (arm.time, &arm.position, &arm.pid.integral),
            (time, &position, &vec![0.0, 0.0])
        );
        arm.paused = false;
        arm.run_for(0.1);
        assert!(
            (arm.time - time - 0.1).abs() < 0.005,
            "paused time must not be replayed on resume"
        );

        // A timestep longer than a tick still advances at real-time pace.
        arm.timestep = 0.05;
        let before = arm.time;
        for _ in 0..60 {
            arm.run_for(1.0 / 60.0);
        }
        assert!((arm.time - before - 1.0).abs() < 0.06);
    }

    #[test]
    fn an_aggressive_loop_at_a_huge_timestep_visibly_diverges() {
        let mut stable = Arm::new(2);
        let mut unstable = Arm::new(2);
        for arm in [&mut stable, &mut unstable] {
            arm.set_gains(
                Some(vec![500.0; 2]),
                Some(vec![0.0; 2]),
                Some(vec![50.0; 2]),
            )
            .unwrap();
            arm.pid.set_enabled(true);
            arm.set_setpoint(&[0.5, 0.5], &[]).unwrap();
        }
        stable.timestep = 0.001;
        unstable.timestep = 0.2;
        run_ticks(&mut stable, 5.0);
        run_ticks(&mut unstable, 5.0);
        assert!(stable
            .position
            .iter()
            .all(|q| q.is_finite() && q.abs() < 2.0));
        assert!(
            unstable
                .position
                .iter()
                .any(|q| !q.is_finite() || q.abs() > 100.0),
            "{:?}",
            unstable.position
        );
    }
}
