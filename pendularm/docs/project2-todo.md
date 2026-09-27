# Project 2 — Pendularm TODO

Source: [Project 2 specification](https://autorob.org/projects/project2/), reviewed 2026-09-21.

This is an implementation checklist for the current Rust starter, which contains the Project 1
A* binaries alongside the new Pendularm modules. The external rosbridge TCP/JSON protocol
remains unchanged; only the topics and services below are new.

## Progress update (2026-09-22)

All checklist sections (0–10) are complete and verified. Summary:

- **0–1 (contract/state):** crate renamed to `pendularm`; `ARM_SIM_LINKS` read at startup; `Arm`
  owns the full live state; a dedicated 60 Hz thread ticks physics and publishes `/joint_states`
  while `/joint_trajectory` is applied as an immediate held setpoint.
- **2–3 (integration):** the expression parser/checkpoint service were already complete; the four
  integrator substages now live in one place (`integration::step_n`), shared by
  `/arm_sim/integration_step` and live-arm stepping, with `/arm_sim/set_integrator` added.
- **4 (dynamics):** general n-link mass matrix/Coriolis/gravity-load/forward-dynamics, verified
  for both 2 and 3 links (gravity-load equilibrium, inter-joint coupling, honest large-timestep
  behavior).
- **5–6 (services/PID):** `/arm_sim/set_params`, `/pause`, `/reset`, `/pid_controller/enable`, and
  the previously-missing `/pid_controller/set_gains` all match the published response shapes
  (`"paused"`/`"enabled"` keys, independent per-field validation); PID convergence under gravity
  is regression-tested.
- **7 (IK):** closed-form 2-link (Law of Cosines) and 3-link (wrist-decoupled) `/ik/solve`, fed
  fresh link lengths on every call, with FK round-trip fuzz coverage over a grid of targets.
- **8 (IK action):** `pendularm::ik_action` is a transport-free action-server state machine (one
  active goal, per-tick feedback, exactly one result per conclusion, `success_hold` dwell timing
  in simulation time); `ik_action_service` bridges it to the wire.
- **9 (IK trial):** `pendularm::ik_trial` samples reachable targets (correct by construction, no
  rejection sampling) and drives them exclusively through `IkAction`'s own API -- it never touches
  `Arm` or builds a `/joint_trajectory` message itself.
- **10 (validation):** every service and topic was exercised end-to-end over a real TCP socket for
  both `ARM_SIM_LINKS=2` and `=3`; `make clean && make build && make run` succeeds fully offline
  with clean process teardown.

Two spec ambiguities were resolved with a documented interpretation (see sections 7 and 9): a
3-link `/ik/solve` with `phi` omitted treats orientation as free (picking a reachable one), and `/ik_trial/status`'s "timeout" is
read as the overall trial `duration` elapsing.

## Development guidelines

- [ ] Build one independently testable component at a time. Do not begin the next component
  until the current component's unit tests and relevant protocol-level tests pass.
- [ ] Use test-driven development: write a focused failing test from the documented contract,
  implement the smallest change that passes it, then refactor while keeping tests green.
- [ ] Keep the design modular. Separate expression parsing, numerical integration, linear
  algebra, arm dynamics, PID state/control, rosbridge transport, and each IK responsibility
  behind narrow, documented interfaces.
- [ ] Prefer small, single-purpose functions and data types with descriptive names over large
  combined simulation loops. Keep physical math and protocol/JSON handling separate.
- [ ] Make state transitions observable and debuggable: expose service readbacks, use clear
  validation errors, and add concise structured logs at node/service boundaries without
  flooding the control loop.
- [ ] Write comments for non-obvious math, coordinate/sign conventions, and invariants; do not
  use comments to restate self-evident code.
- [ ] Keep public message shapes and service behavior in one clearly discoverable location, and
  add regression tests whenever a bug or edge case is found.
- [ ] Favor deterministic tests: inject a clock, random-target generator, and simulation
  parameters where practical so dynamics, actions, and trials can be reproduced exactly.

## 0. Submission and runtime contract

- [x] Rename the Cargo package from `astar_project` to a Pendularm-appropriate name and update
  all binary imports.
- [x] Keep the top-level `Makefile` targets `make build`, `make run`, and `make clean`.
- [x] Ensure `make build` is noninteractive, repeatable, and offline.
- [x] Make `make run` launch the runtime in the foreground on `127.0.0.1:9095`.
- [x] Read `ARM_SIM_LINKS` at startup: accept `"2"` or `"3"`; use a 2-link arm when it is unset.
- [x] Do not use a physics engine or ODE-solver library.
- [x] Preserve the Project 1 rosbridge envelope: topic payloads are sent as-is and service
  responses use `{"values": {...}, "result": <bool>, "status": <string>}`.

## 1. Foundation and state model

- [x] Add an `arm_sim` module/node containing all live simulation state:
  - [x] link count, lengths, masses, gravity
  - [x] simulation time, timestep, pause state, and selected integrator
  - [x] joint positions `q`, velocities `qdot`, and most-recent effort
  - [x] held position/velocity setpoints
  - [x] PID enable state, gains, and bounded integral state
- [x] Support a serial planar 2- or 3-link RR arm of uniform rods, with a fixed base and
  gravity in world `-y`.
- [x] Use relative joint angles; absolute link angle `phi_i = q_1 + ... + q_i`.
- [x] Establish a periodic simulation/control loop and continuously publish `/joint_states`
  (a 60 Hz publish rate is a reasonable reference, but not required).
- [x] Publish `/joint_states` as
  `{"header": {...}, "name": [...], "position": [...], "velocity": [...], "effort": [...]}`;
  all arrays must contain exactly one entry per joint.
- [x] Subscribe to `/joint_trajectory` in the documented `JointTrajectory` shape.
- [x] Use only the final `points` entry as an immediate, held setpoint—do not interpolate
  waypoints. Use zero target velocities when omitted or of the wrong length.

## 2. Checkpoint: standalone numerical integration service

- [x] Implement `/arm_sim/integration_step`; it is fully independent of live-arm
  state and must not affect `/joint_states`.
- [x] Accept
  `{"function": <expression>, "x0": <f64>, "xdot0": <f64 optional=0>, "dt": <f64>, "steps": <u64>, "integrator": "euler"|"midpoint"|"verlet"|"rk4"}`.
- [x] Return `times`, `positions`, and `velocities`, each with `steps + 1` entries including
  the initial state at index zero.
- [x] Parse time-only acceleration expressions `qddot = f(t)` with:
  - [x] literals, `t`, parentheses, unary minus
  - [x] left-associative `+`, `-`, `*`, `/`
  - [x] right-associative exponentiation `^`
  - [x] `sin`, `cos`, `tan`, `exp`, `sqrt`, `ln`, and `abs`
- [x] Reject malformed expressions cleanly: empty input, unmatched parentheses, unknown names,
  trailing garbage, adjacent tokens, and invalid characters.
- [x] Reject and return a non-empty status for invalid integrator names, `dt <= 0`, or
  `steps == 0`; remain responsive to later calls.
- [x] Permit floating-point `NaN`/infinity from expression domain errors; no special handling
  is required.

## 3. Reusable integrators

- [x] Implement forward Euler:
  `q_next = q + qdot*dt`, `qdot_next = qdot + qddot*dt`.
- [x] Implement midpoint with a trial half-step and an acceleration evaluation at `t + dt/2`.
- [x] Implement velocity Verlet (including a predicted velocity and a second acceleration
  evaluation), not position-only Verlet.
- [x] Implement classical RK4 with four acceleration evaluations and `1:2:2:1` weights.
- [x] Share the same four implementations between `/arm_sim/integration_step` and live-arm
  stepping.
- [x] Evaluate every integrator substage at its correct fractional time (`t`, `t+dt/2`,
  `t+dt` as applicable), especially for time-varying acceleration.
- [x] Implement `/arm_sim/set_integrator`; its `method` and `timestep` fields are independently
  optional for readback, while supplied values must be
  `{"method": "euler"|"midpoint"|"verlet"|"rk4", "timestep": <positive seconds>}`.
  Reject unknown methods and non-positive timesteps without silently falling back.

## 4. Lagrangian arm dynamics

- [x] Derive one general `n`-link implementation for `n = 2` and `n = 3`, rather than separate
  hand-derived cases.
- [x] Compute a symmetric, positive-definite mass matrix `M(q)` for positive lengths/masses.
- [x] Compute the Coriolis/centrifugal term `C(q, qdot) qdot` from the mass matrix / Christoffel
  symbols so joints are physically coupled.
- [x] Compute gravity load `G(q)` as the potential-energy gradient.
- [x] Solve forward dynamics:
  `qddot = M(q)^-1 * (tau - C(q,qdot)qdot - G(q))`.
- [x] Implement a robust small-matrix solve (for example Gauss-Jordan with partial pivoting).
- [x] Feed the selected live integrator with that acceleration every physics tick.
- [x] Verify: with PID off and nonzero gravity, the reset arm moves unless reset is an exact
  gravity equilibrium.
- [x] Verify: at a settled setpoint, effort equals gravity load; verify observable inter-joint
  coupling for both 2- and 3-link configurations.
- [x] Do not hide expected instability at an excessively large timestep.

## 5. Simulation-control services

All fields in these service requests are independently optional; `{}` queries current state.
For a partially invalid request, reject only the invalid field and do not modify it; responses
must still echo the current post-request state.

- [x] Implement `/arm_sim/set_params`:
  - [x] `gravity >= 0`, `masses` and `lengths` exactly `n` positive values
  - [x] default gravity is `9.81 m/s^2`
  - [x] echo current gravity, masses, and lengths even on an empty or rejected request
- [x] Implement `/arm_sim/pause` with `{"data": <bool>}`:
  - [x] freeze simulation time, physics, and PID integral while paused
  - [x] continue publishing frozen `/joint_states` and serving all requests
- [x] Implement `/arm_sim/reset`:
  - [x] restore fixed starting pose, zero velocities, and reset simulation time
  - [x] reset PID setpoint and integral to match the reset pose
  - [x] return resulting `position` and `velocity`

## 6. PID controller

- [x] PID starts disabled; `/joint_states.effort` begins at zero.
- [x] Implement `/pid_controller/enable` with `{"data": <bool>}`.
- [x] Clear PID integral whenever control is re-enabled after being disabled.
- [x] Implement `/pid_controller/set_gains` with independently optional `kp`, `ki`, and `kd`
  arrays; reject wrong-length arrays and negative gains without changing that field.
- [x] Echo current gains after every gains request.
- [x] Preserve integral state when gains change.
- [x] At each control update per joint, implement:

  ```text
  position_error = setpoint_pos - actual_pos
  velocity_error = setpoint_vel - actual_vel
  integral = clamp(integral + position_error * dt, -limit, +limit)
  effort = kp * position_error + ki * integral + kd * velocity_error
  ```

- [x] Use commanded target velocity minus measured velocity for the derivative term.
- [x] Choose and enforce a fixed anti-windup integral limit.
- [x] Confirm reasonable gains converge and hold a commanded setpoint under gravity.

## 7. Closed-form inverse kinematics

- [x] Add an `ik` node/service implementing `/ik/solve`:
  `{"x": <m>, "y": <m>, "phi": <rad optional>} -> {"positions": [n values]}`.
- [x] Use closed-form geometry: Law of Cosines for the 2-link subproblem and wrist decoupling
  for 3-link orientation; do not use iterative/Jacobian IK.
- [x] Calculate forward kinematics consistently:
  `x = sum(l_i*cos(phi_i))`, `y = sum(l_i*sin(phi_i))`.
- [x] Ignore `phi` for 2 links; use it as the end-effector absolute orientation for 3 links.
  (When `phi` is omitted for 3 links, orientation is treated as free and a closed-form `phi`
  that puts the wrist inside the first two links' reach is chosen, so every position within
  total reach solves.)
- [x] Fetch current link lengths on every solve—do not cache parameters.
- [x] Cleanly reject missing/non-numeric `x` or `y`, over-extended targets, 2-link targets
  inside `abs(l1-l2)`, and 3-link wrist targets outside the first two links' reach.
- [x] Treat exact reach boundaries as reachable despite floating-point rounding.
- [x] Accept either elbow configuration as long as FK round-trips to the requested pose.

## 8. IK action node

- [x] Add `/ik_action/send_goal` and `/ik_action/cancel_goal`; permit at most one active goal.
- [x] `send_goal` solves through `/ik/solve`, publishes the returned joint target on
  `/joint_trajectory`, and tracks convergence.
- [x] Use defaults when optional `epsilon` and `success_hold` are absent (`0.01` m and `0.0` s
  respectively — chosen since the spec requires *some* documented default without mandating
  exact values); require `epsilon > 0` and `success_hold >= 0`.
- [x] Reject an unreachable new goal without changing a currently active goal.
- [x] Preempt an active goal before starting a reachable new goal, publishing exactly one
  `"preempted"` result for the old goal.
- [x] Reject cancel requests when no goal is active or a supplied ID does not match; otherwise
  preempt and publish the result.
- [x] While active, publish `/ik_action/feedback` every control tick with goal ID, target,
  commanded positions, remaining Cartesian distance, and elapsed simulation time.
- [x] Publish `/ik_action/result` exactly once per conclusion with outcome `"reached"` or
  `"preempted"`, target, and final distance.
- [x] Require continuous in-epsilon time for `success_hold` based on simulation time; an
  excursion resets dwell time, while a zero hold succeeds on first entry.

## 9. IK trial harness

- [x] Add `/ik_trial/start`, `/ik_trial/skip`, and `/ik_trial/stop` plus periodic
  `/ik_trial/status` publication.
- [x] Make this node a client of `/ik_action/*` only: it must not read `/joint_states` directly
  or publish `/joint_trajectory` itself. (`pendularm::ik_trial` never takes `Arm`, never builds a
  `/joint_trajectory` message, and never reads a live joint position for its own decisions --
  every joint command flows through `IkAction::send_goal`/`cancel_goal`, and the resulting
  `SendGoalOutcome` is applied to `Arm`/the wire only by the same shared helper a direct
  `/ik_action/send_goal` call uses, in `ik_action_service::apply_send_goal_outcome`.)
- [x] On start, cancel any leftover goal, reset counts/timing, sample a reachable target, and
  submit the first goal. Return a failure/status if no target can be sampled. (Targets are
  sampled reachable by construction -- a wrist point drawn uniformly over the reachable annulus,
  plus a uniform `phi` for 3 links -- so sampling failure is not expected in practice; the error
  path exists for defensiveness.)
- [x] On skip, abandon the in-flight target without counting it and immediately submit another;
  reject when no trial is running.
- [x] On stop, abandon the current target and halt without replacement; reject when no trial is
  running.
- [x] Include running state, elapsed/duration, count, current target, error, desired positions,
  and action status in `/ik_trial/status`.
- [x] Clear target-specific status to `null` / `"idle"` when a target is abandoned with no
  replacement (stop or timeout). ("Timeout" is interpreted as the overall trial `duration`
  elapsing -- a documented reading, since the spec pairs `duration`/`elapsed` in `/ik_trial/status`
  but does not spell out what "timeout" refers to; `duration` defaults to `60.0` s when omitted.)

## 10. Validation before submission

- [x] Unit-test expression parsing and malformed-request rejection.
- [x] Compare integrator accuracy on known functions; check that midpoint/RK4 evaluate at the
  correct substage times and outperform Euler where expected.
- [x] Exercise all services through the rosbridge TCP/JSON boundary, not only direct Rust calls.
  (Every service and topic was driven end-to-end over a real TCP socket during development --
  `/arm_sim/*`, `/pid_controller/*`, `/joint_states`/`/joint_trajectory`, `/ik/solve`,
  `/ik_action/*`, and `/ik_trial/*` -- for both `ARM_SIM_LINKS=2` and `=3`; not retained as
  checked-in tests, since this crate's TCP wire tests live in Project 1's suite, not per-feature.)
- [x] Test PID defaults, enable/disable integral resets, gain-update semantics, reset, pause,
  and convergence.
- [x] Test gravity load and joint coupling for both `ARM_SIM_LINKS=2` and `ARM_SIM_LINKS=3`.
- [x] Test joint-trajectory final-point-only behavior and `/joint_states` array shape.
- [x] Round-trip IK answers through FK; test reach limits and runtime link-length updates.
- [x] Test IK action preemption/cancel/result-once/dwell semantics and trial lifecycle envelopes.
- [x] Run `make clean && make build && make run` in an offline-like environment before packaging.
  (`make clean && make build` succeeds fully offline; `make run` binds `127.0.0.1:9095` in the
  foreground and serves requests; killing the foreground process cleanly tears down the broker
  too via the `trap ... EXIT INT TERM` in the `run` recipe, with no leftover processes.)
