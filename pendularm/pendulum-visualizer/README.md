# Pendulum Visualizer

An interactive browser tool for driving and inspecting the real
`pendularm` backend (`../pendularm`) live — not a mockup. It renders the
arm, lets you apply a click-force, drag a "motorized pivot" slider, send
IK targets through the real closed-form `/ik/solve` (or two client-side
comparison methods), run the IK trial harness, and watch a live diagram of
which real service/topic each action travels through.

Standalone: it has no build step for the frontend and does not modify
`pendularm`'s graded submission, aside from one small, clearly-marked
addition to the backend (`/arm_sim/apply_force` — see
`pendularm/src/pendularm/arm.rs`'s `Arm::apply_impulse` and
`pendularm/docs/project2-todo.md`), added because the graded contract has
no external-disturbance service and a click-to-push interaction needs one.

## Run it

1. Start the real backend (from `pendularm/`):

   ```bash
   cd ../pendularm
   make run            # or: ARM_SIM_LINKS=3 make run
   ```

2. Start this tool's bridge (from `pendulum-visualizer/bridge/`), in another terminal:

   ```bash
   cd bridge
   cargo run --release
   ```

3. Open **http://127.0.0.1:8099/**.

The bridge (`bridge/src/main.rs`) does two things: serves the static
`web/` files over plain HTTP, and re-exposes the exact same rosbridge
TCP/JSON-lines protocol pendularm's `NodeClient` speaks, over a WebSocket
at `ws://127.0.0.1:8098/` — since a browser can't dial a raw TCP socket.
It forwards every message verbatim, line-for-line, in both directions.

## Layout

```
bridge/    Rust: the WS<->TCP bridge + static file server (needs `tungstenite`)
web/       Plain HTML/CSS/JS frontend, no build step, no framework
  js/rosbridge-client.js   browser-side counterpart to pendularm's NodeClient
  js/ik-methods.js         Jacobian Transpose + CCD, for comparison only
  js/physics-view.js       canvas rendering + click handling
  js/workflow.js           the animated service-pipeline diagram
  js/main.js               wires it all together
```

## The IK method comparison

The graded backend implements exactly one IK method (closed-form; the
Project 2 spec forbids iterative/Jacobian solvers there). This tool adds
two more, computed entirely in the browser, purely so you can compare them
side by side against the real thing:

- **Closed-form** — calls the real `/ik/solve` then `/ik_action/send_goal`,
  so the arm converges under the real live PID/dynamics.
- **Jacobian Transpose** / **CCD** — computed client-side, then sent
  directly as a `/joint_trajectory` publish (bypassing IK Solve/Action
  entirely) — you'll see the workflow diagram take a visibly different
  path through the system for these.

## The workflow diagram

Every node is real backend architecture (see `pendularm/src/bin/arm_sim_node.rs`
and its `*_service.rs` adapters), and every animation is driven by real
WebSocket traffic — nothing is simulated for effect. Click any node to see
its documented input/output contract and the most recent actual payload
observed for it.
