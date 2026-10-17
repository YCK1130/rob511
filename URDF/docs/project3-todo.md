# Project 3 — Forward Kinematics TODO

Sources: [`docs/PROJECT3_FK.md`](PROJECT3_FK.md), [`spec/FK_API.md`](../spec/FK_API.md),
[`spec/ROBOT_DESCRIPTION.md`](../spec/ROBOT_DESCRIPTION.md),
[`spec/ROSBRIDGE_PROTOCOL.md`](../spec/ROSBRIDGE_PROTOCOL.md), reviewed 2026-10-05.
If this file and a spec disagree, the spec wins.

**Deadlines:** checkpoint (sections 0–8) **Mon 2026-10-12**. Final and portfolio: TBD.

Each section below has three parts:

- **Spec**: what the contract requires, restated in one place.
- **Guideline**: how we build it here, plus the traps the spec doesn't spell out.
- **Done when**: the tests that close the section.

## Progress

Status on 2026-10-05: everything graded (sections 0–9) is implemented. `cargo test` passes 75
tests. In a real `make run`, the Python client from the handout loads Fetch and reads all 26
links from `/xform_world` 0.87 s after start. A clean `make build` takes 2 s.

| # | Section | Status |
|---|---|---|
| 0 | Middleware port from pendularm | done |
| 1 | `transform` math | done |
| 2 | `urdf` parsing and validation | done |
| 3 | `kinematics` (FK and tree-from-edges) | done |
| 4 | `msgs` (JSON message shapes) | done |
| 5 | `param_server` node | done |
| 6 | `robot_state_publisher` node | done |
| 7 | `robot_world_state_publisher` node | done |
| 8 | Runtime wiring and checkpoint gate | done (not yet submitted) |
| 9 | Final: joint-state FK, topic behavior, global pose | done |
| 10 | `joint_state_publisher` (demo) | done |
| 11 | `finite_state_machine` (demo) | done |
| 12 | Viewer, video, portfolio page | viewer done; video and page todo |
| 13 | Submission | todo |

## Target layout

This follows the same shape as a-star and pendularm. `src/lib/` holds pure modules with no
sockets; each node gets its own folder, where `mod.rs` wires the node to the broker and
`services.rs` handles messages; each `src/bin/` file is a few lines that call a node's `run`.

```text
URDF/
  Makefile                      build | run | demo | clean | test
  make_submission.sh
  src/
    lib.rs
    broker.rs server.rs services.rs          ported middleware
    lib/
      json.rs                                ported
      transform.rs                           Vec3, Quat, Transform, column-major Mat4
      urdf.rs                                text -> validated Robot, or Err(reason)
      kinematics.rs                          T_joint(q), FK over Robot, FK over /tf edges
      msgs.rs                                Stamp, TransformStamped, MatrixTransform, Pose, JointState
      servo.rs                               (demo) proportional joint servo
      fsm.rs                                 (demo) FSM document + state machine
    nodes/
      client.rs                              ported NodeClient
      param_server_node/{mod.rs,services.rs}
      robot_state_publisher_node/{mod.rs,services.rs}
      robot_world_state_publisher_node/{mod.rs,services.rs}
      joint_state_publisher_node/{mod.rs,services.rs}
      finite_state_machine_node/{mod.rs,services.rs}
    bin/
      rosbridge_server.rs param_server.rs robot_state_publisher.rs
      robot_world_state_publisher.rs joint_state_publisher.rs finite_state_machine.rs
  tests/
    common/mod.rs                            Client (grader stand-in), start_broker, start_runtime
    transport.rs                             1 MiB lines through every hop
    urdf_validity.rs  checkpoint.rs  joint_state_fk.rs  topic_behavior.rs
  viewer/                                    (portfolio) not in the submission
```

## Development guidelines

- [ ] **No comments in code.** None at all: no `//`, `///`, `//!`, and no `#` in scripts.
  Meaning has to come from module boundaries, type names, function names, and tests. If a line
  seems to need a comment, extract a function and name it after what the comment would say.
- [ ] Dependencies point one way: `bin -> nodes -> lib`. Nothing in `src/lib/` imports
  `nodes`, `broker`, `server`, or touches a socket. That keeps all math and parsing
  unit-testable without starting a runtime.
- [ ] Work test-first, one component at a time, and don't start the next section until the
  current one's tests pass. Put unit tests in `#[cfg(test)] mod tests` inside each lib module,
  as pendularm does, and protocol tests in `tests/*.rs` going through `common::Client`, which
  behaves the way the grader does.
- [ ] Build every outgoing JSON value with `Json`; never `format!` JSON by hand. Link names can
  contain `"`, `&`, `<`, and control characters.
- [ ] Never hard-code a version number in a test. Compare against what `set_param` returned.
- [ ] Use descriptive type names: `Robot`, `Link`, `Joint`, `JointKind`, `Origin`, `Visual`,
  `Geometry`, `JointState`, `DescriptionStatus`. Avoid tuples of `f64` in public APIs.

## 0. Middleware port (done)

**Spec:** Bring your Project 1 middleware: TCP/JSON on `127.0.0.1:9095`, newline-delimited.
Every hop must carry lines of at least 1 MiB, and the protocol allows up to 4 MiB.
`SO_REUSEADDR` must be set. Outgoing JSON must never contain `NaN` or `Infinity`.

- [x] Copied `broker.rs`, `server.rs`, `services.rs`, `lib/json.rs`, `nodes/client.rs` from
  pendularm and removed every comment.
- [x] Renamed the crate to `urdf_fk`, kept the vendored `roxmltree` dependency, and removed the
  starter `main.rs`.
- [x] Added `src/bin/rosbridge_server.rs`. `std::net::TcpListener` already sets `SO_REUSEADDR`
  on Unix.
- [x] Line size: the server reads with `BufReader::lines()` and `NodeClient` with
  `read_line`, and both grow as needed. Neither has a fixed buffer.
- [x] `Json` now writes non-finite numbers as `null` instead of `NaN`/`Infinity`.
- [x] `Json` now decodes UTF-16 surrogate pairs (`🤖`). Python's `json.dumps`
  escapes non-ASCII this way by default, and before this fix such link names arrived as U+FFFD.
- [x] Each socket write now sends the whole line plus `\n` in one `write_all`. Before, the line
  and its newline went out as two writes, so Nagle's algorithm could delay the newline. This
  also fixed the test harness, which was writing one syscall per character. The 1 MiB tests
  went from 8.4 s to 0.65 s.
- [x] `tests/transport.rs` sends a 1.2 MB publish and a 1.2 MB call/response round trip
  through the broker and a `NodeClient` provider.
- [x] `Makefile`: `build` runs `cargo build --release --locked --offline`, and `run` and `demo`
  share one `launch` recipe that starts `rosbridge_server` plus `$(NODES)` and kills them all
  on exit. Add nodes to `RUN_NODES` and `DEMO_NODES` as they land.
- [x] `make_submission.sh` packs this folder (excluding `target/`, `viewer/`, `robots/`) and
  checks that the tarball builds clean.

## 1. `transform` math (`src/lib/transform.rs`)

**Spec:**

- `rpy` is fixed-axis: `R = Rz(yaw) · Ry(pitch) · Rx(roll)`.
- Use unit quaternions for rotation. DH parameters or a math library may cost credit.
- Accuracy: translation within 1e-4 m; rotation within 1e-4 rad as geodesic angle;
  quaternion norm within 1e-4 of 1, sign irrelevant.
- Matrices go out column-major, `matrix[4*c + r] = M[r][c]`. The rotation block must be
  orthonormal with `det = +1`.

**Guideline:**

- [x] `Vec3 { x, y, z }` with `add`, `scale`, `norm`, `normalized`.
- [x] `Quat { w, x, y, z }` with:
  - `identity`, `mul` (Hamilton product), `rotate(Vec3)`, `normalized`;
  - `from_rpy(r, p, y)`, built as `qz(yaw) * qy(pitch) * qx(roll)` from half-angle
    quaternions;
  - `from_axis_angle(unit_axis, angle)`.

  Never convert a rotation matrix to a quaternion. There is no need to, because every rotation
  starts from rpy or axis-angle, and doing so avoids the trace-formula pitfall the handout
  warns about.
- [x] `Transform { rotation: Quat, translation: Vec3 }` with `identity`,
  `compose(&self, child)`, and `to_column_major() -> [f64; 16]`. Composition is
  `(q1·q2, t1 + q1.rotate(t2))`. Normalize the quaternion after each compose so long chains
  (PR2 depth ~ 15) stay unit.
- [x] Tests:
  - [x] each single-axis rpy against hand-written `Rx`, `Ry`, `Rz`;
  - [x] one mixed rpy against the matrix product `Rz·Ry·Rx`, which catches the classic
    transposed or reversed order;
  - [x] `compose` is associative, and composing with the identity is a no-op;
  - [x] the column-major layout puts translation at indices `[12..15]` and `[3,7,11,15] = [0,0,0,1]`;
  - [x] rotations near π, such as rpy `(π, 0, 0)` and `(0, 0, π - 1e-9)`, give unit
    quaternions and orthonormal matrices.

## 2. URDF parsing and validation (`src/lib/urdf.rs`)

**Spec:** `parse_robot(text) -> Result<Robot, String>`. A description that passes every
Validity rule and uses no UNSPECIFIED input MUST be accepted.

The parser reads only these parts; everything else is ignored:

| Element | Reads |
|---|---|
| `<robot>` | its direct-child `<link>` and `<joint>` elements |
| `<joint>` | `name`, `type`, `<parent link>`, `<child link>`, `<origin xyz rpy>`, `<axis xyz>`, `<limit lower upper>` |
| `<link>` | `name` and its **first** `<visual>` |

**Guideline: XML layer**

- [x] Call `text.trim_start_matches([' ', '\t', '\r', '\n'])` before parsing.
  **roxmltree rejects whitespace before `<?xml`** ("unexpected XML declaration"), but the spec
  says leading whitespace MUST be accepted. This was checked by probing roxmltree.
- [x] Parse with `ParsingOptions { allow_dtd: true, ..Default::default() }`.

  These were probed and are fine with roxmltree: a BOM, `<!DOCTYPE>`, comments containing
  markup, CDATA, default `xmlns`, character references, and CRLF.

  These fail in roxmltree, and the spec leaves them UNSPECIFIED, so rejecting them is fine: an
  undeclared prefix (`xacro:link`) and a custom entity (`&foo;`).
- [x] Match elements by **local name only**, `node.tag_name().name()`. A default
  `xmlns="..."` on `<robot>` puts every child in that namespace, so requiring
  `namespace() == None` would wrongly reject valid robots.
- [x] Use only direct children:
  - links and joints: `robot.children().filter(Node::is_element)`;
  - `<parent>`, `<child>`, `<origin>`, `<axis>`, `<limit>`: direct children of the joint;
  - `<visual>`: a direct child of the link;
  - `<geometry>`: a direct child of the visual.

  Never use `descendants()`. PR2 has hollow `<joint>` elements inside `<gazebo>` and
  `<transmission>`.
- [x] Names come out of roxmltree already entity-decoded (`a&amp;b` → `a&b`). Use them as-is.

**Guideline: numbers**

- [x] Write a dedicated `parse_number(token)`. Do not use bare `str::parse::<f64>`, because it
  accepts `inf`, `nan`, and `infinity`. Check the token against the grammar
  `[+-]?([0-9]+(\.[0-9]*)?|\.[0-9]+)([eE][+-]?[0-9]+)?`, then call `parse::<f64>()`, then
  reject anything that isn't finite. That is legal, because overflow and inf/nan are
  UNSPECIFIED, and it guarantees no non-finite number ever enters FK. Underflow such as
  `1e-400` → `0.0` is handled by `parse` itself.
- [x] Write `parse_vec3(attr)`. Split on XML whitespace only, `[' ', '\t', '\r', '\n']`, and
  drop empty pieces. Do not use `split_whitespace`, which also splits on U+00A0 and similar
  characters. Require exactly 3 tokens.
- [x] Scalar attributes (`radius`, `length`, `lower`, `upper`): trim XML whitespace, then use
  `parse_number`.

**Guideline: model**

```text
Robot { name, root: LinkId, links: Vec<Link>, joints: Vec<Joint> }
Link  { name, visual: Option<Visual> }
Joint { name, kind: JointKind, parent: LinkId, child: LinkId, origin: Transform, axis: Vec3, limit: Option<Limit> }
JointKind = Revolute | Continuous | Prismatic | Fixed
Visual { origin: Transform, geometry: Geometry }
Geometry = Box{size} | Cylinder{radius,length} | Sphere{radius} | Mesh{filename, scale}
```

- [x] Resolve links to indices once. `kinematics` should never look a name up in a map
  during FK.
- [x] Store `axis` raw, as written. `kinematics` normalizes it for revolute and continuous
  joints and leaves it raw for prismatic joints.
- [x] Order joints so a parent always comes before its child (topological order from the
  root). Then FK is a single forward pass with no recursion.

**Guideline: validity, all of it before touching the current robot**

Tick each rule off once it has its own rejection test.

- [x] 1. The value is not a JSON string, is empty or whitespace-only, is not well-formed XML,
  or its root element is not `robot`. (The JSON-string check lives in the node; the rest lives
  in `urdf.rs`.)
- [x] 2. `<robot>` has no direct-child `<link>`.
- [x] 3. A link has no `name`. A joint has no `name` or no `type`. A joint has no `<parent>`
  or `<child>` element, or one of them has no `link` attribute.
- [x] 4. A joint's `type` is not exactly `revolute`, `continuous`, `prismatic`, or `fixed`.
  The match is case-sensitive, so `floating`, `planar`, and `Revolute` are all rejected.
- [x] 5. A joint's parent or child is not a link of the robot.
- [x] 6. The robot does not have exactly one root (a link that is no joint's child): it has
  zero, or two or more.
- [x] 7. A `revolute` or `prismatic` joint has no `<limit>`, or a present `lower` or `upper` is
  not a number. A missing `lower` or `upper` means `0`. `continuous` and `fixed` joints ignore
  `<limit>` entirely, even a malformed one.
- [x] 8. A present `origin xyz`, `origin rpy`, `axis xyz`, `box size`, or `mesh scale` is not
  exactly 3 numbers. This applies to fixed joints too: their axis is ignored but must still
  parse, and `axis xyz="0 0 0"` on a fixed joint MUST be accepted (Fetch ships it).
- [x] 9. A link's first `<visual>` is invalid:
  - it has no `<geometry>` child;
  - the geometry is empty, or its first element child is not one of `box`, `cylinder`,
    `sphere`, `mesh`;
  - a required attribute is missing or not a number;
  - `mesh` has no `filename`;
  - the visual's `<origin>` is malformed.

  Later `<visual>`s are not checked.

These defaults apply silently:

- a missing `<origin>`, `xyz`, or `rpy` is zeros;
- a missing `<axis>`, or an `<axis>` with no `xyz`, is `1 0 0`;
- a missing robot `name` is `"robot"`.

UNSPECIFIED inputs must never crash or hang. We **reject** all of them with a clear error,
which matches the course references and lets FK assume a clean tree:

- [x] duplicate link names or duplicate joint names;
- [x] a joint whose parent equals its child;
- [x] a link that is the child of two joints;
- [x] a link unreachable from the root, which covers every cycle once rule 6 has passed. A BFS
  from the root that doesn't visit every link means reject;
- [x] a zero-length axis on a `revolute`, `continuous`, or `prismatic` joint.

**Done when:**

- [x] `tests/urdf_validity.rs`, or unit tests in `urdf.rs`, has one broken description per
  numbered rule and per UNSPECIFIED case above, each asserting `Err` with a non-empty message;
- [x] it also has these accept cases:
  - the spec's two-link example;
  - defaults-only joints;
  - every legal number spelling (`1 -0.5 .25 3. +1 1.5e-1 -2E+0 1e-400`);
  - the full real-world-XML list (declaration with leading whitespace, PIs, comments with
    markup, `xmlns:xacro`, a default `xmlns`, single quotes, entities and char refs, CDATA,
    paired and self-closing tags, CRLF, joints before links, hollow `<joint>` elements inside
    `<gazebo>`);
  - `robots/fetch/fetch.urdf` unmodified, which should give 25 joints with root `base_link`.

## 3. Kinematics (`src/lib/kinematics.rs`)

**Spec:**

- `T_joint(q) = T_origin · T_motion(q)`, where `T_origin = Trans(xyz) · Rot(rpy)` in the
  parent frame.
- `T_motion(q)` by joint type:
  - revolute and continuous: rotate by `q` about the **normalized** axis;
  - prismatic: translate by `q · axis` with the axis **raw**, so `2 0 0` at `q = 0.7` moves
    1.4 m;
  - fixed: the identity.
- No clamping, and no wrapping of continuous joints.
- A link's pose is `T_root_link = T_root_parent · T_joint`, composed parent-first.

**Guideline:**

- [x] `joint_transform(joint, q) -> Transform`, computed as
  `joint.origin.compose(&motion(joint, q))`, never the other way around.
- [x] `robot_link_poses(robot, positions) -> Vec<Transform>` over the topologically ordered
  joints. This is the matrix-stack traversal from lecture, flattened.
- [x] `edge_tree_poses(edges: &[(parent, child, Transform)]) -> Option<(root, Vec<(link, Transform)>)>`
  for the world-state publisher. It is built only from `/tf` edges. The root is the one name
  that appears as a parent and never as a child. Visit with an explicit queue and a visited
  set, so a malformed `/tf` can't loop forever (UNSPECIFIED, but we must not hang).
- [x] Tests:
  - [x] a single translated link;
  - [x] a single rpy rotation about each axis;
  - [x] a two-link planar arm checked against paper FK at a few `q` values;
  - [x] a branching tree with fixed joints;
  - [x] a root that isn't the first link;
  - [x] a revolute joint about `0 0 2` and about `1 1 0`;
  - [x] a prismatic joint with axis `2 0 0` under a rotated origin, which checks both
    origin-then-motion order and the raw axis;
  - [x] a continuous joint at `q = 5.5`;
  - [x] `edge_tree_poses(robot's own joint edges)` equals `robot_link_poses`.

## 4. Message shapes (`src/lib/msgs.rs`)

**Spec:** these JSON shapes are fixed by the contract:

- `Stamp`: `{"sec","nanosec"}`.
- `TransformStamped`: `header{stamp, frame_id}`, `child_frame_id`,
  `transform{translation{x,y,z}, rotation{x,y,z,w}}`.
- `MatrixTransform`: `header{stamp, frame_id:"global_frame"}`, `child_frame_id`,
  `matrix[16]`.
- `Pose`: `position{x,y,z}`, `orientation{x,y,z,w}`. Extra fields are ignored.
- `JointState`: `header{stamp}`, `name[]`, `position[]`. `velocity` and `effort` may be
  absent and are ignored.

**Guideline:**

- [x] Keep every `to_json` / `from_json` in this one file, so the wire contract lives in
  exactly one place (the same role `services.rs` played in pendularm).
- [x] Copy the `Stamp` verbatim: keep `sec` and `nanosec` as the `f64` the JSON had and write
  them back unchanged. Never substitute our own clock.
- [x] `parse_pose` returns `None` on malformed input, and the node keeps its previous pose. Normalize the incoming
  quaternion defensively, since it is unit by contract.
- [x] `parse_joint_state` returns `JointState { stamp, positions: Vec<(String, f64)> }`. Pair
  `name[i]` with `position[i]`. Mismatched lengths are UNSPECIFIED, so `zip` is enough.
- [x] Tests: each shape round-trips, and the `TransformStamped` key nesting matches the spec
  byte for byte.

## 5. `param_server` node

**Spec:**

- `/param_server/set_param {name, value}`: a missing or non-string `name` gets
  `result:false` with a non-empty `status`, and nothing is stored. Otherwise store `value`
  (missing means `null`) **without interpreting it**, bump that name's version (0 → 1 on the
  first set), and reply `{version}`.
- `/param_server/get_param {name}`: reply `{value, version}`, or for a name never set,
  `result:false`, a non-empty status, and `{"value": null, "version": 0}`.

**Guideline:**

- [x] `services.rs` holds `ParamStore { entries: HashMap<String, (Json, u64)> }` plus a
  `handle(store, service, args) -> ServiceResult` that is pure and unit-testable without any
  socket. For the never-set case use `rejected(status, values)`, since that response still
  carries values.
- [x] `mod.rs` advertises both services and answers in its message loop. There is no
  publishing and no thread.
- [x] Versions are **per name**. Setting `foo` must not bump `robot_description`.
- [x] Tests:
  - [x] first set returns 1, then 2;
  - [x] the versions of two names are independent;
  - [x] a value round-trips exactly, including objects, arrays, `null`, and a 1 MiB string;
  - [x] a missing name, `name: 3`, and `name: null` are rejected and store nothing;
  - [x] getting a name that was never set returns the exact `values` above.

## 6. `robot_state_publisher` node

**Spec:**

- Poll `robot_description` through `get_param` and process every new version. Within 2 s of
  `set_param` returning `V`, a status for some version `>= V` must be set.
- Set the status with `set_param /robot_state_publisher/description_status` to
  `{version, accepted, error, loaded_version, root_link}`, and only **after** an accepted robot
  is fully in effect.
- A rejected description changes nothing: not the robot, not the joint state, not `/tf`.
- `/joint_states`: each message replaces the state. Movable joints the message doesn't name go
  to 0. Unknown names and fixed joints are ignored. Copy the stamp verbatim; before any message
  it is `{0, 0}`.
- `/tf`: publish at 5 Hz or more (the reference uses 10 Hz) only while a robot is loaded. Each
  message is complete: one entry per joint, including fixed joints, all with the same stamp. A
  late subscriber must get a current message within one period.

**Guideline: state and threads**

- [x] `services.rs` holds a pure `RobotState`:
  - `loaded: Option<(Robot, version)>`;
  - `joint_positions: HashMap<String, f64>`, replaced wholesale by each message;
  - `stamp`;
  - methods `try_load(version, &Json) -> DescriptionStatus`, `apply_joint_states(&Json)`, and
    `tf_message() -> Option<Json>`.

  None of these touch a socket.
- [x] `mod.rs` runs three things:
  1. the **message loop**, which applies `/joint_states` under the lock;
  2. a **description poller thread**, which calls `get_param` every ~100 ms and runs
     `try_load` only when the version changes;
  3. a **10 Hz `/tf` thread**.

  `NodeClient::call_service` cannot run on the reader thread, so the poller has to be its own
  thread. That is the same rule pendularm's `NodeClient` has.
- [x] **Status ordering:** inside one lock, swap in the new robot, then publish one `/tf` from
  it immediately. Release the lock, then call `set_param` for the status.

  The `/tf` thread must build **and send** each message while holding that same lock.
  Otherwise it can build a message from the old robot, lose the race, and send it after the
  status went out, which the spec forbids.
- [x] **Validate first:**
  1. If the value isn't a JSON string, reject.
  2. Otherwise run `urdf::parse_robot`, entirely outside the lock.
  3. Take the lock only to swap.

  A rejection keeps `loaded_version` and `root_link` from the robot still in effect: `0` and
  `""` when none has loaded.
- [x] Polling cost: `get_param` carries the whole description every time (up to 1 MiB, which
  parses in ~3 ms at each of 4 hops). At 10 Hz that is fine. Still, skip XML parsing whenever
  the version hasn't changed.
- [x] Joint state: build `T_joint(q)` with `positions.get(joint.name).unwrap_or(0.0)` for
  movable joints, and `q = 0` for fixed ones. Carrying joint state across a reload is
  UNSPECIFIED; keep the map as-is.
- [x] Tests (protocol level, in `tests/checkpoint.rs` and `tests/joint_state_fk.rs`):
  - [x] a status arrives within 2 s;
  - [x] after an accept, the very next `/tf` is the new robot;
  - [x] after a reject, `/tf` is unchanged and the status keeps the old
    `loaded_version`/`root_link`;
  - [x] a non-string value is rejected;
  - [x] no `/tf` is published before the first robot loads;
  - [x] partial `/joint_states` reset the unnamed joints to 0;
  - [x] unknown and fixed names are ignored;
  - [x] the stamp is copied verbatim.

## 7. `robot_world_state_publisher` node

**Spec:**

- Subscribe to `/tf` and `/global_pose`, and publish `/xform_world` at 5 Hz or more once any
  `/tf` has arrived.
- Compute from the **latest `/tf` message alone**, never merging older ones.
- Publish one entry per link, root included, each with `frame_id: "global_frame"` and
  `matrix = T_global_root · T_root_link` in column-major order. Every entry carries the stamp
  of the `/tf` it came from.
- The global pose is the identity until the first `/global_pose`, then the latest one. Add no
  rendering or y-up correction.

**Guideline:**

- [x] `services.rs`: a pure `WorldState { latest_tf: Option<Json>, global_pose: Transform }`
  with `xform_world_message() -> Option<Json>`. It uses `kinematics::edge_tree_poses` and
  `msgs`.
- [x] `mod.rs`: the message loop stores the latest `/tf` and `/global_pose`, and a 10 Hz
  thread publishes. Recompute on every tick, which is cheap and keeps the code stateless.
- [x] Reading the stamp from the first `/tf` entry is fine, since every entry carries the
  same stamp. An empty `/tf` (a robot with no joints) is UNSPECIFIED: publish nothing.
- [x] Tests:
  - [x] the root entry exists and is the identity with no pose;
  - [x] a `/global_pose` moves every matrix, root included;
  - [x] after reloading a different robot, no old link name remains;
  - [x] every rotation block is orthonormal with `det = +1`.

## 8. Runtime wiring and checkpoint gate

**Spec:**

- `make run` starts the gateway, `param_server`, `robot_state_publisher`, and
  `robot_world_state_publisher`, with no files, environment variables, or arguments, and with
  no robot loaded.
- It is ready within **10 s** of starting, and "ready" means a small valid robot set through
  `set_param` comes back accepted and appears on `/tf` and `/xform_world`.
- `make run` MUST NOT start anything that publishes `/joint_states`, `/joint_trajectory`, or
  `/global_pose`, or that sets `robot_description`.

**Guideline:**

- [x] Add the three bins, and set
  `RUN_NODES := param_server robot_state_publisher robot_world_state_publisher`.
- [x] Have `common::start_runtime()` start the broker plus all three nodes in-process on an
  ephemeral port, then `wait_for_services(&["/param_server/set_param", "/param_server/get_param"])`.
- [x] Do no heavy work at startup. Nodes connect with the 10 ms retry that `NodeClient`
  already has.
- [x] Checkpoint tests in `tests/checkpoint.rs`:
  - [x] the README Python snippet's flow, done in Rust: set the robot, wait for its status,
    and read one `/xform_world`;
  - [x] zero-config `/tf` equals each joint's `T_origin`, fixed joints included;
  - [x] `/xform_world` includes the root;
  - [x] Fetch loads unmodified;
  - [x] a synthetic robot of about 1 MiB loads. Generate a long chain, or pad it with a
    `<gazebo>` CDATA block;
  - [x] the real-world XML variants each give the same FK as the plain version.
- [x] Manual check: run `make clean && make build && make run`, then run the handout's Python
  snippet with `robots/fetch/fetch.urdf` from another shell.
- [ ] **Submit the checkpoint by 2026-10-12.**

## 9. Final: joint-state FK, topic behavior, global pose

**Spec:** The final grades categories C and D on top of A and B:

- C, joint-state FK: revolute (axis-aligned and general axes), continuous, prismatic,
  origin-then-motion order, verbatim stamps, replace semantics, ignored unknown names, and
  real robots inside their limits.
- D, topic behavior and global pose: `/tf` tracks the current state; complete messages keep
  arriving at 5 Hz or more with nothing changing; a late subscriber is served; and
  `/global_pose` is composed into every matrix.

**Guideline:**

- [x] Most of this is already built in sections 6 and 7. This section is about **tests**:
  - [x] count `/tf` and `/xform_world` messages over 2 s with no input, expecting at least 10
    of each;
  - [x] subscribe late and check the first message is complete within 200 ms;
  - [x] republish the same `/joint_states` message, which must be idempotent;
  - [x] continuous joints at ±2π;
  - [x] Fetch at random configurations inside its limits, checked against the in-process
    `robot_link_poses`.
- [ ] Measure the `/joint_states` → `/tf` latency. It should be at most one `/tf` period
  (~100 ms), well inside "a few seconds". The tests only bound it at 3 s so far.

## 10. `joint_state_publisher` (demo only, not graded)

**Spec, as the reference does it:**

- Reads `robot_description` and subscribes to `/joint_trajectory`, using the last point's
  `positions` for its `joint_names`.
- Publishes `/joint_states` with every movable joint at ~10 Hz, applying a P-servo with gain
  50/s clamped to the limits. Snapping straight to the setpoint is also allowed.
- Keeps setpoints by name even for joints not loaded yet, and applies them when a robot with
  those joints loads.
- Offers the `/joint_state_publisher/reset` service, which moves every joint to the middle of
  its limits, or to 0 for continuous joints.

**Guideline:**

- [ ] `src/lib/servo.rs` is pure. It has `Servo { setpoints: HashMap<String, f64>, positions }`
  with `step(dt, robot)` and `load(robot)`. `load` keeps shared joints, clamped to the new
  limits.
- [ ] Reuse `urdf::parse_robot` and the same polling pattern as section 6. Factor that poller
  into a shared `nodes/description_watcher.rs` when the second user appears, not before.
- [ ] A gain of 50/s at 10 Hz overshoots with plain Euler, since `50 · 0.1 = 5 > 2`. Use
  `q += (target - q) · min(1, gain · dt)` so it is stable at any tick rate.
- [ ] Add it to `DEMO_NODES`, never to `RUN_NODES`.

## 11. `finite_state_machine` (demo only, not graded)

**Spec, as the reference does it:**

- A document is `{initial_state, states:[{name, target{joint_names, positions}, epsilon, on_arrival?, transitions[{name,next_state}]}]}`.
- A valid document has:
  - at least one state;
  - unique state names;
  - transition names unique within each state;
  - every `next_state` and `on_arrival` resolving;
  - `initial_state` naming a state;
  - `epsilon >= 0`.
- On entering a state, publish its target on `/joint_trajectory`. When every named joint is
  within `epsilon`, follow `on_arrival`.
- Services:
  - `/fsm/update_logic`: validate, swap, enter the initial state, and run;
  - `/fsm/get_logic`;
  - `/fsm/set_running`: omitting `data` queries the current value;
  - `/fsm/fire_transition`: rejected while stopped;
  - `/fsm/save_to_file`: unvalidated;
  - `/fsm/load_from_file`: does not deploy;
  - `/fsm/list_saved`: sorted.
- Publish `/fsm/status` at ~10 Hz.

**Guideline:**

- [ ] `src/lib/fsm.rs` is pure:
  - `FsmDocument::from_json` / `to_json`, and `validate() -> Result<(), String>`;
  - `Fsm { document, current, entered_at, last_transition, running }` with `on_joint_states`
    and `fire`, both returning an optional setpoint to publish.

  Inject the time so tests are deterministic, as pendularm's `ik_action` does.
- [ ] Check identifiers against `^[A-Za-z0-9_-]{1,64}$` by hand, without the regex crate.
  Files go in `fsm/<id>.json` relative to the working directory, which is the project root
  under `make demo`. Create `fsm/` on the first save.
- [ ] Ship at least one choreography in `fsm/` for the robot used in the video.

## 12. Viewer, video, portfolio page (15% + 10%, graded by staff)

**Spec:**

- Build your own viewer as an external client that draws each link from `/xform_world`. The
  matrices are column-major, which is what `THREE.Matrix4.fromArray` reads.
- Record `make demo` running a choreography of your own.
- The page describes the robot, the choreography, and how the viewer draws it.
- If the video shows Fetch, the page must carry the credit line "Fetch robot description ©
  Fetch Robotics, Inc., CC BY-NC-SA 4.0".

**Guideline:**

- [ ] `viewer/` follows the pendularm `pendulum-visualizer` pattern. A tiny Rust bridge
  (TCP 9095 ↔ WebSocket/HTTP for the browser, which can't open raw TCP) plus a static three.js
  page. It stays out of the submission.
- [ ] The viewer loads the robot itself by calling `set_param robot_description` with the
  URDF text, then subscribes to `/xform_world`. It applies the y-up correction in three.js
  (rotate the root group by -π/2 about X), never in the runtime.
- [ ] Draw primitives from the first `<visual>` (box, cylinder, sphere). Mesh visuals use
  `package://` paths we can't resolve, so draw them as small boxes. Alternatively, use a robot
  of our own made from primitives for the video.
- [ ] Remember that three.js cylinders run along Y while URDF cylinders run along Z, so apply
  that fix-up per visual.

## 13. Submission

- [ ] `./make_submission.sh` writes `submission.tar.gz` with a single `URDF/` root, then
  extracts it to a temp dir and runs `make build` there, offline and locked.
- [ ] Check `make build` finishes in under 180 s from a clean `target/`.
- [ ] Check `make run` doesn't depend on `robots/`, `fsm/`, or any environment variable.
- [ ] `grep -rnE '^\s*(//|#[^!\[])' src tests Makefile make_submission.sh` returns nothing
  (the no-comments rule).
