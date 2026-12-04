# MBot Omni navigation over the MBot Bridge

This is the Project 3 FK runtime extended to navigate a real MBot Omni. A new node,
`mbot_bridge_client`, is the runtime's only link to the robot. It speaks the MBot Bridge
WebSocket protocol ([spec/MBOT_BRIDGE_PROTOCOL.md](spec/MBOT_BRIDGE_PROTOCOL.md)) and never uses LCM
or ROS. The browser viewer only talks to the runtime.

```text
 browser (viewer/web)                 FK runtime (127.0.0.1:9095)               MBot (ws://host:5005)
  host/port form  --set_param external_robot-->  param_server
  map, goal, path --/mbot/* services---------->  mbot_bridge_client  --request SLAM_POSE / SLAM_MAP-->
  3D robot  <------------- /xform_world -------  robot_world_state_publisher <-- /global_pose
                                                 robot_state_publisher <-- robot_description (omni.urdf)
                                                 mbot_bridge_client  --publish CONTROLLER_PATH / MBOT_VEL_CMD-->
```

## Interface with a robot running the MBot Bridge

1. On the robot, start SLAM and the MBot Bridge server. Check that port 5005 is reachable from
   this computer, for example with `nc -vz <mbot-host> 5005`.
2. From this directory, run

   ```bash
   ./launch_mbot_docker.bash                  # enter the address in the page
   ./launch_mbot_docker.bash mbot.local 5005  # or preset it (MBOT_HOST/MBOT_PORT also work)
   ```

   The script builds the runtime and the viewer bridge. It then runs the FK launch (`make
   launch`) with `mbot_bridge_client` added, and starts the viewer bridge on
   http://127.0.0.1:8089/. Ctrl-C stops everything.
3. Open http://127.0.0.1:8089/. Under **MBot Bridge**, enter the robot's IP address or domain name
   and its MBot Bridge port (normally 5005), then choose **Connect**. The chip turns **live**
   once `SLAM_POSE` answers. The robot is then drawn at its SLAM pose, and the map is read.
4. Click a free cell on the map to set a goal, then choose **Plan path**. The planner keeps the
   path at least **Clearance** metres from occupied cells. Check the cyan path, then choose
   **Send path**. With **Send mode** set to *stepwise* (the default), each waypoint is
   sent only after the robot is within **Arrival tolerance** of the previous one. Choose *whole*
   to hand the full path to the robot's own controller instead. The page shows which
   waypoint the robot is driving to in either mode.
5. **Stop robot** replaces the path in progress with a single waypoint at the robot's current
   pose and sends zero velocity. Keep the physical E-stop in reach anyway.

A publish gets no acknowledgement from the robot. Confirm that the robot accepted a path by
watching its pose change.

## What `mbot_bridge_client` adds

It polls `SLAM_POSE` at 5 Hz and opens a new WebSocket for each request, like the reference
client. Every call times out after 3 s, and a timeout or error is reported, not retried.

| Name | Kind | Behaviour |
|---|---|---|
| `external_robot` | parameter it watches | `{"host", "port"}` of the MBot Bridge. Changing it drops the old pose. |
| `/global_pose` | topic it publishes | The SLAM pose as a `geometry_msgs/Pose` (yaw = `theta`). `/xform_world` then places every link in the SLAM map frame. |
| `/mbot/status` | topic it publishes | `{"connected", "url", "error", "pose": {x, y, theta} or null, "odometry": {x, y, theta} or null, "mission": {"mode", "waypoint", "total", "state": "driving" or "arrived" or "stopped" or "failed", "error"} or null}`, 5 Hz. `odometry` is `MBOT_ODOMETRY`, read on the same poll, and the page shows SLAM minus odometry as Δ. The mission advances on this same 5 Hz pose poll. |
| `/mbot/get_map` | service | Requests `SLAM_MAP`, validates it, and returns the bridge's `data` unchanged (cells stay base64). |
| `/mbot/plan_path` | service | `{"goal": {x, y}, "clearance"?: m}`. Reads a fresh map and pose, runs 8-connected A* over free cells with occupied cells inflated by `clearance` (default 0.15 m), and shortcuts the result by line of sight. Returns `{"path": [{x, y, theta}]}`, starting at the robot's pose. |
| `/mbot/send_path` | service | `{"path": [{x, y, theta}], "tolerance"?: m, "mode"?: "stepwise" or "whole", "hold_heading"?: bool}`. Reads a fresh map and refuses the path if any waypoint is outside the map, unknown, or occupied. Otherwise it starts a mission that sends **one waypoint at a time**: `CONTROLLER_PATH` carries only `[current pose, next waypoint]`. The next waypoint goes out once the SLAM pose is within `tolerance` of the current one (default 0.08 m, range 0.02 to 0.5). Waypoints the robot is already within tolerance of are skipped. If a waypoint is not reached within 30 s, the mission fails and the robot is held in place. With `"mode": "whole"`, `CONTROLLER_PATH` instead carries `[current pose, every remaining waypoint]` once, and the mission only tracks progress, counting a waypoint as passed once the robot is within `tolerance` of it or of any later one. In that mode `hold_heading` (default true) replaces every waypoint's `theta` except the last one with the robot's current heading. Returns the mission progress, including its `mode`. |
| `/mbot/stop` | service | Ends any mission, publishes zero `MBOT_VEL_CMD`, then replaces the controller's path with a one-waypoint `CONTROLLER_PATH` at the current SLAM pose, then sends zero velocity 4 more times, 50 ms apart. A single zero velocity is not enough: the path controller keeps publishing its own commands and overrides it. Returns `{"held_at": pose or null}`. |
| `/mbot/reset_slam` | service | `{"channel"?: name}`. Publishes only `mbot_slam_reset_t` `{"slam_mode": 3, "slam_map_location": "", "retain_pose": false}` on `channel` (default `MBOT_SYSTEM_RESET`). No velocity or path goes out. Any mission ends without publishing anything, so it sends no more waypoints from the old map frame. **UNVERIFIED:** the MBot Bridge source defines the message type but not this channel. Check the channel name on the robot first. The bridge gives no reply, so a reset worked only if the map in the page clears. Returns `{"channel"}`. |

The map is read as the spec describes. `cells` is base64 of `width × height` signed bytes in
row-major order, with rows along y. Negative means free, 0 unknown, and positive occupied. Cell
`(col, row)` covers `origin + [col, col+1) × meters_per_cell` in x and the same in y. Before you
rely on that sign convention, check it against a real map in the page: free space shows as
purple and walls as yellow.

## Robot description

[`robots/mbot/omni.urdf`](robots/mbot/README.md) describes the MBot Omni, with
`robots/mbot/meshes/omni.glb` as its single visual. The page loads it into `robot_description`
when it connects.

## Make targets

| Target | Starts |
|---|---|
| `make run` | The graded FK runtime only (gateway, `param_server`, `robot_state_publisher`, `robot_world_state_publisher`). |
| `make mbot` | `make run` plus `mbot_bridge_client`. |
| `make viewer` | The viewer bridge: HTTP on 8089, WebSocket relay on 8088. |
| `make test` | Unit tests and the end-to-end tests. `tests/mbot_bridge.rs` runs the runtime and the node against a fake MBot Bridge. |

The viewer bridge downloads `tungstenite` the first time it is built. The runtime itself builds
offline.

## Layout

- `src/lib/websocket.rs`, `src/lib/base64.rs`: a small, dependency-free WebSocket client.
- `src/lib/mbot_msgs.rs`, `src/lib/mbot_bridge.rs`: the MBot Bridge envelope and per-call link.
- `src/lib/occupancy.rs`, `src/lib/grid_planner.rs`: map decoding and A*.
- `src/nodes/mbot_bridge_client_node/`: node wiring (`mod.rs`) and service logic (`services.rs`).
- `viewer/web/`: the three.js page (`map-view.js` draws the occupancy grid and path).
- `spec/`: the FK runtime contract (unchanged) and the MBot Bridge protocol.
