# URDF viewer

An external client of the Project 3 runtime. It loads ALOHA or Fetch into `robot_description`, subscribes
to `/xform_world`, and draws each link with three.js from the column-major matrices it receives.
It is not part of the submission (`make_submission.sh` excludes `viewer/`).

## Run

```bash
./viewer/download_meshes.sh   # once: Fetch (CC BY-NC-SA 4.0) and ViperX 300 S (BSD 3-Clause) meshes
make demo                     # terminal 1
make viewer                   # terminal 2
```

Open http://127.0.0.1:8089/ for the two-arm ALOHA, or http://127.0.0.1:8089/?robot=fetch for
Fetch. Bring your own copy of the song and save it as `viewer/web/audio/rickroll_10s.mp3` (ignored by
git); the page loads it on its own.

The Choreography panel holds keyframes: a song time plus every joint's angle. Drag an arm in the
3D view to move its gripper: the page solves position IK for that arm (damped least squares,
`web/js/ik.js`) on a plane facing the camera. Hold **Shift** while dragging to turn just the joint
that link hangs from instead. Either way the page publishes the angles on `/joint_trajectory`, so
the pose you see is the runtime's own FK. **Record pose** stores the current pose at the current
song time, and each row can be retimed, renamed, revisited, or overwritten with the pose on screen.
Presets from `fsm/rickroll_<robot>_sync.json` can be added too.

While sync is on, the page turns the keyframes into an FSM document (one state per keyframe, a
`to_<state>` transition between every pair), deploys it with `/fsm/update_logic`, and fires the
transition for the keyframe at the current song time, so scrubbing the audio moves the robot.
**Save** writes the keyframes to `viewer/choreography/<audio>_<robot>.json` and the generated FSM to
`fsm/<audio>_<robot>.json` through `/fsm/save_to_file`; the page reloads the keyframes next time.

**Free dance** instead deploys `fsm/rickroll_<robot>.json`, which advances on its own through
`on_arrival`; add `&free` to the URL to start it on connect. Press **H** to hide the controls
while recording and **Space** to play or pause the song.

The bridge serves `web/`, `../robots/`, and `choreography/` over HTTP on 8089 and relays the rosbridge TCP/JSON
protocol on `127.0.0.1:9095` to a WebSocket on 8088, since a browser cannot open a raw TCP socket.

Fetch robot description © Fetch Robotics, Inc., CC BY-NC-SA 4.0
ViperX 300 S description and meshes © Trossen Robotics, BSD 3-Clause

The bridge never blocks the broker: it drains the runtime's messages on its own thread and drops
them when a browser stops reading (Chrome freezes background tabs), so a stalled tab cannot stall
the broker into expiring every node's heartbeat.
