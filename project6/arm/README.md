# Trossen RX200 arm over rosbridge

This is the Project 3 FK runtime extended to drive a real Trossen (Interbotix) ReactorX 200. A
new node, `rosbridge_robot_client`, connects to the rosbridge WebSocket server running next to
the arm's ROS 2 driver. It turns the real arm into the runtime's source of `/joint_states`, and
it forwards the runtime's `/joint_trajectory` to the arm.

```text
 browser (viewer/web)               FK runtime (127.0.0.1:9095)                 RX200 (ws://host:9090)
  host/port form --set_param external_robot--> param_server
  drag / sliders / FSM --/joint_trajectory---> rosbridge_robot_client --/rx200/commands/joint_group-->
  3D arm <---------- /xform_world ------------ robot_world_state_publisher
                                               robot_state_publisher <-- /joint_states <-- rosbridge_robot_client <-- /rx200/joint_states
```

## Set up the robot side

The arm runs the Interbotix ROS 2 driver, as in the
[rx200-rob380](https://github.com/tianyiy-tim/rx200-rob380) tutorial (ROS 2 Humble), plus a
rosbridge server:

```bash
ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=rx200
ros2 launch rosbridge_server rosbridge_websocket_launch.xml   # ws://<robot-host>:9090
```

The tutorial uses the Interbotix Python API rather than rosbridge. This client uses the same
driver interface that the API wraps: the `/rx200/joint_states` topic, the
`/rx200/commands/joint_group` and `/rx200/commands/joint_single` topics, and the
`/rx200/torque_enable` service.

## Run

```bash
./launch_arm_docker.bash                    # real arm, enter the address in the page
./launch_arm_docker.bash rx200.local 9090   # or preset it (RX200_HOST/RX200_PORT also work)
./launch_arm_docker.bash --sim              # no robot: the simulated arm from make demo
```

The script downloads the RX200 meshes once (`viewer/download_meshes.sh`) and builds the runtime
and the viewer bridge. It then runs the FK launch (`make launch`) with `rosbridge_robot_client`
and `finite_state_machine` added, and serves http://127.0.0.1:8089/.

In the page, enter the robot's IP or domain name and its rosbridge port (normally 9090) under
**Robot rosbridge**, then choose **Connect**. The chip shows **live** once the arm's joint states
are flowing. You can then:

- drag the gripper to move it (position IK), or hold **Shift** and drag a link to turn one joint;
- move the **Joints** sliders;
- send the **Home** or **Sleep** pose (sleep is `0, −1.88, 1.5, 0.8, 0`);
- **Open** or **Close** the gripper;
- turn **Torque** on or off. Torque off needs a second press within 3 s; hold the arm first.
- set the **Joint speed** (0.1 to 3 rad/s): the top speed of every arm joint on the real arm. It
  is applied when you release the slider;
- under **Gripper position**, type an `x y z` target in metres in the arm's base frame (x forward,
  y left, z up) and choose **Go to x y z**, or press **−X … +Z** to jog by **Jog step** from the
  typed target. The page solves position-only IK. A target the solver cannot reach within 5 mm is
  not sent.

Every motion goes out as `/joint_trajectory`, so a deployed `finite_state_machine` choreography
drives the real arm too.

The real-arm runtime does not run `joint_state_publisher`. The arm itself publishes the joint
states, and running both would mean two sources fighting over `/joint_states`. `--sim` (`make
demo`) is the other way around: it runs the simulator and no robot client.

## What `rosbridge_robot_client` adds

| Name | Kind | Behaviour |
|---|---|---|
| `external_robot` | parameter it watches | `{"host", "port"}` of the arm's rosbridge server. Changing it drops and reopens the connection. |
| `/joint_states` | topic it publishes | Each `/rx200/joint_states` message from the arm, keeping its stamp (throttled to 50 Hz by rosbridge). |
| `/arm/status` | topic it publishes | `{"connected", "url", "error", "gripper": "idle" or "opening" or "closing"}`, about 3 Hz. |
| `/joint_trajectory` | topic it subscribes | The last point's targets for `waist, shoulder, elbow, wrist_angle, wrist_rotate` are merged into the arm goal, clamped to the URDF limits, and sent at most 10 Hz as a `JointGroupCommand` for the `arm` group. Joints a message leaves out keep their last goal, or the measured angle if there is none. Nothing is sent before the arm has reported its joint states. |
| `/arm/gripper` | service | `{"open": bool}`. Publishes a `JointSingleCommand` of ±250 PWM to `gripper`, then 0 once `left_finger` reaches its limit (0.015 to 0.037 m). This is what the Interbotix Python API does. |
| `/arm/torque` | service | `{"enable": bool}`. Calls `/rx200/torque_enable` with `{"cmd_type": "group", "name": "all", "enable"}` and waits up to 3 s for the reply. |
| `/arm/speed` | service | `{"speed": rad/s, "acceleration"?: rad/s²}`. `speed` is 0.05 to 3.14 rad/s. `acceleration` is 0.5 to 20 rad/s² and defaults to 5.6. Calls `/rx200/set_operating_modes` for the `arm` group with `mode: "position"` and `profile_type: "velocity"`. `profile_velocity` and `profile_acceleration` are then the Dynamixel limits, in units of 0.229 rev/min (131 ≈ 3.14 rad/s) and 214.577 rev/min² (15 ≈ 5.6 rad/s²). Each joint moves at up to that speed on its own, so joints no longer all finish a pose at the same time, as they did under the driver's default time profile. Returns `{"speed", "acceleration"}`. |

The driver's default profile moves each commanded pose over about 2 s, so a 10 Hz stream of
drag targets comes out smooth. Setting a **Joint speed** switches the arm group to the velocity
profile, which lasts until the driver restarts.

## Robot description

`robots/rx200/rx200.urdf` is the RX200 description for this runtime. The repository the
assignment names, [TrossenRobotics/trossen_arm_description](https://github.com/TrossenRobotics/trossen_arm_description),
does **not** include the RX200. It covers only the newer Trossen AI arms (`wxai`,
`stationary_ai`, `mobile_ai`). The RX200 description lives in
[Interbotix/interbotix_ros_manipulators](https://github.com/Interbotix/interbotix_ros_manipulators)
as `interbotix_xsarm_descriptions/urdf/rx200.urdf.xacro`. `rx200.urdf` is that xacro expanded with
its default arguments. Its joint names match the real arm's `/rx200/joint_states` (`waist`,
`shoulder`, `elbow`, `wrist_angle`, `wrist_rotate`, `gripper`, `left_finger`, `right_finger`).
Its link names keep the driver's `rx200/` prefix (`rx200/base_link` … `rx200/ee_gripper_link`),
and its limits are the xacro's. See [robots/rx200/LICENSE.md](robots/rx200/LICENSE.md).

## Make targets

| Target | Starts |
|---|---|
| `make run` | The graded FK runtime only. |
| `make arm` | `make run` plus `rosbridge_robot_client` and `finite_state_machine` (real arm). |
| `make demo` | `make run` plus `joint_state_publisher` and `finite_state_machine` (simulated arm). |
| `make viewer` | Downloads the meshes if missing, then runs the viewer bridge on 8089/8088. |
| `make test` | Unit tests and the end-to-end tests. `tests/rosbridge_robot.rs` runs the node against a fake rosbridge server. |
