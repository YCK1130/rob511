# Project 6: real robots over MBot Bridge and rosbridge

Project 6 extends the Project 3 forward-kinematics publish-subscribe runtime (`../URDF`) so that it
can drive real robots. It is split into two self-contained subprojects. Each one is a copy of the
FK runtime and viewer with one extra node that talks to the robot:

| Subproject | Robot | Extra node | Robot protocol | Launch |
|---|---|---|---|---|
| [`mbot/`](mbot/README.md) | MBot Omni | `mbot_bridge_client` | MBot Bridge, `ws://<host>:5005` | `mbot/launch_mbot_docker.bash` |
| [`arm/`](arm/README.md) | Trossen ReactorX 200 (RX200) | `rosbridge_robot_client` | ROS 2 rosbridge, `ws://<host>:9090` | `arm/launch_arm_docker.bash` |

Both extra nodes read the robot's address from the same runtime parameter, `external_robot`,
which holds `{"host": "<ip or domain>", "port": <port>}`. Each viewer page has a host/port form
that sets this parameter, and each launch script can preset it from its command line. The
runtimes share the local ports 9095 (FK gateway), 8088, and 8089 (viewer), so run one
subproject at a time. That means one external robot is connected at a time.

Neither node changes the Project 3 contract. `make run` in each subproject still starts only the
graded FK nodes. The robot connection is an extra node, added by `make mbot` or `make arm`.

`Prompt_ rosbridge and MBot Bridge Extensions (instructor).docx` holds the assignment prompts.
