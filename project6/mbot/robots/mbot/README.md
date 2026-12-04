# MBot Omni robot description

`omni.urdf` is a flat URDF for the MBot Omni. Its only visual is `meshes/omni.glb`, which is one
scene that already holds the chassis, the three omni wheels, the lidar, and the camera. The wheel,
lidar, and camera links are frames only, so a viewer draws the GLB once rather than repeating
wheel geometry.

Frames follow the ROS mobile-base convention: `base_link` has +X forward, +Y left, +Z up, and
`base_footprint` sits on the floor directly below it. The GLB is stored in those same
coordinates (Z up, in metres, lowest vertex at Z = 0), so the visual needs no rotation or
scale.

Frame origins were measured from the GLB's per-part bounds:

| Frame | Origin (m) | Notes |
|---|---|---|
| `base_link` | 0, 0, 0 | footprint 0.227 × 0.261 m, height 0.199 m |
| `wheel_back_link` | −0.104, 0, 0.048 | yaw 180° |
| `wheel_front_left_link` | 0.053, 0.092, 0.048 | yaw +60° |
| `wheel_front_right_link` | 0.055, −0.091, 0.048 | yaw −60° |
| `lidar_link` | −0.011, 0, 0.172 | centre of the lidar housing |
| `camera_link` | 0.087, 0, 0.107 | centre of the camera board |

Each wheel frame's X axis points radially out from the centre of the robot, which is the
wheel's spin axis. The wheels have a radius of 0.048 m. The joints are `continuous` and
nothing publishes their angles, so the runtime holds them at 0.

When the robot is driven through the MBot Bridge, `mbot_bridge_client` publishes the
`SLAM_POSE` as `/global_pose`. `/xform_world` then places `base_footprint` in the SLAM map
frame.
