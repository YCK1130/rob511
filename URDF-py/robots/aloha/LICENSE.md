# ALOHA dual-arm description: source and license

`aloha.urdf` places two ViperX 300 S arms side by side at the back of a table, both facing
forward like a person's two arms, as a variation on the ALOHA bimanual setup. Each arm's links, joint origins, axes, limits, and visual origins are
transcribed from Trossen Robotics' `vx300s.urdf.xacro`, expanded by hand into plain URDF and
prefixed `left/` and `right/`. The table is our own.

- Source: https://github.com/Interbotix/interbotix_ros_manipulators at commit
  `0bb2b0e6d0e619bff02cf74dbd5af5681dcf80c9`, file
  `interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/vx300s.urdf.xacro`.
- Copyright (c) 2023, Trossen Robotics.
- License: BSD 3-Clause.

The `package://interbotix_xsarm_descriptions/...` meshes are not included; the viewer's
`download_meshes.sh` fetches them. Forward kinematics never needs them.
