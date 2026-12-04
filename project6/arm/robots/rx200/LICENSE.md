# RX200 robot description license

`rx200.urdf` is a flattened copy of `interbotix_xsarm_descriptions/urdf/rx200.urdf.xacro` from
https://github.com/Interbotix/interbotix_ros_manipulators, expanded with that file's default
arguments (`robot_name:=rx200`, gripper bar and fingers shown, no AR tag, no world frame). The
inertial, collision, transmission, and Gazebo elements were left out because the FK runtime does
not read them. The visual meshes are not redistributed here: `viewer/download_meshes.sh`
fetches them from the same repository.

The Interbotix descriptions and meshes are distributed by Trossen Robotics under the BSD 3-Clause
License. `viewer/download_meshes.sh` copies that repository's `LICENSE` file, with its full text and
copyright notice, to `viewer/web/meshes/interbotix_xsarm_descriptions/LICENSE`.
