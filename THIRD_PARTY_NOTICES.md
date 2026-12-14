[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](THIRD_PARTY_NOTICES.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](THIRD_PARTY_NOTICES.zh-CN.md)

# Third-Party Notices

## MoveIt Resources Panda description

`src/panda_manipulation/urdf/panda_balanced.urdf.xacro` is derived from the
Franka Panda description distributed by the MoveIt Resources project:

- Upstream repository: https://github.com/moveit/moveit_resources
- Upstream package: `panda_description`
- Upstream branch used by the ROS2 package: `ros2`
- License: Apache License 2.0

The local derivative changes the right-finger inertial mass to match the left
finger. It is loaded by this project's simulation/control integration. The file
retains its origin notice and carries a prominent modification note.

The Apache-2.0 text is included at
[`LICENSES/Apache-2.0.txt`](LICENSES/Apache-2.0.txt). Meshes are not copied into
this repository; the Xacro references the separately installed
`moveit_resources_panda_description` package at runtime.

## MoveIt 2.12.4 MoveGroup Entry Point

`src/panda_manipulation_cpp/third_party/moveit2/move_group.cpp` is a narrowly
modified copy of the [upstream entry point](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/move_group/src/move_group.cpp).
Copyright (c) 2012, Willow Garage, Inc. All rights reserved. Its BSD-3-Clause
copyright notice, redistribution conditions and disclaimer remain at the top
of that file and are installed with the source/provenance documentation in
the package share directory. The original SHA-256 and local lifecycle changes
are recorded in `third_party/moveit2/provenance.json`; a test reconstructs the
exact upstream file. This derivative is not relicensed under MIT and does not
imply upstream endorsement. Runtime selection is explicit and opt-in; see
the [lifecycle contract](docs/native_service_lifecycle.md).

## Gazebo 8.11.0 Sensors Stop Candidate

`src/panda_gazebo_sensors/third_party/gz_sim8/Sensors.cc` and `Sensors.hh` derive
from [Gazebo Sensors](https://github.com/gazebosim/gz-sim/tree/gz-sim8_8.11.0/src/systems/sensors),
Copyright (C) 2018 Open Source Robotics Foundation, Apache-2.0. The preserved
license header, prominent local-modification notice, upstream LICENSE and
[blob provenance](src/panda_gazebo_sensors/third_party/gz_sim8/UPSTREAM.json) ship
with the package. Only Stop serialization and its notice differ; CMake verifies
the reconstructed upstream source and exact patch positions. This derivative
is not MIT-relicensed or upstream-endorsed. It installs outside default plugin
search paths and is not automatically activated. See the
[candidate limits](src/panda_gazebo_sensors/README.md).

ROS2, MoveIt2, Gazebo, OpenCV, OMPL, and other installed dependencies keep their
respective upstream licenses. They are dependencies, not relicensed by this
project's MIT license.
