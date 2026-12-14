[English](physical_frame_readback.md) | [简体中文](physical_frame_readback.zh-CN.md)

# Physical Frame Readback

`scripts/audit_gazebo_frames.py` is an offline diagnostic for Gazebo Harmonic /
ROS 2 Jazzy. It reads an original `gz.msgs.Scene` text response, concatenated
`gz.msgs.Pose_V` JSON from `/world/panda_table/pose/info`, and the actual spawned
URDF. It sends no robot, gripper, scene, pose, wrench or clock commands.

Gazebo poses are parent-relative, not all world-relative. The tool binds IDs and
names to the Scene hierarchy, composes parent chains within each timestamped
message, and rejects duplicate/missing/renamed entities, bad poses and
non-increasing clocks. See the [Gazebo 8 implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/scene_broadcaster/SceneBroadcaster.cc).

Fixed URDF frames removed by simulation link lumping are explicitly reconstructed
from a physical ancestor using only fixed joints. The report names that ancestor
and flags rigidly derived hand/base frames. Joint FK is not used to construct
these physical frames. Simulator observations are not real-hardware metrology
and do not prove gripping contact.

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/audit_gazebo_frames.py --scene /path/to/scene_info.pbtxt \
  --poses /path/to/poses.json --urdf /path/to/spawned_robot.urdf \
  --output /path/to/new_frame_report.json
```

Output must be new; inputs are not modified. Reports retain input hashes,
simulation stamps, world base/hand/target poses, base-to-hand and hand-to-target
transforms. Inputs are bounded to 32 MiB each and 4096 frames; oversize captures
fail rather than produce a silently truncated pass.

Projection success is not pick success or qualification. FK comparison needs a
separate joint-time alignment with a declared tolerance. The initial stationary
diagnostic paired 23/30 captured frames within 1 ms and found numerical agreement.
It did not exercise carrying, detect slip, validate hand-eye calibration or close
the v1.1 acceptance gates.
