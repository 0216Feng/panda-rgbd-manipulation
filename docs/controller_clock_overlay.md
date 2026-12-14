# Optional Controller Clock Overlay

[English](controller_clock_overlay.md) | [中文](controller_clock_overlay.zh-CN.md)

This is an experimental, opt-in local backport for ROS Jazzy controller-manager
4.44.0. It does not install into `/opt/ros`, alter shell startup files or disable
consumer timestamp checks. It is not enabled by the default project launch files.

In simulation the patch uses the supplied simulation-step time for controller
timestamps and periods. Zero-time fallback and non-simulation clock behavior
remain unchanged. Repeated input times are not artificially advanced.
See the [upstream report](https://github.com/ros-controls/ros2_control/issues/3683)
and [proposed upstream change](https://github.com/ros-controls/ros2_control/pull/3684).
This project carries a local backport, not an assertion that the proposal shipped.

From an Ubuntu/WSL shell with ROS Jazzy sourced:

```bash
python3 scripts/build_controller_clock_overlay.py
python3 scripts/build_controller_clock_overlay.py --build \
  --output-dir artifacts/runs/controller_clock_overlay_v1
```

The first command only prints a plan. The second downloads the official pinned
commit, builds original and patched libraries in separate directories, checks the
actual loader selection and runs four no-motion tests. Original code must fail
only the frozen-clock test; the patched library must pass all four. ABI dependency
versions must match 4.44.0. Logs, XML, input hashes and a successful `profile.json`
are retained locally. An existing output directory is never overwritten. A local
Git mirror can be supplied with `--source-repository`; the exact commit is still
mandatory. The upstream Apache-2.0 license remains in the downloaded source.

A controlled, headless shared-hand development smoke can opt in with
`--controller-clock-profile artifacts/runs/controller_clock_overlay_v1/profile.json`.
The runner verifies the build inputs, library hashes and test XML, exposes only
the selected library in the isolated launch environment, and records its path,
device and inode from the owned Gazebo SDK's live maps. This is a pre-stop
observation, not a motion interlock. No default or qualification runner opts in.
Do not substitute overlay runs for existing
failed trials. The original collision, holding, path-length and shutdown checks
remain mandatory. No complete-task reliability improvement is awarded by this tool.
