[English](clean-wsl-preflight.md) | [简体中文](clean-wsl-preflight.zh-CN.md)

# Independent Noble userland: preflight

Historical preflight notes. v1.1.0 completed a four-package build and tests in a separate Ubuntu 24.04.5 userland. [Release decision](releases/v1.1.0-status.json)

This local release check uses a separately registered Ubuntu 24.04 WSL2 distribution. It shares the Windows machine and WSL kernel, not the development distribution's package database, libraries, home or ROS overlay. It is neither Docker nor an independent physical machine. Do not use the normal development Ubuntu for these commands.

From PowerShell, use the official WSL catalog. Choose an unused name/directory; the script deliberately accepts only `PandaJazzyAudit`. Do not reinstall over an existing instance. The virtual disk grows on demand up to the specified limit.

```powershell
wsl --install Ubuntu-24.04 --name PandaJazzyAudit --location "$env:LOCALAPPDATA\PandaJazzyAudit" --vhd-size 64GB --no-launch --web-download
$file = (Resolve-Path scripts/diagnostics/clean_wsl_preflight.sh).Path
$linux = (wsl -d PandaJazzyAudit -u root -- wslpath -u "$file").Trim()
wsl -d PandaJazzyAudit -u root -- bash "$linux" inventory
wsl -d PandaJazzyAudit -u root -- bash "$linux" repository
wsl -d PandaJazzyAudit -u root -- bash "$linux" resolve
```

The first phase requires no preinstalled Jazzy userland; it hashes the pristine package inventory. The second verifies a pinned official `ros2-apt-source` Noble package by SHA-256 before enabling the signed repository. The third simulates dependency resolution. Failed attempts remain under the instance's private `/var/tmp/panda-jazzy-clean-preflight`; do not erase or recreate successful phases. No Windows source tree is used as a build or install prefix. See the [official Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

**SDK pin.** The current main-repository vendor package contained Gazebo Sim 8.15.0, not the project's exact 8.11.0 requirement. `probe_clean_ros_snapshot.py 2026-04-13` verified the official snapshot signature, signed package index and vendor payload. The snapshot contains 8.11.0 and the matching MoveIt Core package. Use its reported private directory as the second argument to `clean_snapshot_packages.sh resolve` in the same guest, then use `install` only after reviewing the frozen resolution. The guest's separate APT configuration keeps the main ROS origin out of the dependency plan. See the [official snapshot instructions](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/Snapshot-Repository.rst).

After an interrupted install, verify no APT/dpkg process remains. `clean_snapshot_packages.sh resume <interrupted-attempt-directory>` compares against the original plan, finishes pending package configuration, allows only remaining pinned entries and installs them from cache with downloading disabled. It verifies every original package/version at completion. It does not rewrite the interrupted attempt or use its exit status as proof.

After installation, use `clean_wsl_checkout.sh checkout <40-digit-commit> <mounted-repository>`, then `clean_wsl_checkout.sh rosdep <40-digit-commit>` inside the audit guest. The first copies Git objects into a new Linux-native unprivileged checkout. The second uses snapshot-matched rosdep rules and the separate APT configuration, and explicitly installs `gdb` for the Linux debugger test because it is not a rosdep key. `run_clean_wsl_build.sh <40-digit-commit>` invokes the supervised build, prefix, tests and installed graph probes in that guest.

The resumed installation on 2026-11-24 used cached packages only. All 1,358 planned versions were verified, `dpkg --audit` was empty, and the installed Gazebo CMake file reported exactly 8.11.0. The earlier interrupted installation remains incomplete. At `58d7ac52`, the snapshot-pinned rosdep check succeeded without skipping any dependency keys; the original recipe had incorrectly listed the colcon build type `ament_python` as a rosdep build-tool dependency.

**This does not pass gate 5.** Still required: install dependencies from declared sources, build all three packages in a clean checkout of the frozen commit with the exact Gazebo SDK constraint, run automated tests and the installed ROS graph, and bind all evidence to the revision and packages. Do not import developer binaries or relax an unavailable version.
