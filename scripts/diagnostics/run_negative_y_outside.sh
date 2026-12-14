#!/usr/bin/env bash
# Optional local-data study. No ROS action server or robot controller is launched.
set -eo pipefail
[[ $# == 1 && $1 =~ ^[a-z0-9_-]+$ ]] || { echo 'usage: bash scripts/diagnostics/run_negative_y_outside.sh NEW_ID' >&2; exit 2; }
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/scripts:$PWD/src/panda_manipulation:${PYTHONPATH:-}"
r=artifacts/runs
src=scripts/diagnostics/loaded_endpoint_replay
dependency="$r/panda_analytical_ik_ab45e21"
v="$r/$1"
mkdir "$v"
printf '%s  %s\n' 7bab69f0c43bfb3bb640a52b244585368d10c8dd0f251d683b3be4f03f94e3a1 "$dependency/franka_ik_He.hpp" \
  c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4 "$dependency/LICENSE" | sha256sum -c -
g++ -std=c++17 -O2 -shared -fPIC -I"$dependency" -I/usr/include/eigen3 $(/usr/bin/python3-config --includes) \
  "$src/analytical_branches.cpp" -o "$v/offline_panda_ik$(/usr/bin/python3-config --extension-suffix)"
center="$r/preview_joint_refresh_pair_20261118"
peer="$r/preview_joint_refresh_native_peer_20261119"
/usr/bin/python3 "$src/check_analytic_branches.py" "$v" "$v/original_goals"
/usr/bin/python3 "$src/check_analytic_branches.py" "$v" "$v/outer" --outside-face --trace-release \
  --registered-standoff --matched-peer-review "$peer/review.json"
/usr/bin/python3 scripts/diagnostics/replay_outside_transfer.py "$v/outer" "$center" "$peer" "$v/forward" --tail
/usr/bin/python3 scripts/diagnostics/audit_outside_suffix.py "$v/forward" "$v/forward/independent.json"
