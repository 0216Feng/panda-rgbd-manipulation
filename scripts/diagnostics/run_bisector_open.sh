#!/usr/bin/env bash
# One Gazebo-only open approach; a fresh build and capture, never a gripper command.
set -eo pipefail
[[ ( $# == 2 || ( $# == 3 && $3 == --cross-axis-control ) ) && $1 =~ ^[a-z0-9_-]+$ && $2 == --execute-open-sim ]] || {
    echo 'usage: bash scripts/diagnostics/run_bisector_open.sh NEW_ID --execute-open-sim [--cross-axis-control]' >&2; exit 2;
}
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/scripts:$PWD/src/panda_manipulation:${PYTHONPATH:-}"
d=scripts/diagnostics/loaded_endpoint_replay
base="artifacts/runs/$1"
mkdir "$base"
cmake -S "$d" -B "$base/build" -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
cmake --build "$base/build" --target check_loaded_endpoint -j 2
bin="$base/build/check_loaded_endpoint"
extra=()
if [[ $# == 3 ]]; then extra=(--post-stop-shift --cross-axis-control); fi
/usr/bin/python3 "$d/live_outside_pregrasp.py" "$base/world" --execute --observe-arrival --preview-open-approach \
    --vertical-checker "$bin" --checker-sha256 "$(sha256sum "$bin" | cut -d' ' -f1)" \
    --execute-open-approach --screen-visibility --bisector --observe-endpoint-sensors "${extra[@]}"
/usr/bin/python3 "$d/audit_live_outside_pregrasp.py" "$base/world" "$base/world/audit.json"
if [[ $# == 3 ]]; then
    /usr/bin/python3 "$d/endpoint_table_evidence.py" "$base/world" "$base/world/blind_shadow.json"
    /usr/bin/python3 "$d/check_table_center_closure.py" "$base/world" "$base/closure" --reference-stress
    /usr/bin/python3 "$d/absolute_endpoint_box.py" "$base/world" "$base/world/absolute_box_cells.json"
else
    /usr/bin/python3 "$d/inspect_endpoint_sensors.py" "$base/world" "$base/world/ambiguity.json"
fi
