#!/usr/bin/env bash
# Read-only study on one previously acquired static RGB-D / joint / scene observation.
set -eo pipefail
[[ $# == 2 && $2 =~ ^[a-z0-9_-]+$ ]] || { echo 'usage: bash scripts/diagnostics/run_fresh_outside_plan.sh CAPTURE_DIR NEW_ID' >&2; exit 2; }
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/scripts:$PWD/src/panda_manipulation:${PYTHONPATH:-}"
cap="$1"
root="artifacts/runs/$2"
mkdir "$root"
d=scripts/diagnostics
p="$d/loaded_endpoint_replay"
r=artifacts/runs
peer="$r/preview_joint_refresh_native_peer_20261119"
center="$r/preview_joint_refresh_pair_20261118"
build="$r/panda_analytic_adapter_20261119"
trial() {
    local case="$1"
    shift
    mkdir "$case"
    /usr/bin/python3 "$p/fresh_outside_source.py" "$cap" "$peer" "$build" "$case/local" --balance-release "$@"
    /usr/bin/python3 "$d/replay_outside_entry.py" "$cap" "$case/local" "$case/entry"
    /usr/bin/python3 "$d/replay_outside_transfer.py" "$case/local" "$center" "$peer" "$case/tail" --tail \
        --fresh-capture "$cap" --connected-entry "$case/entry"
    /usr/bin/python3 "$p/check_release_neighborhood.py" "$case/local" "$case/tail" "$case/axes"
    /usr/bin/python3 "$d/audit_fresh_outside_chain.py" "$cap" "$case/local" "$case/entry" "$case/tail" "$case/axes" "$case/axes/audit.json"
}
selected="$root/initial"
trial "$selected"
n=$(/usr/bin/python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["offset_failures"])' "$selected/axes/result.json")
if [[ "$n" != 0 ]]; then
    selected="$root/alternate"
    trial "$selected" --counterexample "$root/initial/local/result.json" "$root/initial/tail/result.json" "$root/initial/axes/result.json"
fi
/usr/bin/python3 "$p/check_release_neighborhood.py" "$selected/local" "$selected/tail" "$selected/corners" --corners
/usr/bin/python3 "$d/audit_fresh_outside_chain.py" "$cap" "$selected/local" "$selected/entry" "$selected/tail" "$selected/corners" "$selected/corners/audit.json"
/usr/bin/python3 -c 'import json,sys; sys.exit(1 if json.load(open(sys.argv[1]))["failed_offsets"] else 0)' "$selected/corners/audit.json"
