#!/usr/bin/env bash
# Offline only. Private captures and the previously audited checker build are required.
set -eo pipefail
[[ $# == 1 && $1 =~ ^[a-z0-9_-]+$ ]] || { echo 'usage: bash scripts/diagnostics/run_negative_y_posture_branches.sh NEW_RUN_ID' >&2; exit 2; }
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/scripts:$PWD/src/panda_manipulation:${PYTHONPATH:-}"
r=artifacts/runs
d=scripts/diagnostics/loaded_endpoint_replay
mkdir "$r/$1"
checker=$r/transfer_spline_offline_build_20261115/check_loaded_endpoint
common=(--fk-build "$r/coupled_clearance_fk_20261118" --parameters "$r/preplace_transfer_counterfactual_20261105/parameters.yaml")
/usr/bin/python3 "$d/compare_release_geometry.py" "${common[@]}" --checker "$checker" --trace-branch \
  --release "$r/v1_full_20260913_2fa0440" --survey "$r/negative_y_endpoint_verified_20261114/survey" \
  --exact "$r/negative_y_exact_redundancy_control_20261114" \
  --endpoint-audit artifacts/baselines/negative_y_exact_endpoint_20261114/independent_audit.json --output "$r/$1/place"
/usr/bin/python3 "$d/check_pick_branch.py" "${common[@]}" --binary "$checker" \
  --shared "$r/shared_grasp_search_20261118" --manifest artifacts/baselines/shared_grasp_search_20261118/cohort.json \
  --output "$r/$1/pick"
