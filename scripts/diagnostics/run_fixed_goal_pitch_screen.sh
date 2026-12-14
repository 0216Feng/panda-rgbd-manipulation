#!/usr/bin/env bash
# Read-only geometry study. No controller, Gazebo process or planning-scene writer.
set -eo pipefail
[[ $# -eq 1 && "$1" =~ ^[a-z0-9_-]+$ ]] || { echo 'usage: bash scripts/diagnostics/run_fixed_goal_pitch_screen.sh NEW_RUN_ID' >&2; exit 2; }
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/scripts:$PWD/src/panda_manipulation:${PYTHONPATH:-}"
out="artifacts/runs/$1"
mkdir "$out"
diag=scripts/diagnostics/loaded_endpoint_replay
survey=artifacts/runs/negative_y_endpoint_verified_20261114/survey
fk=artifacts/runs/negative_y_exact_checker_build_20261114
params=artifacts/runs/preplace_transfer_counterfactual_20261105/parameters.yaml
positive=artifacts/runs/contact_endpoint_observation_20261101
python3 "$diag/run.py" --wider-grasp-pitch --survey "$survey" --parameters "$params" --build "$fk" \
    --survey-audit artifacts/baselines/negative_y_endpoint_20261114/independent_audit.json \
    --positive-survey "$positive/task" --positive-audit "$positive/observation_verdict.json" --output "$out/endpoints"
args=(--endpoints "$out/endpoints" --survey "$survey" --parameters "$params" --fk-build "$fk"
      --binary artifacts/runs/transfer_spline_offline_build_20261115/check_loaded_endpoint)
python3 "$diag/check_pitch_pick_place.py" "${args[@]}" --output "$out/pick"
python3 "$diag/check_pitch_pick_place.py" "${args[@]}" --output "$out/wrist" --redundancy-after "$out/pick"
