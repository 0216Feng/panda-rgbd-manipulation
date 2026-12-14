#!/usr/bin/env bash
# Isolated fresh Gazebo trials; never a registered qualification suite.
set -eo pipefail

if [[ $# -lt 3 || ! "$1" =~ ^[a-z0-9_-]+$ || ! "$2" =~ ^[0-9a-f]{40}$ ]]; then
    printf 'Usage: %s RUN_NAME SOURCE_COMMIT [--timing-pair|--projected|--bridge[-slower|-pair|-descent] FIXTURE SHA256] center_tall_barrier [positive_y_barrier]\n' "$0" >&2
    exit 2
fi
out="artifacts/runs/$1"
commit=$2
shift 2
variants=(ranked)
observe=()
if [[ "$1" == '--timing-pair' ]]; then
    shift
    [[ $# -eq 1 && "$1" == 'center_tall_barrier' ]] || exit 2
    variants+=(stretched)
    observe+=(--observe-carry-contacts)
elif [[ "$1" == '--projected' ]]; then
    shift
    [[ $# -ge 1 ]] || exit 2
    variants=(projected)
    observe+=(--observe-carry-contacts)
elif [[ "$1" == '--bridge' || "$1" == '--bridge-slower' || "$1" == '--bridge-pair' || "$1" == '--bridge-descent' || "$1" == '--bridge-place' ]]; then
    [[ $# -eq 4 && -f "$2" && "$3" =~ ^[0-9a-f]{64}$ && "$4" == 'center_tall_barrier' ]] || exit 2
    variants=(bridge)
    observe+=(--enable-flat-transfer-spline-projection --calibrated-bridge-capture "$2" --calibrated-bridge-sha256 "$3")
    if [[ "$1" != '--bridge' ]]; then observe+=(--calibrated-bridge-slower); fi
    if [[ "$1" == '--bridge-pair' ]]; then variants=(reference slower); fi
    if [[ "$1" == '--bridge-descent' || "$1" == '--bridge-place' ]]; then
        variants=(reference)
        observe+=(--calibrated-bridge-preview-descent)
        if [[ "$1" == '--bridge-place' ]]; then observe+=(--calibrated-bridge-execute-placement); fi
    fi
    shift 3
fi
for scene in "$@"; do
    case "$scene" in center_tall_barrier|positive_y_barrier) ;; *) exit 2 ;; esac
done
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/panda_manipulation:$PWD/scripts:${PYTHONPATH:-}"

frozen() {
    [[ "$(git rev-parse HEAD)" == "$commit" && -z "$(git status --porcelain)" ]]
}

frozen
mkdir "$out"
for scene in "$@"; do
    frozen
    base="$out/$scene"
    id="obstacle.$scene.01"
    mkdir "$base"
    echo "Capturing $id"
    python3 scripts/capture_controlled_rgbd_snapshot.py --output-dir "$base/input" \
      --sensor-implementation serialized --sensor-binding absolute_sdf --regression-scene "$id" \
      > "$base/acquisition.log" 2>&1
    for variant in "${variants[@]}"; do
      frozen
      options=("${observe[@]}")
      if [[ "$variant" == stretched ]]; then options+=(--enable-flat-transfer-time-stretch); fi
      if [[ "$variant" == projected ]]; then options+=(--enable-flat-transfer-spline-projection); fi
      if [[ "$variant" == reference || "$variant" == slower ]]; then options+=(--calibrated-bridge-role "$variant"); fi
      echo "Running watched calibrated transfer: $id $variant"
      code=0
      python3 scripts/run_shared_hand_python_smoke.py --output-dir "$base/$variant" --timeout-s 240 \
      --sensor-implementation serialized --sensor-binding absolute_sdf \
      --regression-scene "$id" --placement-goal-xy .5 -.3 \
      --controlled-target-snapshot-file "$base/input/snapshot.json" --observe-home-feedback --require-clean-shutdown \
      --payload-contact-policy shared_payload_contacts_v1 \
      --owned-attachment-calibration-policy python_owned_attachment_pose_calibration_v2 \
      --payload-settling-policy shared_payload_settling_reset_v2 --payload-recovery-policy shared_failed_lift_recovery_v1 \
      --task-geometry-policy shared_nominal_geometry_v1 --observe-physical-trace --observe-transfer-rotation \
      --grasp-selection-policy first_complete_suffix_v1 --arm-timing-policy shared_arm_timing_v1 \
      --computation-budget-policy shared_task_computation_budget_v1 --start-scene-admission-policy shared_start_scene_admission_v1 \
      --numeric-limits-policy shared_planning_numeric_limits_v1 --pregrasp-probe-policy shared_palm_pregrasp_1s_v1 \
      --arm-action-deadline-policy owned_arm_action_deadlines_v1 --enable-continuous-loaded-descent \
      --enable-transfer-duration-guard --owned-execute-trajectory --command-clearance-policy phase_world_clearance_v1 \
      --open-reverse-branch-policy planned_open_reverse_seed_v1 --enable-tilted-grasp-standoff --enable-neutral-pre-place \
      --enable-lazy-pregrasp --enable-calibrated-suffix --post-lift-refresh-policy python_post_lift_owned_refresh_v1 \
      --finger-contact-profile flat_pad_v1 --enable-low-attitude-transfer --private-sparse-transfer-response \
      --private-bounded-joint-search --gripper-execution-policy shared_hand_execution_v1 --enable-scene-ranked-pregrasp \
      --loaded-transfer-watch-policy owned_loaded_transfer_watch_v1 --loaded-transfer-pose-clock acquisition \
      "${options[@]}" > "$base/$variant.log" 2>&1 || code=$?
      printf '%s\n' "$code" > "$base/$variant.exit"
      echo "Finished $id $variant: exit=$code"
      test -f "$base/$variant/result.json"
    done
done
frozen
