#!/usr/bin/env bash
# The local historical readbacks are inputs, not distributed release fixtures.
set -eo pipefail

[[ "${1:-}" =~ ^[a-z0-9_-]+$ && "${2:-}" =~ ^[0-9a-f]{40}$ && $# -ge 2 && $# -le 3
    && ( -z "${3:-}" || "${3:-}" == '--observe-acquisition-feedback'
        || "${3:-}" == '--defer-acquisition-shadow' || "${3:-}" == '--use-acquisition-guard' ) ]] || {
    printf 'usage: bash %s BATCH_ID SOURCE_COMMIT [--observe-acquisition-feedback|--defer-acquisition-shadow|--use-acquisition-guard]\n' "$0" >&2
    exit 2
}
batch=$1
source_commit=$2
flags=()
if [[ -n "${3:-}" ]]; then
    flags+=(--observe-acquisition-feedback)
    if [[ "$3" == '--defer-acquisition-shadow' ]]; then flags+=("$3"); fi
    if [[ "$3" == '--use-acquisition-guard' ]]; then flags+=("$3"); fi
fi
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/panda_manipulation:$PWD/scripts:$PWD/scripts/diagnostics/loaded_endpoint_replay:${PYTHONPATH:-}"
r=artifacts/runs
d=scripts/diagnostics/loaded_endpoint_replay
b=artifacts/baselines/lift_contact_axis_20261114
e="$r/negative_y_fixed_grasp_edges_v1"
s="$r/negative_y_endpoint_verified_20261114"
git_local() {
    git -c safe.directory="$PWD" -c core.autocrlf=false "$@"
}

for slot in 1 2; do
    [[ "$(git_local rev-parse HEAD)" == "$source_commit" && -z "$(git_local status --porcelain)" ]] || {
        printf 'frozen source changed before slot %s\n' "$slot" >&2
        exit 3
    }
    out="$r/${batch}_$slot"
    if [[ -f "$out/result.json" ]]; then
        printf 'slot %s already has a terminal record; retained\n' "$slot"
        continue
    fi
    if [[ -e "$out" ]]; then
        printf 'slot %s already exists without a terminal result; preserve and inspect it\n' "$slot" >&2
        exit 4
    fi
    printf 'starting slot %s of 2 at %s\n' "$slot" "$source_commit"
    rc=0
    config=("${flags[@]}")
    if [[ "${3:-}" == '--use-acquisition-guard' && "$slot" == 2 ]]; then
        config+=(--inject-stale-guard-descent)
    fi
    python3 "$d/check_live_transit.py" --edges "$e" --edge-audit "$e/independent_audit.json" \
        --contact "$r/negative_y_stock_contact_v1" --motion "$r/negative_y_sampled_grasp_motion_v2" \
        --survey "$s/survey/result.json" --capture "$s/input" --output "$out" \
        --execute-pregrasp-sim --execute-approach-sim --observe-side-metric --fuse-side-depth \
        --observe-silhouette --reliable-observation-depth --observe-live-lease \
        --observe-top-visibility-guard --estimator-refusal-handover --estimator-bound-full-diagnostic \
        --live-corrected-approach --closure-checker "$r/closure_sweep_prepared_build_20261114/check_loaded_endpoint" \
        --closure-parameters "$r/preplace_transfer_counterfactual_20261105/parameters.yaml" \
        --gazebo-close-probe --gazebo-lift-probe --trace-lift-contact --prepare-closure-checker \
        --screen-translation-axis world-y --live-depth-plan "$r/negative_y_world_y_-6_plan_v1" \
        --depth-screen "$r/negative_y_grasp_world_y_v2" --depth-offset-mm=-6 \
        --pitch-source "$r/negative_y_corrected_contact_v1" --gazebo-transfer-probe \
        --world-y-transfer-repeats "$r" --capture-loaded-suffix --execute-loaded-descent \
        --execute-loaded-home --execute-loaded-retreat --execute-loaded-release "$r/negative_y_release_screen_v2" \
        --release-audit "$b/minus135_measured_release_geometry.json" \
        --execute-loaded-reorientation "$r/negative_y_timed_splice_v3" --suffix-timed-audit "$b/minus135_timed_splice.json" \
        --suffix-checker "$r/transfer_spline_offline_build_20261115/check_loaded_endpoint" \
        --suffix-fk-build "$r/transfer_spline_offline_build_20261115" "${config[@]}" || rc=$?
    printf 'slot %s runner exit=%s\n' "$slot" "$rc"
    if [[ ! -f "$out/result.json" ]]; then
        printf 'slot %s lacks a terminal result; preserve it\n' "$slot" >&2
        exit 4
    fi
done
