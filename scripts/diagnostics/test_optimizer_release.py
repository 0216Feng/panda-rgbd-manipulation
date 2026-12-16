import json
import sys
from pathlib import Path
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from verify_v130_supplement import check
from run_budgeted_planning import check_result, ENVELOPE
from diagnostics.final_stage_metrics import ORDER


def test_supplement_cannot_substitute_selected_results():
    result = check()
    assert result["original_dual_passed"] and result["optimizer_supplement_complete"]
    assert result["timed_profile_passed"] and result["timed_profile_max_call_s"] <= 3
    assert len(result["raw_three_second_interface_overruns"]) == 3
    for comparison in result["evidence_for_additional_claims"].values():
        assert comparison["barrier_reduction"] is False


def inputs(clearance=0.007):
    scores = [dict(name=stage, cost=1.0, length_rad=0.5, clearance_m=clearance) for stage in ORDER]
    task = dict(
        final_state="SUCCESS",
        execution_performed=False,
        planner_id="RRTConnectkConfigDefault",
        task_profile="multistage",
        scene_profile="barrier",
        planner_interface_wall_time_s=[0.45, 3.0, 0.8],
        validated_motion_stage_count=3,
        stage_names=ORDER.copy(),
        trajectory_validation_passed=True,
        conditioning_metrics_valid=True,
        scene_object_count=2,
        conditioning_joint_path_length_l2_rad=1.5,
        conditioning_integrated_cost=3.0,
        minimum_clearance_m=clearance,
    )
    log = (
        "FINAL_STAGES_V1 "
        + json.dumps(scores)
        + "\n"
        + ("FEASIBLE_FIRST_V1 refine=1\nBOUNDED_SEED_V1 range=0.350000000\n" * 3)
    )
    return (
        dict(task_result=task, passed=True, model_inputs=dict(sha256=ENVELOPE["models"]["staged"])),
        log,
    )


def test_response_deadline_and_clearance_are_independent():
    data, log = inputs()
    assert check_result(data, log, "barrier")["accepted"]
    data["task_result"]["planner_interface_wall_time_s"][1] = 3.000001
    assert not check_result(data, log, "barrier")["accepted"]
    data, log = inputs(0.0049)
    assert not check_result(data, log, "barrier")["accepted"]
    with pytest.raises(ValueError):
        check_result(data, log.replace("FEASIBLE_FIRST_V1", "unexpected"), "barrier")
    data["task_result"]["execution_performed"] = True
    with pytest.raises(ValueError):
        check_result(data, log, "barrier")
