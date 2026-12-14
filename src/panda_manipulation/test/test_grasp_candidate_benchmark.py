import argparse
import importlib.util
import json
import sys
from pathlib import Path
import pytest


ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "run_grasp_candidate_benchmark.py"
SPEC = importlib.util.spec_from_file_location("grasp_candidate_benchmark", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def args(**overrides):
    values = {
        "seed": 42,
        "challenge_obstacles": False,
        "challenge_scenario": None,
        "challenge_jitter_m": 0.0,
        "randomize_target": True,
        "target_x_min": 0.48,
        "target_x_max": 0.56,
        "target_y_min": -0.06,
        "target_y_max": 0.06,
        "trials": 3,
    }
    values.update(overrides)
    return argparse.Namespace(**values)


def success_payload(
    planner="RRTConnectkConfigDefault",
    trial=1,
    planning_pipeline="ompl",
):
    return {
        "trial": trial,
        "scenario_index": trial,
        "scenario_name": f"scene_{trial}",
        "target_x": 0.52,
        "target_y": 0.01,
        "planning_pipeline_id_requested": planning_pipeline,
        "planner_id_requested": planner,
        "final_state": "SUCCESS",
        "failure_reason": None,
        "elapsed_s": 12.0 + trial,
        "source_sha256": "abc",
        "physical_execution_verified": False,
        "grasp_candidate_prevalidation_round": 1,
        "grasp_candidate_prevalidation_results": [
            {
                "yaw_offset_deg": 0.0,
                "feasible": True,
                "score": 10.0,
                "cartesian_fraction": 1.0,
                "joint_limit_margin": 0.4,
                "translational_manipulability": 0.02,
                "translational_isotropy": 0.3,
                "minimum_singular_value": 0.1,
                "minimum_obstacle_clearance_m": 0.05,
                "minimum_obstacle_clearance_robot_link": "panda_link7",
                "minimum_obstacle_clearance_world_object": "obstacle",
                "minimum_scene_clearance_m": 0.02,
                "minimum_scene_clearance_robot_link": "panda_leftfinger",
                "minimum_scene_clearance_world_object": "table",
                "joint_path_length_rad": 1.5,
                "max_joint_step_rad": 0.08,
                "joint_path_tortuosity": 1.2,
                "planning_time_s": 0.25,
            }
        ],
        "selected_grasp_candidate_metrics": {
            "yaw_offset_deg": 0.0,
            "score": 10.0,
            "planning_time_s": 0.25,
            "joint_path_length_rad": 1.5,
            "max_joint_step_rad": 0.08,
            "joint_path_tortuosity": 1.2,
            "minimum_obstacle_clearance_m": 0.05,
            "joint_limit_margin": 0.4,
            "translational_isotropy": 0.3,
        },
    }


def test_random_scenarios_are_seeded_and_repeatable():
    first = MODULE.scenarios_from_args(args())
    second = MODULE.scenarios_from_args(args())
    assert first == second
    assert len(first) == 3
    assert len({(item.target_x, item.target_y) for item in first}) == 3


def test_challenge_scenarios_cycle_without_randomizing_geometry():
    scenarios = MODULE.scenarios_from_args(
        args(challenge_obstacles=True, randomize_target=False, trials=4)
    )
    assert [item.name for item in scenarios] == [
        item.name for item in MODULE.CHALLENGE_SCENARIOS
    ] + [MODULE.CHALLENGE_SCENARIOS[0].name]


def test_challenge_jitter_is_seeded_and_preserves_relative_geometry():
    settings = args(
        challenge_obstacles=True,
        randomize_target=False,
        challenge_jitter_m=0.02,
        trials=6,
    )
    first = MODULE.scenarios_from_args(settings)
    second = MODULE.scenarios_from_args(settings)
    assert first == second
    assert len({(item.target_x, item.target_y) for item in first}) == 6
    for index, scenario in enumerate(first):
        base = MODULE.CHALLENGE_SCENARIOS[index % len(MODULE.CHALLENGE_SCENARIOS)]
        assert scenario.name == f"{base.name}_jitter_{index + 1:03d}"
        assert abs(
            (scenario.target_x - scenario.obstacle_pose_xyz[0])
            - (base.target_x - base.obstacle_pose_xyz[0])
        ) < 1e-12
        assert abs(
            (scenario.target_y - scenario.obstacle_pose_xyz[1])
            - (base.target_y - base.obstacle_pose_xyz[1])
        ) < 1e-12
        assert scenario.obstacle_size_xyz == base.obstacle_size_xyz


def test_launch_command_is_explicitly_planning_only(tmp_path):
    scenario = MODULE.CHALLENGE_SCENARIOS[0]
    command = MODULE.build_launch_command(
        scenario,
        "ompl",
        MODULE.PLANNER_SUITE[0],
        tmp_path / "world.sdf",
        True,
    )
    assert "run_pick_validator:=false" in command
    assert "enable_grasp_candidate_prevalidation:=true" in command
    assert "stop_after_grasp_candidate_prevalidation:=true" in command
    assert "planning_pipeline_id:=ompl" in command
    assert "rotate_equivalent_grasp_approach:=false" in command
    assert "grasp_pitch_offset_deg:=0.000000" in command
    assert f"planner_ids_csv:={MODULE.PLANNER_SUITE[0]}" in command
    assert any(value.startswith("static_environment_world:=") for value in command)


def test_pipeline_process_death_fails_fast_with_exception_context():
    line = "[ERROR] [pick_plan_pipeline-16]: process has died [pid 42]"
    reason = MODULE.pipeline_process_death_reason(line, "TypeError: bad call")
    assert reason == "pick pipeline process died: TypeError: bad call"
    assert MODULE.pipeline_process_death_reason("move_group ready", "") is None


def test_required_clearance_service_crash_cannot_be_hidden_by_pipeline_success():
    line = "[ERROR] [trajectory_clearance_server-10]: process has died [exit code -11]"
    reason = MODULE.pipeline_process_death_reason(line, "")
    assert "required trajectory clearance service died" in reason
    assert "exit code -11" in reason
    assert MODULE.pipeline_process_death_reason(
        "[trajectory_clearance_server-10]: Ready to evaluate", "") is None


def test_pipeline_success_without_strict_candidate_fails_closed():
    payload = success_payload()
    payload["grasp_candidate_prevalidation_results"][0]["feasible"] = False
    corrected = MODULE.enforce_strict_prevalidation_outcome(payload)
    assert corrected["final_state"] == "FAILED"
    assert "without a strict-feasible" in corrected["failure_reason"]
    assert payload["final_state"] == "SUCCESS"


def test_strict_candidate_success_is_preserved():
    payload = success_payload()
    assert MODULE.enforce_strict_prevalidation_outcome(payload) is payload


def test_trial_row_preserves_planning_metrics_and_denies_physical_claim():
    row = MODULE.trial_row(success_payload())
    assert row["candidate_count"] == 1
    assert row["planning_pipeline_id"] == "ompl"
    assert row["feasible_candidate_count"] == 1
    assert row["selected_max_joint_step_rad"] == 0.08
    assert row["selected_joint_path_tortuosity"] == 1.2
    assert row["scenario_family"] == "scene_1"
    assert row["prevalidation_outcome"] == "strict_feasible"
    assert row["physical_execution_verified"] is False


def test_trial_outcomes_separate_recovery_required_from_hard_failure():
    recovery = success_payload()
    recovery.update(
        final_state="FAILED",
        failure_reason=(
            "grasp candidate prevalidation requires bounded recovery; "
            "no strict-feasible candidate was found"
        ),
    )
    hard = success_payload()
    hard.update(final_state="FAILED", failure_reason="planning goal rejected")
    assert (
        MODULE.trial_row(recovery)["prevalidation_outcome"]
        == "bounded_recovery_required"
    )
    assert MODULE.trial_row(hard)["prevalidation_outcome"] == "hard_failure"

    validated_recovery = success_payload(trial=4)
    validated_recovery.update(
        validation_scope="full_pipeline_plan_only",
        steps=[
            {
                "step": "grasp_candidate_prevalidation_fallback_selected",
                "success": True,
                "reason": "bounded_recovery_required=true",
            },
            {"step": "return_home", "success": True, "reason": "planned"},
        ],
    )
    assert (
        MODULE.trial_row(validated_recovery)["prevalidation_outcome"]
        == "recovery_validated"
    )

    summary = MODULE.summarize_trials(
        [success_payload(), recovery, hard, validated_recovery]
    )
    assert summary["schema_version"] == 4
    assert summary["prevalidation_successes"] == 1
    assert summary["validated_recovery_successes"] == 1
    assert summary["planning_successes"] == 2
    assert summary["bounded_recovery_required"] == 1
    assert summary["hard_failures"] == 1
    assert summary["by_planner"][0]["validated_recovery_successes"] == 1
    assert summary["by_planner"][0]["bounded_recovery_required"] == 1
    assert summary["by_planner"][0]["hard_failures"] == 1


def test_full_pipeline_failure_preserves_strict_prevalidation_success():
    payload = success_payload()
    payload.update(
        final_state="FAILED",
        failure_reason="ompl_to_pre_place: no valid plan",
        validation_scope="full_pipeline_plan_only",
        steps=[
            {
                "step": "grasp_candidate_prevalidation_selected",
                "success": True,
                "reason": "bounded_recovery_required=false",
            },
            {
                "step": "ompl_to_pre_place",
                "success": False,
                "reason": "no valid plan",
            },
        ],
    )
    row = MODULE.trial_row(payload)
    assert row["prevalidation_outcome"] == "strict_downstream_failure"
    summary = MODULE.summarize_trials([payload])
    assert summary["prevalidation_successes"] == 1
    assert summary["strict_full_pipeline_successes"] == 0
    assert summary["planning_successes"] == 0
    assert summary["downstream_failures"] == 1
    assert summary["hard_failures"] == 0


def test_unbounded_clearance_sentinel_is_reported_as_unavailable(tmp_path):
    payload = success_payload(planning_pipeline="stomp")
    payload["selected_grasp_candidate_metrics"][
        "minimum_obstacle_clearance_m"
    ] = sys.float_info.max
    row = MODULE.trial_row(payload)
    assert row["selected_minimum_obstacle_clearance_m"] is None

    summary = MODULE.write_result_artifacts(tmp_path, [payload])
    planner = summary["by_planner"][0]
    assert planner["selected_minimum_obstacle_clearance_m"]["count"] == 0
    assert planner["selected_minimum_obstacle_clearance_m"]["mean"] is None
    assert "N/A" in (tmp_path / "planning_summary.md").read_text()
    assert "N/A" in (tmp_path / "planning_summary.svg").read_text()


def test_summary_groups_seeded_jitter_by_base_scenario_family():
    payloads = []
    for trial, state in ((1, "SUCCESS"), (2, "FAILED")):
        payload = success_payload(trial=trial)
        payload["scenario_name"] = f"center_tall_barrier_jitter_{trial:03d}"
        payload["final_state"] = state
        payload["failure_reason"] = None if state == "SUCCESS" else "blocked"
        payloads.append(payload)
    summary = MODULE.summarize_trials(payloads)
    assert summary["by_scenario_family"] == [
        {
            "scenario_family": "center_tall_barrier",
            "planning_pipeline_id": "ompl",
            "planner_id": "RRTConnectkConfigDefault",
            "trials": 2,
            "successes": 1,
            "failures": 1,
            "strict_feasible": 1,
            "strict_prevalidation_successes": 1,
            "validated_recovery_successes": 0,
            "strict_downstream_failures": 0,
            "recovery_downstream_failures": 0,
            "downstream_failures": 0,
            "bounded_recovery_required": 0,
            "hard_failures": 1,
            "success_rate": 0.5,
            "success_rate_ci": MODULE.wilson_interval(1, 2),
            "strict_success_rate": 0.5,
            "strict_success_rate_ci": MODULE.wilson_interval(1, 2),
        }
    ]


def test_summary_separates_planners_and_retains_failures():
    payloads = [
        success_payload("RRTConnectkConfigDefault", 1),
        success_payload("PRMkConfigDefault", 2),
        {
            "trial": 3,
            "scenario_index": 3,
            "scenario_name": "scene_3",
            "target_x": 0.5,
            "target_y": 0.0,
            "planner_id_requested": "PRMkConfigDefault",
            "final_state": "FAILED",
            "failure_reason": "no reachable candidate",
            "elapsed_s": 5.0,
            "grasp_candidate_prevalidation_results": [],
        },
    ]
    summary = MODULE.summarize_trials(payloads)
    assert summary["trials"] == 3
    assert summary["prevalidation_successes"] == 2
    assert summary["physical_execution_verified"] is False
    prm = next(
        row for row in summary["by_planner"] if row["planner_id"] == "PRMkConfigDefault"
    )
    assert prm["success_rate"] == 0.5
    assert prm["planning_pipeline_id"] == "ompl"
    assert prm["failure_reasons"] == {"no reachable candidate": 1}


def test_summary_separates_identical_planner_ids_across_pipelines():
    payloads = [
        success_payload("shared", 1, "ompl"),
        success_payload("shared", 2, "stomp"),
    ]
    summary = MODULE.summarize_trials(payloads)
    assert {
        (row["planning_pipeline_id"], row["planner_id"])
        for row in summary["by_planner"]
    } == {("ompl", "shared"), ("stomp", "shared")}


def test_report_writer_creates_machine_and_human_readable_artifacts(tmp_path):
    payloads = [success_payload()]
    summary = MODULE.write_result_artifacts(tmp_path, payloads)
    assert summary["prevalidation_successes"] == 1
    assert (tmp_path / "results.jsonl").is_file()
    assert (tmp_path / "grasp_ablation.csv").is_file()
    assert (tmp_path / "grasp_ablation.md").is_file()
    assert (tmp_path / "grasp_ablation.svg").is_file()
    assert "physical_execution_verified" in (tmp_path / "planning_trials.csv").read_text()
    markdown = (tmp_path / "planning_summary.md").read_text()
    assert "Planning-Only" in markdown
    assert "Physical execution verified: no" in markdown
    assert "Validated bounded recoveries: 0" in markdown
    assert "Downstream planning failures: 0" in markdown
    assert "Max step" in markdown
    assert "<svg" in (tmp_path / "planning_summary.svg").read_text()
    saved = json.loads((tmp_path / "summary.json").read_text())
    assert saved["physical_execution_verified"] is False


def test_parser_exposes_planner_suite():
    parsed = MODULE.build_parser().parse_args(
        ["--planner-suite", "--trials", "2", "--resume"]
    )
    assert parsed.planner_suite is True
    assert parsed.planning_pipeline_id == "ompl"
    assert parsed.trials == 2
    assert parsed.resume is True


def test_parser_exposes_cross_family_suite():
    parsed = MODULE.build_parser().parse_args(
        ["--planning-family-suite", "--trials", "2"]
    )
    assert parsed.planning_family_suite is True
    assert parsed.planner_suite is False
    assert parsed.planner_id is None


def test_parser_exposes_rotated_equivalent_approach_ablation():
    parsed = MODULE.build_parser().parse_args(["--rotate-equivalent-approach"])
    assert parsed.rotate_equivalent_approach is True
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[0],
        "ompl",
        MODULE.PLANNER_SUITE[0],
        Path("world.sdf"),
        True,
        parsed.rotate_equivalent_approach,
    )
    assert "rotate_equivalent_grasp_approach:=true" in command


def test_parser_exposes_bounded_grasp_pitch_ablation():
    parsed = MODULE.build_parser().parse_args(["--grasp-pitch-offset-deg", "-20"])
    assert parsed.grasp_pitch_offset_deg == -20.0
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[1],
        "ompl",
        MODULE.PLANNER_SUITE[0],
        Path("world.sdf"),
        True,
        False,
        parsed.grasp_pitch_offset_deg,
    )
    assert "grasp_pitch_offset_deg:=-20.000000" in command
    assert "enable_place_endpoint_precheck:=true" in command
    assert "enable_loaded_path_precheck:=true" in command


def test_grasp_tcp_height_is_optional_explicit_and_recorded_in_config():
    parsed = MODULE.build_parser().parse_args(["--grasp-height-offset", ".115"])
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[1], "ompl", MODULE.PLANNER_SUITE[0],
        Path("world.sdf"), True, grasp_height_offset=parsed.grasp_height_offset)
    assert "grasp_height_offset:=0.115000" in command
    assert MODULE.build_parser().parse_args([]).grasp_height_offset is None
    assert not any(arg.startswith("grasp_height_offset:=") for arg in
                   MODULE.build_launch_command(
                       MODULE.CHALLENGE_SCENARIOS[1], "ompl", MODULE.PLANNER_SUITE[0],
                       Path("world.sdf"), True))
    assert MODULE.experiment_config(parsed, {"sha256": "source"})["arguments"]["grasp_height_offset"] == .115


@pytest.mark.parametrize("height", [0.0, -.1, float("nan"), float("inf")])
def test_invalid_grasp_height_never_builds_a_launch_command(height):
    with pytest.raises(ValueError, match="finite and positive"):
        MODULE.build_launch_command(
            MODULE.CHALLENGE_SCENARIOS[1], "ompl", MODULE.PLANNER_SUITE[0],
            Path("world.sdf"), True, grasp_height_offset=height)


def test_clearance_gate_is_forwarded_and_bound_to_resume_config():
    parsed = MODULE.build_parser().parse_args(["--min-obstacle-clearance-m", ".005"])
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[1], "ompl", MODULE.PLANNER_SUITE[0],
        Path("world.sdf"), True, min_obstacle_clearance_m=parsed.min_obstacle_clearance_m)
    effective = dict(arg.split(":=", 1) for arg in command if ":=" in arg)
    assert float(effective["grasp_candidate_min_obstacle_clearance_m"]) == .005
    assert MODULE.experiment_config(parsed, {"sha256": "source"})["arguments"][
        "min_obstacle_clearance_m"] == .005
    assert MODULE.build_parser().parse_args([]).min_obstacle_clearance_m == 0.


@pytest.mark.parametrize("margin", [-.001, float("nan"), float("inf")])
def test_invalid_clearance_gate_never_builds_launch(margin):
    with pytest.raises(ValueError, match="finite and nonnegative"):
        MODULE.build_launch_command(
            MODULE.CHALLENGE_SCENARIOS[1], "ompl", MODULE.PLANNER_SUITE[0],
            Path("world.sdf"), True, min_obstacle_clearance_m=margin)


def test_virtual_gripper_command_is_explicit_and_requires_full_plan_mode():
    scenario = MODULE.CHALLENGE_SCENARIOS[0]
    command = MODULE.build_launch_command(
        scenario, "ompl", "RRTConnectkConfigDefault", Path("world.sdf"), True,
        full_pipeline_plan_only=True, validate_virtual_gripper=True,
        initial_finger_position=0.024, gripper_open_position=0.035,
        scene_profile="gazebo_world",
    )
    assert "validate_plan_only_gripper:=true" in command
    assert "plan_only_initial_finger_position:=0.024" in command
    assert "gripper_open_position:=0.035" in command
    assert "scene_profile:=gazebo_world" in command
    assert "execute_trajectories:=false" in command
    with pytest.raises(ValueError, match="full-pipeline"):
        MODULE.build_launch_command(
            scenario, "ompl", "RRTConnectkConfigDefault", Path("world.sdf"), True,
            validate_virtual_gripper=True,
        )


def test_full_pipeline_plan_only_command_disables_all_execution():
    parsed = MODULE.build_parser().parse_args(["--full-pipeline-plan-only"])
    assert parsed.full_pipeline_plan_only is True
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[1],
        "ompl",
        MODULE.PLANNER_SUITE[0],
        Path("world.sdf"),
        True,
        False,
        0.0,
        parsed.full_pipeline_plan_only,
    )
    assert "stop_after_grasp_candidate_prevalidation:=false" in command
    assert "execute_trajectories:=false" in command
    assert "visualize_only_execution:=true" in command
    assert "execute_gripper:=false" in command
    assert "use_fixed_home_start:=true" in command
    assert "enable_tactile_grasp_supervision:=false" in command
    assert "enable_physical_grasp_verification:=false" in command
    assert "diagnose_direct_path:=true" in command
    assert "require_direct_path_blocked:=false" in command
    assert "use_ompl_for_place:=true" in command
    assert "use_cartesian_pre_place_transfer:=false" in command
    assert "diagnose_rejected_descent:=true" in command
    assert "grasp_candidate_prevalidation_samples_per_yaw:=3" in command
    assert "pre_place_candidate_attempts:=8" in command
    assert "direct_place_candidate_attempts:=8" in command
    assert "place_x:=0.50" in command
    assert "place_y:=0.30" in command


def test_forced_grasp_yaw_is_explicit_in_launch_command():
    parsed = MODULE.build_parser().parse_args(
        ["--full-pipeline-plan-only", "--force-grasp-yaw-deg", "-90"]
    )
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[0],
        "ompl",
        MODULE.PLANNER_SUITE[0],
        Path("world.sdf"),
        True,
        False,
        0.0,
        parsed.full_pipeline_plan_only,
        parsed.force_grasp_yaw_deg,
    )
    assert parsed.force_grasp_yaw_deg == -90.0
    assert "force_grasp_yaw_offset:=true" in command
    assert "forced_grasp_yaw_offset_deg:=-90.000000" in command


def test_full_plan_candidate_budgets_are_configurable():
    parsed = MODULE.build_parser().parse_args(
        [
            "--full-pipeline-plan-only",
            "--grasp-samples-per-yaw",
            "4",
            "--pre-place-candidate-attempts",
            "16",
            "--direct-place-candidate-attempts",
            "12",
        ]
    )
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[0],
        "ompl",
        MODULE.PLANNER_SUITE[0],
        Path("world.sdf"),
        True,
        False,
        0.0,
        True,
        None,
        parsed.grasp_samples_per_yaw,
        parsed.pre_place_candidate_attempts,
        parsed.direct_place_candidate_attempts,
    )
    assert "grasp_candidate_prevalidation_samples_per_yaw:=4" in command
    assert "pre_place_candidate_attempts:=16" in command
    assert "direct_place_candidate_attempts:=12" in command


def test_experiment_config_ignores_output_location_and_resume_flag():
    parser = MODULE.build_parser()
    first = parser.parse_args(["--output-dir", "one"])
    second = parser.parse_args(["--output-dir", "two", "--resume"])
    manifest = {"sha256": "source"}
    assert MODULE.experiment_config(first, manifest) == MODULE.experiment_config(
        second,
        manifest,
    )


def test_resume_validation_rejects_matrix_order_mismatch():
    scenario = MODULE.CHALLENGE_SCENARIOS[0]
    cases = MODULE.benchmark_cases(
        [("ompl", MODULE.PLANNER_SUITE[0])],
        [scenario],
    )
    payload = success_payload(planner="PRMkConfigDefault")
    payload.update(scenario_index=1, scenario_name=scenario.name)
    try:
        MODULE.validate_resume_payloads([payload], cases)
    except ValueError as exc:
        assert "mismatch at trial 1" in str(exc)
    else:
        raise AssertionError("expected incompatible resume data to be rejected")


def test_resume_validation_rejects_target_coordinate_mismatch():
    scenario = MODULE.CHALLENGE_SCENARIOS[0]
    cases = MODULE.benchmark_cases(
        [("ompl", MODULE.PLANNER_SUITE[0])],
        [scenario],
    )
    payload = success_payload()
    payload.update(
        scenario_index=1,
        scenario_name=scenario.name,
        target_x=scenario.target_x + 0.001,
        target_y=scenario.target_y,
    )
    try:
        MODULE.validate_resume_payloads([payload], cases)
    except ValueError as exc:
        assert "mismatch at trial 1" in str(exc)
    else:
        raise AssertionError("expected changed target coordinates to be rejected")


def test_planning_family_cases_have_stable_pipeline_planner_order():
    scenario = MODULE.CHALLENGE_SCENARIOS[0]
    cases = MODULE.benchmark_cases(list(MODULE.PLANNING_FAMILY_SUITE), [scenario])
    assert [(pipeline, planner) for pipeline, planner, _, _ in cases] == [
        ("ompl", "RRTConnectkConfigDefault"),
        ("pilz_industrial_motion_planner", "PTP"),
        ("stomp", "STOMP"),
    ]


def test_pilz_launch_command_selects_pipeline_and_ptp(tmp_path):
    command = MODULE.build_launch_command(
        MODULE.CHALLENGE_SCENARIOS[0],
        "pilz_industrial_motion_planner",
        "PTP",
        tmp_path / "world.sdf",
        True,
    )
    assert "planning_pipeline_id:=pilz_industrial_motion_planner" in command
    assert "planner_ids_csv:=PTP" in command
