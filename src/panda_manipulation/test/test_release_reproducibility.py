import csv
import hashlib
import importlib.util
import json
from math import isfinite
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[3]
SETUP = ROOT / "scripts" / "setup_wsl_ros2_jazzy.sh"
SMOKE = ROOT / "scripts" / "check_ros_graph_smoke.py"
RELEASE = ROOT / "scripts" / "run_release_candidate_validation.sh"
V1_RELEASE = ROOT / "scripts" / "run_v1_release_validation.sh"
SAFE_STOP_VIDEO = ROOT / "scripts" / "run_safe_stop_video.sh"
RELEASE_RECORDS = ROOT / "scripts" / "verify_release_records.py"
SPEC = importlib.util.spec_from_file_location("ci_graph_smoke", SMOKE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def test_graph_smoke_requires_complete_success_history():
    report = {"final_state": "SUCCESS", "history": list(MODULE.REQUIRED_STAGES)}
    assert MODULE.valid_task_report(report)
    assert not MODULE.valid_task_report({**report, "history": ["SUCCESS"]})
    assert not MODULE.valid_task_report({**report, "failure_reason": "error"})
    assert not MODULE.valid_task_report({**report, "failures": {"APPROACH": 1}})
    assert not MODULE.valid_task_report({**report, "final_state": "FAILED"})
    assert not MODULE.valid_task_report(None)


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf"])
def test_graph_smoke_rejects_unbounded_timeout(value):
    import sys
    result = subprocess.run(
        [sys.executable, str(SMOKE), "--timeout-s", value],
        capture_output=True, text=True, timeout=5,
    )
    assert result.returncode == 2
    assert "finite and positive" in result.stderr


@pytest.fixture
def setup_environment(tmp_path):
    if os.name != "posix" or not Path("/opt/ros/jazzy/setup.bash").is_file():
        pytest.skip("shell integration tests require the supported ROS2 Jazzy environment")
    checkout = tmp_path / "checkout with spaces"
    (checkout / "scripts").mkdir(parents=True)
    (checkout / "src" / "panda_manipulation").mkdir(parents=True)
    (checkout / "src" / "panda_manipulation" / "package.xml").write_text("<package/>")
    shutil.copy2(SETUP, checkout / "scripts" / SETUP.name)
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    commands = {
        "sudo": 'printf "sudo %s\\n" "$*" >> "$CALL_LOG"\n',
        "lsb_release": 'printf "noble\\n"\n',
        "sleep": 'exit 0\n',
        "colcon": 'printf "colcon %s\\n" "$*" >> "$CALL_LOG"\n',
        "rosdep": (
            'printf "rosdep %s\\n" "$*" >> "$CALL_LOG"\n'
            'if [[ "$1" == "${FAIL_ROSDEP_STEP:-none}" ]]; then exit 9; fi\n'
        ),
    }
    for name, body in commands.items():
        path = bin_dir / name
        path.write_text("#!/usr/bin/env bash\n" + body, encoding="utf-8")
        path.chmod(0o755)
    home = tmp_path / "home"
    home.mkdir()
    (home / ".bashrc").write_text("# untouched\n")
    environment = os.environ.copy()
    environment.pop("REPO_SOURCE_DIR", None)
    environment.update(
        HOME=str(home), PATH=f"{bin_dir}:{environment['PATH']}",
        CALL_LOG=str(tmp_path / "calls.log"), ROS_DISTRO_EXPECTED="jazzy",
        WORKSPACE_DIR=str(tmp_path / "external workspace"),
    )
    return checkout, environment


def run_setup(checkout, environment):
    return subprocess.run(
        ["bash", str(checkout / "scripts" / SETUP.name)],
        cwd=checkout.parent, env=environment, capture_output=True, text=True, timeout=20,
    )


@pytest.mark.parametrize("in_place", [False, True])
def test_setup_resolves_checkout_independently_of_cwd(setup_environment, in_place):
    checkout, environment = setup_environment
    if in_place:
        environment["WORKSPACE_DIR"] = str(checkout)
    result = run_setup(checkout, environment)
    assert result.returncode == 0, result.stderr
    project_link = Path(environment["WORKSPACE_DIR"]) / "src" / "panda_manipulation_project"
    if in_place:
        assert not project_link.exists()
    else:
        assert project_link.resolve() == checkout.resolve()
    assert Path(environment["HOME"], ".bashrc").read_text() == "# untouched\n"
    assert "colcon build" in Path(environment["CALL_LOG"]).read_text()


@pytest.mark.parametrize("step", ["update", "install"])
def test_dependency_failure_never_reaches_build(setup_environment, step):
    checkout, environment = setup_environment
    environment["FAIL_ROSDEP_STEP"] = step
    result = run_setup(checkout, environment)
    assert result.returncode != 0
    assert "Setup complete" not in result.stdout
    calls = Path(environment["CALL_LOG"]).read_text().splitlines()
    assert not any(call.startswith("colcon ") for call in calls)


def test_setup_rejects_an_existing_different_checkout(setup_environment):
    checkout, environment = setup_environment
    link = Path(environment["WORKSPACE_DIR"], "src", "panda_manipulation_project")
    link.parent.mkdir(parents=True)
    other = checkout.parent / "other"
    other.mkdir()
    link.symlink_to(other)
    result = run_setup(checkout, environment)
    assert result.returncode != 0
    assert "not replacing" in result.stderr
    assert link.resolve() == other.resolve()


def test_setup_rejects_recursive_workspace_link(setup_environment):
    checkout, environment = setup_environment
    environment["WORKSPACE_DIR"] = str(checkout / "nested workspace")
    result = run_setup(checkout, environment)
    assert result.returncode != 0
    assert "nested inside" in result.stderr
    assert not Path(environment["WORKSPACE_DIR"], "src", "panda_manipulation_project").exists()


def test_container_and_ci_keep_software_checks_distinct_from_physics():
    dockerfile = (ROOT / "Dockerfile").read_text()
    assert "|| true" not in dockerfile
    assert "COPY . /workspace\n" in dockerfile
    assert "ros-jazzy-gz-ros2-control" in dockerfile
    assert '--skip-keys "ament_python moveit_servo"' in dockerfile
    ignore = (ROOT / ".dockerignore").read_text().splitlines()
    assert {"**/build", "**/install", "**/log", ".git", "artifacts/*"} <= set(ignore)
    assert {
        "!artifacts/README.md",
        "!artifacts/README.zh-CN.md",
        "!artifacts/baselines/",
        "!artifacts/baselines/**",
        "artifacts/baselines/**/*_logs",
        "artifacts/baselines/**/*.log",
        "artifacts/baselines/**/worlds",
    } <= set(ignore)
    workflow = yaml.load((ROOT / ".github/workflows/ros2-ci.yml").read_text(), Loader=yaml.BaseLoader)
    assert set(workflow["on"]) == {"push", "pull_request", "workflow_dispatch"}
    assert workflow["permissions"] == {"contents": "read"}
    steps = workflow["jobs"]["software"]["steps"]
    commands = "\n".join(step.get("run", "") for step in steps)
    assert "docker build" in commands
    assert "SKIP_PHYSICAL=1" in commands
    assert "check_ros_graph_smoke.py" in commands
    container = json.loads((ROOT / ".devcontainer/devcontainer.json").read_text())
    assert "--privileged" not in container["runArgs"]
    assert "${localWorkspaceFolder}" in container["workspaceMount"]


def test_release_validation_uses_reproducible_obstacle_profile_and_unique_output():
    script = RELEASE.read_text(encoding="utf-8")
    assert "release_candidate_${RUN_ID}" in script
    assert "python3 scripts/verify_release_records.py" in script
    assert 'mkdir -p "${OUTPUT_DIR}/rgbd"' in script
    assert '"${OUTPUT_DIR}/obstacle/results.csv"' in script
    for argument in (
        "--challenge-scenario center_tall_barrier",
        "--rgbd-perception",
        "--grasp-height-offset 0.115",
        "--grasp-pitch-offset-deg -20",
        "--loaded-path-precheck",
        "--transfer-diagnostics",
    ):
        assert argument in script
    assert "--csv release_rgbd_physical.csv" not in script
    assert "--csv release_obstacle_physical.csv" not in script


def test_v1_release_runner_enforces_frozen_full_profile_and_all_gates():
    script = V1_RELEASE.read_text(encoding="utf-8")
    assert 'PROFILE="${V1_PROFILE:-full}"' in script
    assert 'FIXED_TRIALS="${FIXED_TRIALS:-10}"' in script
    assert 'RANDOM_TRIALS="${RANDOM_TRIALS:-20}"' in script
    assert "git rev-parse --verify HEAD" in script
    assert "git status --porcelain --untracked-files=normal" in script
    for required in (
        "fixed_rgbd/results.csv",
        "random_rgbd/results.csv",
        "static_obstacles/results.csv",
        "safe_stop/physical_disturbance_safety.json",
        "evaluate_v1_release.py",
    ):
        assert required in script


def test_safe_stop_video_uses_real_wrench_and_pipeline_result():
    script = SAFE_STOP_VIDEO.read_text(encoding="utf-8")
    assert "--physical-disturbance" in script
    assert "--physical-disturbance-force-y-n 16.0" in script
    assert "--physical-disturbance-stop-latency-limit-s 0.2" in script
    assert 'trial_partition="payload_diagnostics_${runner_pid}_1"' in script
    assert '--result-topic "/pick_plan_result"' in script
    assert "all_meet_strictest_stop_latency_limit" in script
    assert "cmd.exe /d /c where ffmpeg" in script
    assert 'wslpath "${windows_ffmpeg}"' in script
    assert "for packages_dir in" in script
    assert "find \"${packages_dir}\" -maxdepth 4" in script
    assert 'POSTER="${OUTPUT_DIR}/safe_stop_poster.png"' in script
    assert 'VIDEO_METADATA="${OUTPUT_DIR}/video_metadata.json"' in script
    assert "hashlib.sha256(video.read_bytes()).hexdigest()" in script


def test_public_safe_stop_video_matches_strict_source_bound_evidence():
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "v1_candidate_20260913"
        / "safe_stop_video"
    )
    video = ROOT / "docs" / "assets" / "demo" / "gazebo_safe_stop.mp4"
    poster = ROOT / "docs" / "assets" / "demo" / "gazebo_safe_stop_poster.png"
    metadata = json.loads((evidence / "video_metadata.json").read_text())
    safety = json.loads(
        (evidence / "physical_disturbance_safety.json").read_text()
    )
    assert video.stat().st_size > 100_000
    assert poster.stat().st_size > 50_000
    assert hashlib.sha256(video.read_bytes()).hexdigest() == metadata["sha256"]
    assert metadata["codec"] == "h264"
    assert safety["total_trials"] == safety["safe_stops"] == 1
    assert safety["disturbances_applied"] == safety["disturbances_cleared"] == 1
    assert safety["all_meet_strictest_stop_latency_limit"] is True
    assert safety["max_stop_latency_s"] <= safety["stop_latency_limit_s"]


def test_root_readmes_embed_lightweight_animated_gazebo_previews():
    preview = 'docs/assets/demo/v1.1.0-showcase-preview.gif'
    assert (ROOT/preview).read_bytes()[:6] in (b'GIF87a', b'GIF89a')
    for name in ('README.md', 'README.zh-CN.md'):
        page = (ROOT/name).read_text(encoding='utf-8')
        assert preview in page and 'v1.1.0-showcase.mp4?raw=1' in page
        assert '140/140' in page and '20/20' in page
        assert '30/30' in page and '6.89 mm' in page and 'v1.2.0' in page
        assert 'flowchart LR' in page and 'PRM' in page and 'RRT*' in page
        assert 'v1.1.0-rc.' not in page and 'recovered_cohort_' not in page
    previews = (
        "gazebo_obstacle_pick_preview.gif",
        "gazebo_safe_stop_preview.gif",
    )
    for name in previews:
        path = ROOT / "docs" / "assets" / "demo" / name
        data = path.read_bytes()
        assert 100_000 < len(data) < 5_000_000
        assert data[:6] in (b"GIF87a", b"GIF89a")

    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        text = readme.read_text(encoding="utf-8")
        for name in previews:
            assert f"assets/demo/{name}" in text
        assert "_preview.webp" not in text
        assert (
            '<a href="assets/demo/gazebo_obstacle_pick.mp4"'
            not in text
        )
        assert (
            '<a href="assets/demo/gazebo_safe_stop.mp4"'
            not in text
        )
        assert (
            'href="assets/demo/gazebo_obstacle_pick.mp4?raw=1"'
            in text
        )
        assert (
            'href="assets/demo/gazebo_safe_stop.mp4?raw=1"'
            in text
        )
        assert "raw.githubusercontent.com" not in text


def test_public_docs_have_language_switches_and_pairs():
    pairs = (
        (ROOT / 'docs/shared_hand_goals.md', ROOT / 'docs/shared_hand_goals.zh-CN.md'),
        (ROOT / 'docs/shared_grasp_candidates.md', ROOT / 'docs/shared_grasp_candidates.zh-CN.md'),
        (ROOT / 'docs/adaptive_conditioning_cost.md', ROOT / 'docs/adaptive_conditioning_cost.zh-CN.md'),
        (ROOT / 'docs/conditioning_reference_audit.md', ROOT / 'docs/conditioning_reference_audit.zh-CN.md'),
        (ROOT / 'artifacts/baselines/m2_conditioning_reference_v1_20261003/README.md',
         ROOT / 'artifacts/baselines/m2_conditioning_reference_v1_20261003/README.zh-CN.md'),
        (ROOT / 'artifacts/baselines/m2_conditioning_barrier_range_v1_20261003/README.md',
         ROOT / 'artifacts/baselines/m2_conditioning_barrier_range_v1_20261003/README.zh-CN.md'),
        (ROOT / 'docs/protocols/conditioning_barrier_range_v1.md',
         ROOT / 'docs/protocols/conditioning_barrier_range_v1.zh-CN.md'),
        (ROOT / 'docs/releases/v1.1.0-rc.14.md', ROOT / 'docs/releases/v1.1.0-rc.14.zh-CN.md'),
        (ROOT / 'artifacts/baselines/m2_conditioning_single_copy_v1_20261003/README.md',
         ROOT / 'artifacts/baselines/m2_conditioning_single_copy_v1_20261003/README.zh-CN.md'),
        (ROOT / 'docs/protocols/conditioning_single_copy_v1.md',
         ROOT / 'docs/protocols/conditioning_single_copy_v1.zh-CN.md'),
        (ROOT / "README.md", ROOT / "README.zh-CN.md"),
        (ROOT / "docs" / "README.md", ROOT / "docs" / "README.zh-CN.md"),
        (ROOT / "artifacts" / "README.md", ROOT / "artifacts" / "README.zh-CN.md"),
        (ROOT / "docs" / "architecture.md", ROOT / "docs" / "architecture.zh-CN.md"),
        (ROOT / "docs" / "reproduction.md", ROOT / "docs" / "reproduction.zh-CN.md"),
        (ROOT / "docs" / "demo_script.md", ROOT / "docs" / "demo_script.zh-CN.md"),
        (
            ROOT / "docs" / "github_release_readiness.md",
            ROOT / "docs" / "github_release_readiness.zh-CN.md",
        ),
        (ROOT / "docs" / "roadmap.md", ROOT / "docs" / "roadmap.zh-CN.md"),
        (
            ROOT / "docs" / "assets" / "demo" / "README.md",
            ROOT / "docs" / "assets" / "demo" / "README.zh-CN.md",
        ),
        (
            ROOT / "artifacts" / "baselines" / "v1.0.0" / "README.md",
            ROOT / "artifacts" / "baselines" / "v1.0.0" / "README.zh-CN.md",
        ),
        (
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_grasp_candidate_planning_20260922"
            / "README.md",
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_grasp_candidate_planning_20260922"
            / "README.zh-CN.md",
        ),
        (
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_planning_families_20260922"
            / "README.md",
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_planning_families_20260922"
            / "README.zh-CN.md",
        ),
        (
            ROOT / "docs" / "adr" / "0003-multi-pipeline-planning-benchmark.md",
            ROOT
            / "docs"
            / "adr"
            / "0003-multi-pipeline-planning-benchmark.zh-CN.md",
        ),
        (
            ROOT / "docs" / "adr" / "0004-moveit-task-constructor-integration.md",
            ROOT
            / "docs"
            / "adr"
            / "0004-moveit-task-constructor-integration.zh-CN.md",
        ),
        (
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_mtc_plan_smoke_20260923"
            / "README.md",
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_mtc_plan_smoke_20260923"
            / "README.zh-CN.md",
        ),
        (
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_mtc_multistage_plan_smoke_20260923"
            / "README.md",
            ROOT
            / "artifacts"
            / "baselines"
            / "m2_mtc_multistage_plan_smoke_20260923"
            / "README.zh-CN.md",
        ),
        (
            ROOT / "artifacts" / "baselines"
            / "m2_mtc_collision_scene_smoke_20260927" / "README.md",
            ROOT / "artifacts" / "baselines"
            / "m2_mtc_collision_scene_smoke_20260927" / "README.zh-CN.md",
        ),
        (
            ROOT / "artifacts" / "baselines"
            / "m2_mtc_manipulation_plan_smoke_20260927" / "README.md",
            ROOT / "artifacts" / "baselines"
            / "m2_mtc_manipulation_plan_smoke_20260927" / "README.zh-CN.md",
        ),
        (
            ROOT / "artifacts" / "baselines"
            / "m2_mtc_gazebo_geometry_20260927" / "README.md",
            ROOT / "artifacts" / "baselines"
            / "m2_mtc_gazebo_geometry_20260927" / "README.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.3.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.3.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.4.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.4.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.5.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.5.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.6.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.6.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.7.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.7.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.8.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.8.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.9.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.9.zh-CN.md",
        ),
        (
            ROOT / "artifacts/baselines/m2_plane_clearance_20260927/README.md",
            ROOT / "artifacts/baselines/m2_plane_clearance_20260927/README.zh-CN.md",
        ),
        (
            ROOT / "docs" / "virtual_joint_state.md",
            ROOT / "docs" / "virtual_joint_state.zh-CN.md",
        ),
        (
            ROOT / "artifacts/baselines/m2_virtual_joint_state_20260927/README.md",
            ROOT / "artifacts/baselines/m2_virtual_joint_state_20260927/README.zh-CN.md",
        ),
        (
            ROOT / "docs" / "shared_collision_scene.md",
            ROOT / "docs" / "shared_collision_scene.zh-CN.md",
        ),
        (
            ROOT / "artifacts" / "baselines" / "m2_shared_collision_scene_20260927" / "README.md",
            ROOT / "artifacts" / "baselines" / "m2_shared_collision_scene_20260927" / "README.zh-CN.md",
        ),
        (
            ROOT / "artifacts/baselines/m2_conditioning_cache_ablation_v1_20261002/README.md",
            ROOT / "artifacts/baselines/m2_conditioning_cache_ablation_v1_20261002/README.zh-CN.md",
        ),
        (ROOT / "CHANGELOG.md", ROOT / "CHANGELOG.zh-CN.md"),
        (
            ROOT / "docs" / "releases" / "README.md",
            ROOT / "docs" / "releases" / "README.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.0.0.md",
            ROOT / "docs" / "releases" / "v1.0.0.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.1.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.1.zh-CN.md",
        ),
        (
            ROOT / "docs" / "releases" / "v1.1.0-rc.2.md",
            ROOT / "docs" / "releases" / "v1.1.0-rc.2.zh-CN.md",
        ),
    )
    for english, chinese in pairs:
        assert english.is_file(), f"missing English document: {english.relative_to(ROOT)}"
        assert chinese.is_file(), f"missing Chinese document: {chinese.relative_to(ROOT)}"
        for document in (english, chinese):
            text = document.read_text(encoding="utf-8")
            assert "English" in text, f"missing English switch in {document.relative_to(ROOT)}"
            assert "简体中文" in text, f"missing Chinese switch in {document.relative_to(ROOT)}"
            assert f"]({english.name})" in text
            assert f"]({chinese.name})" in text


def test_public_m2_planning_artifact_is_source_bound_and_never_physical():
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "m2_grasp_candidate_planning_20260922"
    )
    required = {
        "README.md",
        "README.zh-CN.md",
        "planning_trials.csv",
        "planning_summary.md",
        "planning_summary.svg",
        "summary.json",
        "grasp_ablation.csv",
        "grasp_ablation.md",
        "grasp_ablation.svg",
        "source_manifest.json",
        "experiment_config.json",
    }
    assert required <= {path.name for path in evidence.iterdir()}

    summary = json.loads((evidence / "summary.json").read_text())
    manifest = json.loads((evidence / "source_manifest.json").read_text())
    config = json.loads((evidence / "experiment_config.json").read_text())
    assert summary["physical_execution_verified"] is False
    assert summary["trials"] == 9
    assert summary["prevalidation_successes"] == 6
    assert config["source_sha256"] == manifest["sha256"]
    assert {item["planner_id"] for item in summary["by_planner"]} == {
        "RRTConnectkConfigDefault",
        "PRMkConfigDefault",
        "RRTstarkConfigDefault",
    }

    import csv
    with (evidence / "planning_trials.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 9
    assert sum(row["final_state"] == "SUCCESS" for row in rows) == 6
    assert all(row["physical_execution_verified"].lower() == "false" for row in rows)
    assert sum("bounded recovery" in row["failure_reason"] for row in rows) == 3

    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        text = readme.read_text(encoding="utf-8")
        assert "m2_grasp_candidate_planning_20260922" in text


def test_public_m2_planning_family_artifact_retains_successes_and_failures():
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "m2_planning_families_20260922"
    )
    required = {
        "experiment_config.json",
        "planning_summary.md",
        "planning_summary.svg",
        "planning_trials.csv",
        "results.jsonl",
        "source_manifest.json",
        "summary.json",
    }
    matrices = {"baseline": 3, "center_barrier": 1}
    source_hashes = set()
    import csv

    for name, expected_successes in matrices.items():
        matrix = evidence / name
        assert required <= {path.name for path in matrix.iterdir()}
        summary = json.loads((matrix / "summary.json").read_text())
        manifest = json.loads((matrix / "source_manifest.json").read_text())
        config = json.loads((matrix / "experiment_config.json").read_text())
        source_hashes.add(manifest["sha256"])
        assert config["source_sha256"] == manifest["sha256"]
        assert summary["physical_execution_verified"] is False
        assert summary["trials"] == 3
        assert summary["prevalidation_successes"] == expected_successes
        assert {
            (item["planning_pipeline_id"], item["planner_id"])
            for item in summary["by_planner"]
        } == {
            ("ompl", "RRTConnectkConfigDefault"),
            ("pilz_industrial_motion_planner", "PTP"),
            ("stomp", "STOMP"),
        }
        with (matrix / "planning_trials.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == 3
        assert all(
            row["physical_execution_verified"].lower() == "false" for row in rows
        )

    assert len(source_hashes) == 1
    center_payloads = [
        json.loads(line)
        for line in (evidence / "center_barrier" / "results.jsonl")
        .read_text()
        .splitlines()
        if line.strip()
    ]
    pilz = next(
        payload
        for payload in center_payloads
        if payload["planning_pipeline_id_requested"]
        == "pilz_industrial_motion_planner"
    )
    assert pilz["final_state"] == "FAILED"
    assert all(
        float(candidate["minimum_scene_clearance_m"]) < 0.0
        for candidate in pilz["grasp_candidate_prevalidation_results"]
    )

    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        assert "m2_planning_families_20260922" in readme.read_text(encoding="utf-8")


def test_public_m2_90_trial_artifact_is_complete_and_honest():
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "m2_planning_families_90_20260922"
    )
    required = {
        "README.md",
        "README.zh-CN.md",
        "experiment_config.json",
        "planning_summary.md",
        "planning_summary.svg",
        "planning_trials.csv",
        "report_provenance.json",
        "results.jsonl",
        "source_manifest.json",
        "summary.json",
    }
    assert required <= {path.name for path in evidence.iterdir()}

    summary = json.loads((evidence / "summary.json").read_text())
    assert summary["trials"] == 90
    assert summary["prevalidation_successes"] == 37
    assert summary["bounded_recovery_required"] == 46
    assert summary["hard_failures"] == 7
    assert summary["schema_version"] == 2
    assert summary["physical_execution_verified"] is False
    assert {
        (item["planning_pipeline_id"], item["planner_id"]): item["successes"]
        for item in summary["by_planner"]
    } == {
        ("ompl", "RRTConnectkConfigDefault"): 16,
        ("pilz_industrial_motion_planner", "PTP"): 10,
        ("stomp", "STOMP"): 11,
    }
    scenario_results = {
        (item["scenario_family"], item["planning_pipeline_id"]): item["successes"]
        for item in summary["by_scenario_family"]
    }
    assert all(
        scenario_results[("negative_y_barrier", pipeline)] == 10
        for pipeline in ("ompl", "pilz_industrial_motion_planner", "stomp")
    )
    assert all(
        scenario_results[("positive_y_barrier", pipeline)] == 0
        for pipeline in ("ompl", "pilz_industrial_motion_planner", "stomp")
    )

    provenance = json.loads((evidence / "report_provenance.json").read_text())
    results = (evidence / "results.jsonl").read_bytes()
    assert hashlib.sha256(results).hexdigest() == provenance["results_jsonl_sha256"]
    assert provenance["trial_outcomes_modified"] is False
    assert provenance["physical_execution_verified"] is False
    assert provenance["runtime_source_sha256"] == json.loads(
        (evidence / "source_manifest.json").read_text()
    )["sha256"]

    markdown = (evidence / "planning_summary.md").read_text()
    assert "163426648623846" not in markdown
    assert "## By Scenario Family" in markdown
    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        assert "m2_planning_families_90_20260922" in readme.read_text(
            encoding="utf-8"
        )


def test_public_m2_obstacle_full_pipeline_artifact_is_source_bound_and_plan_only(
):
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "m2_obstacle_full_pipeline_plan_only_20260923"
    )
    required = {
        "README.md",
        "README.zh-CN.md",
        "experiment_config.json",
        "planning_summary.md",
        "planning_summary.svg",
        "planning_trials.csv",
        "report_provenance.json",
        "results.jsonl",
        "source_manifest.json",
        "summary.json",
    }
    assert required <= {path.name for path in evidence.iterdir()}

    summary = json.loads((evidence / "summary.json").read_text())
    config = json.loads((evidence / "experiment_config.json").read_text())
    manifest = json.loads((evidence / "source_manifest.json").read_text())
    provenance = json.loads((evidence / "report_provenance.json").read_text())
    assert summary["schema_version"] == 4
    assert summary["trials"] == 3
    assert summary["prevalidation_successes"] == 3
    assert summary["strict_full_pipeline_successes"] == 3
    assert summary["downstream_failures"] == 0
    assert summary["physical_execution_verified"] is False
    assert config["arguments"]["full_pipeline_plan_only"] is True
    assert config["source_sha256"] == manifest["sha256"]

    results = (evidence / "results.jsonl").read_bytes()
    assert (
        hashlib.sha256(results).hexdigest()
        == provenance["results_jsonl_sha256"]
    )
    assert provenance["runtime_source_sha256"] == manifest["sha256"]
    assert provenance["trial_outcomes_modified"] is False
    assert provenance["physical_execution_verified"] is False

    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        assert "m2_obstacle_full_pipeline_plan_only_20260923" in readme.read_text(
            encoding="utf-8"
        )


def test_public_m2_three_scenario_full_pipeline_artifact_retains_failure():
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "m2_obstacle_full_pipeline_three_scenario_20260923"
    )
    required = {
        "README.md",
        "README.zh-CN.md",
        "experiment_config.json",
        "planning_summary.md",
        "planning_summary.svg",
        "planning_trials.csv",
        "report_provenance.json",
        "results.jsonl",
        "source_manifest.json",
        "summary.json",
    }
    assert required <= {path.name for path in evidence.iterdir()}

    summary = json.loads((evidence / "summary.json").read_text())
    manifest = json.loads((evidence / "source_manifest.json").read_text())
    provenance = json.loads((evidence / "report_provenance.json").read_text())
    assert summary["trials"] == 3
    assert summary["strict_full_pipeline_successes"] == 2
    assert summary["recovery_downstream_failures"] == 1
    assert summary["hard_failures"] == 0
    assert summary["physical_execution_verified"] is False
    outcomes = {
        item["scenario_family"]: item["successes"]
        for item in summary["by_scenario_family"]
    }
    assert outcomes == {
        "center_tall_barrier": 1,
        "negative_y_barrier": 1,
        "positive_y_barrier": 0,
    }

    results = (evidence / "results.jsonl").read_bytes()
    assert (
        hashlib.sha256(results).hexdigest()
        == provenance["results_jsonl_sha256"]
    )
    assert provenance["runtime_source_sha256"] == manifest["sha256"]
    assert provenance["trial_outcomes_modified"] is False
    assert provenance["physical_execution_verified"] is False

    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        assert (
            "m2_obstacle_full_pipeline_three_scenario_20260923"
            in readme.read_text(encoding="utf-8")
        )


def test_public_m2_mtc_smoke_is_source_bound_and_planning_only():
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "m2_mtc_plan_smoke_20260923"
    )
    required = {
        "README.md",
        "README.zh-CN.md",
        "experiment_config.json",
        "result.json",
        "run.events.txt",
        "source_manifest.json",
    }
    assert required == {path.name for path in evidence.iterdir()}

    result = json.loads((evidence / "result.json").read_text())
    config = json.loads((evidence / "experiment_config.json").read_text())
    manifest = json.loads((evidence / "source_manifest.json").read_text())
    assert config["source_sha256"] == manifest["sha256"]
    assert result["final_state"] == "SUCCESS"
    assert result["planning_framework"] == "moveit_task_constructor"
    assert result["start_state_source"] == "fixed_joint_positions"
    assert result["solution_count"] >= 1
    assert result["execution_performed"] is False
    assert result["physical_execution_verified"] is False
    assert config["runtime_package_versions"] == {
        "moveit_core": "2.12.4",
        "moveit_resources_panda_moveit_config": "3.1.0",
        "moveit_task_constructor_core": "0.1.8",
    }
    assert set(manifest["files"]) == {
        "scripts/run_mtc_plan_smoke.py",
        "src/panda_manipulation/launch/mtc_plan_smoke.launch.py",
        "src/panda_manipulation/package.xml",
        "src/panda_manipulation_cpp/CMakeLists.txt",
        "src/panda_manipulation_cpp/package.xml",
        "src/panda_manipulation_cpp/src/mtc_plan_smoke.cpp",
    }
    log = (evidence / "run.events.txt").read_text()
    for machine_path in ("/home/", "/mnt/c/Users", "C:\\Users"):
        assert machine_path not in log
    assert "geometric::RRTConnect" in log

    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        assert "m2_mtc_plan_smoke_20260923" in readme.read_text(encoding="utf-8")


def test_public_m2_mtc_multistage_smoke_retains_complete_serial_task():
    evidence = (
        ROOT
        / "artifacts"
        / "baselines"
        / "m2_mtc_multistage_plan_smoke_20260923"
    )
    required = {
        "README.md",
        "README.zh-CN.md",
        "experiment_config.json",
        "result.json",
        "run.events.txt",
        "source_manifest.json",
    }
    assert required == {path.name for path in evidence.iterdir()}

    result = json.loads((evidence / "result.json").read_text())
    config = json.loads((evidence / "experiment_config.json").read_text())
    manifest = json.loads((evidence / "source_manifest.json").read_text())
    assert config["source_sha256"] == manifest["sha256"]
    assert config["task_profile"] == "multistage"
    assert result["final_state"] == "SUCCESS"
    assert result["task_profile"] == "multistage"
    assert result["motion_stage_count"] == 3
    assert result["stage_names"] == [
        "move to pre-grasp",
        "transfer above place",
        "return home",
    ]
    assert result["solution_count"] >= 1
    assert result["execution_performed"] is False
    assert result["physical_execution_verified"] is False
    log = (evidence / "run.events.txt").read_text()
    assert log.count("geometric::RRTConnect") == 3
    for machine_path in ("/home/", "/mnt/c/Users", "C:\\Users"):
        assert machine_path not in log

    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        assert "m2_mtc_multistage_plan_smoke_20260923" in readme.read_text(
            encoding="utf-8"
        )


def test_public_m2_mtc_collision_smoke_retains_audits_and_source_binding():
    evidence = (
        ROOT / "artifacts" / "baselines"
        / "m2_mtc_collision_scene_smoke_20260927"
    )
    runs = {"single_goal", "no_scene", "barrier_01", "barrier_02", "barrier_03"}
    assert {path.name for path in evidence.iterdir()} == runs | {
        "README.md", "README.zh-CN.md"
    }
    common_manifest = None
    for name in sorted(runs):
        run = evidence / name
        assert {path.name for path in run.iterdir()} == {
            "result.json", "experiment_config.json", "source_manifest.json",
            "run.events.txt",
        }
        result = json.loads((run / "result.json").read_text())
        config = json.loads((run / "experiment_config.json").read_text())
        manifest = json.loads((run / "source_manifest.json").read_text())
        combined = hashlib.sha256()
        for relative, digest in sorted(manifest["files"].items()):
            assert len(digest) == 64
            combined.update(relative.encode("utf-8") + b"\0")
            combined.update(digest.encode("ascii") + b"\n")
        assert combined.hexdigest() == manifest["sha256"]
        assert config["source_sha256"] == manifest["sha256"]
        if common_manifest is None:
            common_manifest = manifest
        assert manifest == common_manifest
        assert result["final_state"] == "SUCCESS"
        assert result["planning_framework"] == "moveit_task_constructor"
        assert result["execution_performed"] is False
        assert result["physical_execution_verified"] is False
        assert result["trajectory_validation_passed"] is True
        stage_count = 1 if name == "single_goal" else 3
        assert result["motion_stage_count"] == stage_count
        assert result["validated_motion_stage_count"] == stage_count
        assert result["validated_sample_count"] >= result["validated_waypoint_count"]
        assert result["validated_waypoint_count"] >= 2 * stage_count
        assert 0 < result["validation_max_joint_step_rad"] <= 0.01
        assert 0 <= result["maximum_stage_gap_rad"] <= 0.001
        assert config["task_profile"] == result["task_profile"]
        assert config["scene_profile"] == result["scene_profile"]
        if name.startswith("barrier_"):
            assert result["scene_profile"] == "barrier"
            assert result["scene_object_count"] == 2
            assert result["direct_transition_collisions"] == [False, True, False]
            assert result["blocked_direct_transition_count"] == 1
            assert result["barrier_endpoint_clearance_m"] >= 0.01
            assert result["minimum_clearance_m"] > 0
            assert result["stage_names"] == [
                "move to pre-grasp", "transfer above place", "return home",
            ]
        else:
            assert result["scene_profile"] == "none"
            assert result["scene_object_count"] == 0
            assert result["minimum_clearance_m"] is None
        log = (run / "run.events.txt").read_text()
        assert "geometric::RRTConnect" in log
        for machine_path in ("/home/", "/mnt/c/Users", "C:\\Users"):
            assert machine_path not in log
    for readme in (ROOT / "docs/experiments.md", ROOT / "docs/experiments.zh-CN.md"):
        assert evidence.name in readme.read_text(encoding="utf-8")


def test_release_records_are_machine_verifiable_without_git_tags():
    latest = subprocess.run(
        [sys.executable, str(ROOT / "scripts/verify_v120.py")], cwd=ROOT,
        capture_output=True, text=True, timeout=10,
    )
    assert latest.returncode == 0, latest.stderr
    assert json.loads(latest.stdout)["crossings"] == 30
    result = subprocess.run(
        [sys.executable, str(RELEASE_RECORDS)],
        cwd=ROOT,
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report == {
        "current_version": (ROOT / "VERSION").read_text().strip(),
        "final_state": "SUCCESS",
        "release_records": len(list((ROOT / "docs/releases/manifests").glob("v*.json"))),
        "tags_verified": False,
    }


def test_shared_scene_evidence_matches_geometry_and_collision_models(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "src/panda_manipulation"))
    from panda_manipulation.planning_world import scene_geometry_matches

    base = ROOT / "artifacts/baselines/m2_shared_collision_scene_20260927"
    summary = json.loads((base / "cohort_summary.json").read_text())
    assert summary["controlled_framework_comparison_completed"] is False
    assert summary["mtc_physical_execution_verified"] is False
    samples = 0
    for family in ("center", "positive", "negative"):
        mtc_dir = base / f"mtc_{family}"
        result = json.loads((base / f"readback_{family}/result.json").read_text())
        mtc = json.loads((mtc_dir / "result.json").read_text())
        config = json.loads((mtc_dir / "experiment_config.json").read_text())
        model = json.loads((mtc_dir / "model_inputs.json").read_text())
        assert result["final_state"] == mtc["final_state"] == "SUCCESS"
        assert mtc["execution_performed"] is False
        assert result["physical_execution_verified"] is False
        assert mtc["trajectory_validation_passed"] is True
        assert mtc["geometry_validation_passed"] is True
        assert mtc["validated_motion_stage_count"] == 10
        assert mtc["direct_transfer_blocked"] is False
        samples += mtc["validated_sample_count"]
        assert scene_geometry_matches(result["observed_geometry"], result["expected"])
        assert scene_geometry_matches(result["observed_geometry"], mtc["scene_geometry"])
        assert hashlib.sha256((mtc_dir / "world.sdf").read_bytes()).hexdigest() == (
            result["world_sha256"]
        ) == config["world_sha256"]
        probes = result["probes"]
        assert probes["planning_configuration_compared"] is False
        assert probes["reference_collision_model_match"] is True
        for key in ("collision_urdf_sha256", "collision_mesh_files"):
            assert probes["live_collision_model"][key] == model[key]
        assert [(p["distance_m"], p["collision"]) for p in probes["plane_probes"]] == [
            (-0.05, False), (-0.005, True), (0.005, True), (0.05, False),
        ]
        assert result["ownership_probe"] == {
            "attached_body_preserved": True, "task_acm_preserved": True,
            "observation_wall_s": 2.5,
        }
    assert samples == summary["mtc_regression"]["validated_sample_count"]


def test_shared_scene_keeps_physical_regression_and_prior_timeout_separate():
    base = ROOT / "artifacts/baselines/m2_shared_collision_scene_20260927"
    for directory, count, budget, expected in (
        ("physical_180s", 3, 180.0, "SUCCESS"),
        ("diagnostic_timeout_120s", 1, 120.0, "FAILED"),
    ):
        config = json.loads((base / directory / "physical.csv.config.json").read_text())
        assert config["arguments"]["timeout_s"] == budget
        assert config["arguments"]["rgbd_perception"] is True
        with (base / directory / "physical.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == count
        assert all(row["final_state"] == expected for row in rows)
        for row in rows:
            log = (base / directory / "logs" / f"trial_{int(row['trial']):03d}.events.txt").read_text()
            assert "Executing return_home." in log
            for private_path in ("/home/", "/mnt/c/Users", "C:\\Users"):
                assert private_path not in log
    summary = json.loads((base / "cohort_summary.json").read_text())
    assert summary["retained_previous_source_diagnostic"]["not_pooled_with_180s_regression"]
    assert summary["default_python_physical_regression"]["scene_profile"] == "simplified"


def test_virtual_joint_evidence_retains_all_planning_results_and_explicit_hands():
    base = ROOT / "artifacts/baselines/m2_virtual_joint_state_20260927"
    summary = json.loads((base / "cohort_summary.json").read_text())
    assert summary["controlled_framework_comparison_completed"] is False
    assert summary["mtc_physical_execution_verified"] is False
    assert summary["exact_scene_physical_execution_verified"] is False
    assert summary["python_three_scenarios"]["clearance_server_crash_trials"] == 3
    assert summary["python_three_scenarios"]["all_required_services_survived_trials"] == 0
    rows = [json.loads(line) for line in (
        base / "three_scenarios/results.jsonl"
    ).read_text().splitlines()]
    assert [(row["scenario_name"], row["final_state"]) for row in rows] == [
        ("center_tall_barrier", "SUCCESS"),
        ("positive_y_barrier", "FAILED"),
        ("negative_y_barrier", "SUCCESS"),
    ]
    assert "ompl_to_approach_recovery" in rows[1]["failure_reason"]
    assert "180s" in rows[1]["failure_reason"]
    for index in range(1, 4):
        log = (base / f"three_scenarios/logs/trial_{index:03d}.events.txt").read_text(encoding="utf-8")
        assert "[ERROR] [trajectory_clearance_server-10]: process has died" in log
        assert "exit code -11" in log
    assert len(rows) == summary["python_three_scenarios"]["trials"] == 3
    assert sum(row["final_state"] == "SUCCESS" for row in rows) == (
        summary["python_three_scenarios"]["strict_full_pipeline_successes"]
    ) == 2
    home = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
    names = [f"panda_joint{i}" for i in range(1, 8)] + [
        "panda_finger_joint1", "panda_finger_joint2",
    ]
    samples = 0
    for row, directory in zip(rows, (
        "mtc_center", "mtc_positive_y_barrier", "mtc_negative_y_barrier",
    )):
        native = json.loads((base / directory / "result.json").read_text())
        assert native["final_state"] == "SUCCESS"
        assert native["initial_joint_names"] == names
        assert native["initial_joint_positions"] == home + [0.024, 0.024]
        assert native["gripper_open_position_m"] == 0.035
        assert native["validated_motion_stage_count"] == 10
        assert native["trajectory_validation_passed"] is True
        assert native["direct_transfer_blocked"] is False
        assert native["execution_performed"] is False
        assert native["physical_execution_verified"] is False
        samples += native["validated_sample_count"]
        assert row["physical_execution_verified"] is False
        if row["final_state"] != "SUCCESS":
            continue
        checks = row["virtual_gripper_checks"]
        assert [check["step"] for check in checks] == [
            "gripper_open", "gripper_closed", "gripper_release", "gripper_open",
        ]
        assert checks[0]["start_positions"] == native["initial_joint_positions"]
        for check, target in zip(checks, (0.035, 0.022, 0.028, 0.035)):
            assert check["joint_names"] == names
            assert check["success"] is True
            assert check["execution_performed"] is False
            assert check["validated_samples"] == check["requested_samples"] >= 2
            assert 0 < check["max_finger_step_m"] <= 0.001
            assert check["start_positions"][:7] == check["target_positions"][:7]
            assert check["target_positions"][-2:] == [target, target]
        final = row["virtual_final_joint_state"]
        assert final["joint_names"] == names
        assert final["positions"][-2:] == [0.035, 0.035]
        assert max(abs(a - b) for a, b in zip(final["positions"][:7], home)) < 0.01
        assert any(step["step"] == "return_home" and step["success"] for step in row["steps"])
    assert samples == summary["mtc_regressions"]["validated_sample_count"] == 1995
    assert summary["separate_center_regression"]["not_pooled_with_three_scenarios"]


def test_virtual_joint_evidence_binds_inputs_negative_control_and_separate_physics():
    base = ROOT / "artifacts/baselines/m2_virtual_joint_state_20260927"
    manifests = list(base.glob("*/source_manifest.json")) + [
        base / "physical_regression/physical_regression.csv.source.json",
    ]
    bindings = 0
    for path in manifests:
        manifest = json.loads(path.read_text())
        combined = hashlib.sha256()
        for relative, digest in sorted(manifest["files"].items()):
            assert len(digest) == 64
            combined.update(relative.encode("utf-8") + b"\0")
            combined.update(digest.encode("ascii") + b"\n")
            bindings += 1
        assert combined.hexdigest() == manifest["sha256"]
    summary = json.loads((base / "cohort_summary.json").read_text())
    assert bindings == summary["source_file_bindings_verified_against_git"] == 531
    for index, directory in enumerate((
        "mtc_center", "mtc_positive_y_barrier", "mtc_negative_y_barrier",
    ), 1):
        config = json.loads((base / directory / "experiment_config.json").read_text())
        expected = config["world_sha256"]
        assert hashlib.sha256((base / directory / "world.sdf").read_bytes()).hexdigest() == expected
        world = base / f"three_scenarios/worlds/ompl_RRTConnect_scenario_{index:03d}.sdf"
        assert hashlib.sha256(world.read_bytes()).hexdigest() == expected
    probe = json.loads((base / "negative_control/result.json").read_text())
    assert probe["final_state"] == "SUCCESS"
    assert probe["physical_execution_verified"] is False
    assert probe["probes"]["reference_collision_model_match"] is True
    assert probe["probes"]["planning_configuration_compared"] is False
    assert hashlib.sha256((base / "negative_control/world.sdf").read_bytes()).hexdigest() == probe["world_sha256"]
    fingers = probe["virtual_finger_probe"]
    assert fingers["execution_performed"] is False
    assert fingers["validated_unblocked_samples"] == 13
    assert fingers["blocked_control_valid"] is False
    assert fingers["blocked_contacts"] == [["panda_leftfinger", "_virtual_gripper_probe"]]
    assert fingers["probe_scope"] == "request_only_attached_sphere_no_scene_mutation"
    with (base / "physical_regression/physical_regression.csv").open(newline="") as stream:
        physical = list(csv.DictReader(stream))
    assert len(physical) == 1
    assert physical[0]["final_state"] == physical[0]["pipeline_state"] == "SUCCESS"
    assert float(physical[0]["lift_delta_m"]) > 0.1
    assert float(physical[0]["place_error_m"]) < 0.001
    graph = json.loads((base / "installed_graph/result.json").read_text())
    assert graph["final_state"] == "SUCCESS"
    assert graph["scope"] == "synthetic_pose_ros_wiring_only"
    assert graph["physical_execution_verified"] is False
    for log in base.rglob("*.events.txt"):
        text = log.read_text(encoding="utf-8")
        for machine_path in ("/home/", "/mnt/c/Users", "C:\\Users"):
            assert machine_path not in text


def test_native_plane_clearance_checkpoint_retains_real_controls_and_crash():
    base = ROOT / "artifacts/baselines/m2_plane_clearance_20260927"
    summary = json.loads((base / "cohort_summary.json").read_text())
    before = json.loads((base / "crash_reproducer/result.json").read_text())
    assert before["final_state"] == "FAILED"
    stack = (base / "crash_reproducer/launch.events.txt").read_text()
    for frame in ("SIGSEGV", "__ccdSupport", "GJKDistance", "distanceRobot"):
        assert frame in stack
    assert summary["crash_reproducer"]["diagnostic_was_uncommitted_working_tree"]
    probe = json.loads((base / "plane_controls/result.json").read_text())
    assert probe["final_state"] == "SUCCESS"
    assert probe["physical_execution_verified"] is False
    assert len(probe["expected"]["boxes"]) + len(probe["expected"]["planes"]) == 10
    result = probe["trajectory_clearance_probe"]
    assert result["execution_performed"] is False
    assert result["world_acm_attachments_preserved"] is True
    assert result["malformed_request_rejected"] is True
    assert result["plane_only_clearance_m"] == pytest.approx(.7199675072249374)
    for case, center, distance in zip(result["plane_cases"], [-.05, -.005, .005, .05], [.04, -.005, -.005, .04]):
        assert case["sphere_center_world_z_m"] == center
        assert case["expected_clearance_m"] == distance
        assert case["minimum_clearance_m"] == pytest.approx(distance, abs=1e-9)
        assert case["robot_body"] == "_native_plane_distance_probe"
        assert case["world_object"] == "ground_plane"
    assert len(result["plane_cases"]) == 4
    assert probe["virtual_finger_probe"]["blocked_contacts"] == [
        ["panda_leftfinger", "_virtual_gripper_probe"]]
    assert probe["ownership_probe"]["task_acm_preserved"] is True
    assert "573 tests, 0 errors, 0 failures, 0 skipped" in (base / "runtime_test_result.events.txt").read_text()
    assert summary["stable_m2_acceptance_completed"] is False
    for log in base.rglob("*.events.txt"):
        text = log.read_text(encoding="utf-8")
        assert not any(path in text for path in ("/home/", "/mnt/c/Users", "C:\\Users"))


def test_plane_repair_cohorts_keep_source_bound_failures_and_separate_physics():
    base = ROOT / "artifacts/baselines/m2_plane_clearance_20260927"
    summary = json.loads((base / "cohort_summary.json").read_text())
    manifests = [base / path for path in (
        "three_scenarios/source_manifest.json", "plane_controls/source_manifest.json",
        "scored_physical_regression/scored_physical.csv.source.json",
        "retained_cache_failure/source_manifest.json")]
    bindings = 0
    for path in manifests:
        manifest = json.loads(path.read_text())
        digest = hashlib.sha256()
        for name, file_hash in sorted(manifest["files"].items()):
            assert len(file_hash) == 64
            digest.update(name.encode() + b"\0" + file_hash.encode() + b"\n")
            bindings += 1
        assert digest.hexdigest() == manifest["sha256"]
    assert bindings == summary["source_file_bindings_verified_against_git"] == 504
    rows = [json.loads(line) for line in (base / "three_scenarios/results.jsonl").read_text().splitlines()]
    assert len(rows) == 3 and sum(row["final_state"] == "SUCCESS" for row in rows) == 2
    assert rows[1]["scenario_name"] == "positive_y_barrier"
    assert rows[1]["final_state"] == "FAILED"
    assert "ompl_to_approach_recovery" in rows[1]["failure_reason"]
    for index, row in enumerate(rows, 1):
        assert row["physical_execution_verified"] is False
        selected = row["selected_grasp_candidate_metrics"]
        assert selected["scene_clearance_available"] is True
        assert isfinite(selected["minimum_scene_clearance_m"])
        candidates = row["grasp_candidate_prevalidation_results"]
        assert sum(c.get("scene_clearance_available", False) for c in candidates) == [10, 11, 11][index - 1]
        assert all(c.get("scene_clearance_available") is True for c in candidates if c["feasible"])
        log = (base / f"three_scenarios/logs/trial_{index:03d}.events.txt").read_text()
        assert not any("trajectory_clearance_server" in line and "process has died" in line for line in log.splitlines())
        older = ROOT / f"artifacts/baselines/m2_virtual_joint_state_20260927/three_scenarios/worlds/ompl_RRTConnect_scenario_{index:03d}.sdf"
        current = base / f"three_scenarios/worlds/ompl_RRTConnect_scenario_{index:03d}.sdf"
        assert current.read_bytes() == older.read_bytes()
    failed = [json.loads(line) for line in (base / "retained_cache_failure/results.jsonl").read_text().splitlines()]
    assert len(failed) == 3 and all(row["final_state"] == "FAILED" for row in failed)
    assert all("joint names/positions must be unique and equally sized" in row["failure_reason"] for row in failed)
    assert failed[0]["source_sha256"] != rows[0]["source_sha256"]
    with (base / "scored_physical_regression/scored_physical.csv").open(newline="") as stream:
        physical = list(csv.DictReader(stream))
    assert len(physical) == 1 and physical[0]["final_state"] == physical[0]["pipeline_state"] == "SUCCESS"
    assert float(physical[0]["lift_delta_m"]) > .12
    assert float(physical[0]["place_error_m"]) < .005
    config = json.loads((base / "scored_physical_regression/scored_physical.csv.config.json").read_text())
    assert config["arguments"]["grasp_candidate_prevalidation"] is True
    assert config["arguments"]["rgbd_perception"] is True
    assert summary["separate_scored_physical_regression"]["not_exact_scene_physical_execution"]
    graph = json.loads((base / "installed_graph/result.json").read_text())
    assert graph["final_state"] == "SUCCESS" and graph["physical_execution_verified"] is False


def test_clearance_checkpoint_keeps_full_plans_branch_history_and_expected_rejection():
    base = ROOT / "artifacts/baselines/m2_clearance_gate_20261001"
    rows = [json.loads(line) for line in (base / "remeasured_three_scenarios5mm/results.jsonl").read_text().splitlines()]
    assert len(rows) == 3
    for row in rows:
        assert row["final_state"] == "SUCCESS"
        assert row["validation_scope"] == "full_pipeline_plan_only"
        assert row["execute_trajectories"] is False
        assert row["grasp_candidate_min_obstacle_clearance_m"] == .005
        assert row["selected_grasp_candidate_metrics"]["minimum_obstacle_clearance_m"] >= .005
        assert all(check["success"] and not check["execution_performed"] for check in row["virtual_gripper_checks"])
        assert len(row["virtual_gripper_checks"]) == 4
        assert any(candidate.get("clearance_validation_history") for candidate in row["grasp_candidate_prevalidation_results"])
        assert row["steps"][-1]["step"] == "return_home" and row["steps"][-1]["success"]
    rejected = json.loads((base / "remeasured_rejection1m/results.jsonl").read_text())
    assert rejected["final_state"] == "FAILED" and not rejected["execute_trajectories"]
    assert rejected["grasp_candidate_min_obstacle_clearance_m"] == 1.
    assert [step["step"] for step in rejected["steps"]] == ["planning_scene_ready", "gripper_open"]
    measured = [candidate for candidate in rejected["grasp_candidate_prevalidation_results"] if candidate.get("scene_clearance_available")]
    assert measured and all(candidate["clearance_margin_rejected"] for candidate in measured)
    assert all("required_obstacle_clearance_m=1.0000" in candidate["approach_rejection_reason"] for candidate in measured)
    earlier = [json.loads(line) for line in (base / "early_prune_three_scenarios/results.jsonl").read_text().splitlines()]
    assert len(earlier) == 3 and sum(row["final_state"] == "SUCCESS" for row in earlier) == 2
    assert earlier[0]["final_state"] == "FAILED"
    assert earlier[0]["source_sha256"] != rows[0]["source_sha256"]
    with (base / "remeasured_rgbd5mm/results.csv").open(newline="") as stream:
        physical = list(csv.DictReader(stream))
    assert len(physical) == 1
    assert physical[0]["final_state"] == physical[0]["pipeline_state"] == "SUCCESS"
    assert physical[0]["perception_validation_state"] == "SUCCESS"
    assert float(physical[0]["lift_delta_m"]) > .05
    assert float(physical[0]["place_error_m"]) < .05
    assert float(physical[0]["selected_grasp_minimum_obstacle_clearance_m"]) >= .005
    config = json.loads((base / "remeasured_rgbd5mm/results.csv.config.json").read_text())
    assert config["arguments"]["rgbd_perception"]
    assert config["arguments"]["min_obstacle_clearance_m"] == .005
    assert "scene_profile" not in config["arguments"]  # Separate legacy/default physical profile.


def test_clearance_checkpoint_keeps_git_bindings_and_honest_shutdown_scope():
    base = ROOT / "artifacts/baselines/m2_clearance_gate_20261001"
    audit = json.loads((base / "source_bindings.json").read_text())
    assert audit["all_bound"] and audit["manifest_count"] == len(audit["records"])
    assert audit["verified_file_bindings"] == sum(record["verified_files"] for record in audit["records"])
    for record in audit["records"]:
        assert record["matching_commits"] and not record["mismatched_files"]
        manifest = json.loads((ROOT / record["manifest"]).read_text())
        digest = hashlib.sha256()
        for name, file_hash in sorted(manifest["files"].items()):
            digest.update(name.encode() + b"\0" + file_hash.encode() + b"\n")
        assert digest.hexdigest() == record["sha256"] == manifest["sha256"]
    software = json.loads((base / "software_validation.json").read_text())
    assert software["colcon_reported_tests"] == 613
    assert software["errors"] == software["failures"] == software["skipped"] == 0
    assert software["installed_graph_clean_shutdown_verified"] is False
    teardown = (base / "installed_graph/launch.events.txt").read_text()
    assert "SIGINT" in teardown and "rcl_shutdown already called" in teardown
    for log in base.rglob("*.events.txt"):
        text = log.read_text()
        assert not any(path in text for path in ("/home/", "/mnt/c/Users", "C:\\Users"))
