#!/usr/bin/env python3
"""Optional MoveIt replay against all archived input manifests. Never starts a planner."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from panda_manipulation.planning_world import planning_model_manifest
from panda_manipulation.conditioning_fixtures import fixture_result_errors
from check_cost_ceiling import HIGH, LOW, ORIGINAL, TRIALS, require, target_digest

MANIFEST = "85e3f7e9f33b5fd27db8637c071e07737d5beccb1986880c18df170ca73c8645"
URDF = "32acbc234d106752b8e7ae8e3b74692e799aed8607df2f1de51c1d412b10a144"


def configuration(method):
    from moveit_configs_utils import MoveItConfigsBuilder
    from panda_manipulation.shared_arm_timing import strict_ompl_response_parameters

    builder = MoveItConfigsBuilder("moveit_resources_panda")
    builder.robot_description(file_path="config/panda.urdf.xacro")
    builder.robot_description_semantic(file_path="config/panda.srdf")
    cfg = strict_ompl_response_parameters(
        builder.planning_pipelines(pipelines=["ompl"]).to_moveit_configs().to_dict()
    )
    planner = ("RRTConnect" if method == "staged" else "RRTstar") + "kConfigDefault"
    ompl = cfg["ompl"]
    ompl["planner_configs"][planner]["optimization_objective"] = "PathLengthOptimizationObjective"
    if method != "upstream":
        ompl["planning_plugins"] = ["panda_manipulation_cpp/ConditionedOMPL"]
        ompl["conditioning"] = dict(
            objective_enabled=True,
            hard_constraints=False,
            max_condition=100.0,
            min_joint_margin=0.02,
            metric_cache_capacity=0,
            single_copy_evaluation=False,
            adaptive_cost_integration=False,
            reference_audit=False,
        )
    return cfg


def check_native(cfg, executable):
    with tempfile.TemporaryDirectory() as temp:
        paths = []
        for key in ("robot_description", "robot_description_semantic"):
            path = Path(temp) / key
            path.write_text(cfg[key])
            paths.append(path)
        data = subprocess.run(
            [executable, *paths], check=True, stdout=subprocess.PIPE, text=True
        ).stdout
    limits = [line.split() for line in data.splitlines() if line.startswith("LIMIT ")]
    require(len(limits) == 7, "missing limits")
    for i, (_, name, lo, hi) in enumerate(limits):
        require(
            name == f"panda_joint{i+1}"
            and float(lo) == LOW[i] / 10000
            and float(hi) == HIGH[i] / 10000,
            "MoveIt limit mismatch",
        )
    checked = [line.split() for line in data.splitlines() if line.startswith("CHECKED ")]
    require(
        len(checked) == 1 and checked[0][1] == "10000" and 0 < float(checked[0][2]) <= 0.285,
        "missing native audit",
    )
    return float(checked[0][2])


def return_detour(root):
    # The plugin reports L2 before trajectory post-processing. Keep this
    # diagnostic separate from the official 0.01 rad downstream evaluation.
    import math

    raw = (root / "trial_095/result.json").read_bytes()
    digest = sha256(raw).hexdigest()
    require(
        digest == "9dd35837afaa3d4f787fcba520ceb2a7dcc82a467abfd9381e7c70861a3ac2bf",
        "changed stage evidence",
    )
    payload = json.loads(raw)
    task = payload["task_result"]
    a, b, c = [task[k] for k in ("start_positions", "goal_positions", "transfer_positions")]
    chords = [math.dist(x, y) for x, y in ((a, b), (b, c), (c, a))]
    lengths = [s["joint_path_length"] for s in payload["reports"]]
    require(len(lengths) == 3, "incomplete stage lengths")
    return dict(
        slot=95,
        result_sha256=digest,
        nominal_chords_rad=chords,
        plugin_lengths_rad=lengths,
        final_total_length_rad=task["conditioning_joint_path_length_l2_rad"],
        return_share_of_excess=(lengths[-1] - chords[-1]) / (sum(lengths) - sum(chords)),
    )


def audit(root, executable):
    raw = (root / "study_manifest.json").read_bytes()
    require(
        sha256(raw).hexdigest() == MANIFEST and sha256(TRIALS.read_bytes()).hexdigest() == ORIGINAL,
        "changed study",
    )
    study = json.loads(raw)
    require(target_digest(study["targets"]) == target_digest(), "changed joint targets")
    models = {}
    for method in ("upstream", "accelerated", "staged"):
        cfg = configuration(method)
        manifest = planning_model_manifest(
            cfg, get_package_share_directory("moveit_resources_panda_description")
        )
        require(manifest["collision_urdf_sha256"] == URDF, "changed kinematics")
        models[method] = manifest
        if method == "upstream":
            maximum = check_native(cfg, executable)
    count = 0
    with TRIALS.open() as stream:
        for row in csv.DictReader(stream):
            count += 1
            folder = root / f"trial_{count:03}"
            require(
                int(row["slot"]) == count
                and json.loads((folder / "model_inputs.json").read_bytes())
                == models[row["method"]],
                f"model mismatch {count}",
            )
            meta = json.loads((folder / "manifest.json").read_bytes())
            result = json.loads((folder / "result.json").read_bytes())["task_result"]
            targets = study["targets"][row["case"]]
            require(
                meta["joint_fixture"] == row["case"]
                and meta["seed"] == int(row["seed"])
                and meta["source_commit"] == study["source_commit"]
                and meta["joint_positions"] == targets
                and not fixture_result_errors(result, targets),
                f"joint inputs mismatch {count}",
            )
    require(count == 120, "incomplete audit")
    return dict(
        manifests=count,
        registration_sha256=MANIFEST,
        targets_sha256=target_digest(),
        collision_urdf_sha256=URDF,
        model_sha256={m: v["sha256"] for m, v in models.items()},
        case_32=return_detour(root),
        native_samples=10000,
        max_sampled_sigma=maximum,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study", type=Path)
    parser.add_argument("executable", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.study, args.executable.resolve()), sort_keys=True, indent=2))
