#!/usr/bin/env python3
"""Build a local, replayable preflight report without commanding a robot."""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "artifacts/runs"
PYTHON = sys.executable
POLICY = "panda_v12_preflight_v1"
DIAG = ROOT / "scripts/diagnostics"
PROBE = DIAG / "probe_dynamic_observers.py"
INSTALL = ROOT / "scripts/check_development.py"
PLANNING = DIAG / "paired_planning_failures.py"


def read(path):
    return json.loads(path.read_bytes())


def write(path, data):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write("\n")


def inventory(folder):
    files = {}
    for path in sorted(folder.rglob("*")):
        if path.is_symlink():
            raise ValueError("unexpected link " + str(path))
        if path.is_file() and path != folder / "terminal.json":
            files[path.relative_to(folder).as_posix()] = sha256(path.read_bytes()).hexdigest()
    return files


def run_step(name, argv, folder=None, expected=0, timeout=60):
    result = subprocess.run(
        [PYTHON, "-B", *map(str, argv)], cwd=ROOT, capture_output=True, timeout=timeout
    )
    if folder:
        with (folder / (name + ".log")).open("xb") as log:
            log.write(result.stdout)
            log.write(result.stderr)
    if result.returncode != expected:
        output = (result.stdout + result.stderr).decode(errors="replace")[-600:]
        raise ValueError(f"{name} returned {result.returncode}: {output}")
    return result.stdout


def commands(out):
    return [
        ("overlay", [INSTALL, "--save", out / "installation.json"]),
        ("paired_plans", [PLANNING, "--output", out / "planning.json"]),
        ("observers", [PROBE, "--output", out / "observers"]),
        ("observer_replay", [PROBE, "--replay", out / "observers"]),
        ("moveit_scene", [DIAG / "probe_moveit_scene.py", "--output", out / "moveit"]),
        ("installation_replay", [INSTALL, "--replay", out / "installation.json"]),
    ]


def summary(out):
    obs = read(out / "observers/terminal.json")
    study = read(out / "planning.json")
    install = read(out / "installation.json")
    if (
        obs["state"] != "PASS"
        or obs["negative_control"]["code"] != "CANCEL_UNCONFIRMED"
        or obs["synthetic_inputs"] is not True
        or obs["latch_verified"] is not True
        or obs.get("validity_service_simulated") is not True
        or obs.get("pipeline_result_injected") is not True
        or obs.get("real_cancellation_observed") is not False
        or obs.get("moveit_authority_verified") is not False
        or obs.get("scene_updates") != 14
        or obs.get("point_clouds") != 13
        or obs["motion_commands"] != 0
        or obs["physical_credit"] != 0
        or study["attempts"] != 90
        or study["new_trials"] != 0
    ):
        raise ValueError("observer and study scopes could not be verified")
    sys.path.insert(0, str(DIAG))
    from probe_moveit_scene import verify_files

    moveit = verify_files(out / "moveit")
    executable = "install/panda_manipulation_cpp/lib/panda_manipulation_cpp/move_group_lifecycle"
    if moveit["move_group_sha256"] != install["files"][executable]:
        raise ValueError("scene probe used a different MoveIt executable")
    return dict(
        commit=install["commit"],
        source_sha256=install["source_sha256"],
        dirty_source=install["dirty"],
        checked_files=len(install["files"]),
        point_clouds=obs["point_clouds"],
        scene_updates=obs["scene_updates"],
        installed_nodes=len(obs["installed_observers"]),
        matched_trios=study["matched_trios"],
        objective_only_failed=study["outcomes"].get("objective_only_failed", 0),
        observer_validity_service_simulated=True,
        moveit_scene_readback=True,
        moveit_state_validity=[r["valid"] for r in moveit["scenes"]],
        synthetic_pipeline=True,
        real_cancellation_observed=False,
        motion_commands=0,
        physical_credit=0,
    )


def execute(out):
    stage = "startup"
    try:
        for stage, argv in commands(out):
            run_step(stage, argv, out)
        stage = "seal"
        terminal = dict(policy=POLICY, state="PASS", summary=summary(out), files=inventory(out))
    except (KeyError, TypeError, ValueError, OSError, subprocess.SubprocessError) as error:
        terminal = dict(
            policy=POLICY,
            state="REFUSED",
            stage=stage,
            code=type(error).__name__,
            reason=str(error),
            motion_commands=0,
            physical_credit=0,
        )
    write(out / "terminal.json", terminal)
    return terminal


def verify(out):
    terminal = read(out / "terminal.json")
    if terminal["policy"] != POLICY or terminal["state"] != "PASS":
        raise ValueError("original preflight did not pass")
    if inventory(out) != terminal["files"] or summary(out) != terminal["summary"]:
        raise ValueError("stored evidence has changed")
    run_step("installation_replay", [INSTALL, "--replay", out / "installation.json"])
    run_step("observer_replay", [PROBE, "--replay", out / "observers"])
    sys.path.insert(0, str(DIAG))
    from paired_planning_failures import analyze, DEFAULT, PROTOCOL

    if analyze(DEFAULT, PROTOCOL) != read(out / "planning.json"):
        raise ValueError("original study or paired replay changed")
    if inventory(out) != terminal["files"]:
        raise ValueError("evidence changed during replay")
    return dict(policy=POLICY, state="REPLAY_VERIFIED", summary=terminal["summary"])


def main(args=None):
    cli = argparse.ArgumentParser(description=__doc__)
    group = cli.add_mutually_exclusive_group()
    group.add_argument("--output", type=Path)
    group.add_argument("--replay", type=Path)
    options = cli.parse_args(args)
    out = (options.replay or options.output or RUNS / ("preflight_" + uuid4().hex)).resolve()
    try:
        if not out.is_relative_to(RUNS) or out == RUNS:
            raise ValueError("use a new directory inside artifacts/runs/")
        if options.replay:
            result = verify(out)
        else:
            out.mkdir(parents=True, exist_ok=False)
            result = execute(out)
        print(
            json.dumps(
                dict(
                    directory=out.relative_to(ROOT).as_posix(),
                    **{k: v for k, v in result.items() if k != "files"},
                ),
                sort_keys=True,
            )
        )
        return 2 if result["state"] == "REFUSED" else 0
    except (KeyError, ValueError, OSError, TypeError, subprocess.SubprocessError) as error:
        print(
            json.dumps(
                dict(
                    state="REFUSED",
                    stage="replay" if options.replay else "startup",
                    code=type(error).__name__,
                    reason=str(error),
                    physical_credit=0,
                )
            ),
            file=sys.stderr,
        )
        return 2


if __name__ == "__main__":
    sys.exit(main())
