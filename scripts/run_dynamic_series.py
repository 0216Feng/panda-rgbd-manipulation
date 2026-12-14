#!/usr/bin/env python3
"""Prespecify and replay one development series without overwriting attempts."""
from __future__ import annotations

import argparse
from dataclasses import asdict
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import check_development as preflight
from run_dynamic_replanning_benchmark import SCENARIOS

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "artifacts/runs"
LEGACY = "dynamic_crossing_series_v1"
POLICY = "dynamic_crossing_series_v2"
PLANNER = "RRTConnectkConfigDefault"
ORDER = ("fast_crossing", "delayed_crossing", "slow_crossing")


def require(value, reason):
    if not value:
        raise ValueError(reason)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def write(path, payload):
    with path.open("x", encoding="utf8") as out:
        json.dump(payload, out, sort_keys=True, indent=2, allow_nan=False)
        out.write("\n")
        out.flush()
        os.fsync(out.fileno())


def inputs():
    git = preflight.source_identity(ROOT)
    require(not git["dirty"], "freeze source before dispatch")
    inst = preflight.inspect(ROOT, *preflight.ros_paths())
    return dict(
        git, installation_sha256=sha256(json.dumps(inst, sort_keys=True).encode()).hexdigest()
    )


def schedule(repeats):
    require(
        type(repeats) is int and repeats in (1, 10), "choose a three-case screen or ten repeats"
    )
    scenes = {s.name: asdict(s) for s in SCENARIOS}
    rows = []
    for rep in range(repeats):
        offset = rep % 3
        for name in ORDER[offset:] + ORDER[:offset]:
            rows.append(dict(slot=len(rows) + 1, repeat=rep + 1, scenario=scenes[name]))
    return rows


def command(slot, folder):
    s = slot["scenario"]
    return [
        sys.executable,
        "-B",
        "scripts/run_dynamic_replanning_smoke.py",
        "--planner-id",
        PLANNER,
        "--scenario-name",
        s["name"],
        "--timeout-s",
        "240",
        "--obstacle-start-y",
        str(s["start_y"]),
        "--obstacle-end-y",
        str(s["end_y"]),
        "--obstacle-speed-mps",
        str(s["speed_mps"]),
        "--obstacle-trigger-delay-s",
        str(s["trigger_delay_s"]),
        "--perception-required-samples",
        str(s["perception_samples"]),
        "--perception-minimum-span-m",
        str(s["perception_span_m"]),
        "--perception-skip-initial-samples",
        "5",
        "--enable-motion-prediction",
        "--prediction-horizon-s",
        "0.65",
        "--log",
        str(folder / "launch.log"),
    ]


def check_outputs(folder, slot, policy=POLICY):
    from diagnostics.replay_dynamic_trial import replay

    result = replay(folder / "launch.log", require_startup=True)
    if policy == POLICY:
        require(
            result.get("obstacle_witness", {}).get("state") == "CLEAR",
            "full physics-step coverage without obstacle contact required",
        )
        require(result.get("sensor_sha256"), "verified serialized sensor mapping required")
    outcome = read(folder / "launch.receipt.json")["outcome"]
    s = slot["scenario"]
    require(
        result["scenario"] == s["name"]
        and result["planner"] == PLANNER
        and result["delay_s"] == s["trigger_delay_s"]
        and result["speed_mps"] == s["speed_mps"]
        and outcome["motion_prediction_enabled"] is True
        and outcome["prediction_horizon_s"] == 0.65
        and outcome["obstacle_start_y"] == s["start_y"]
        and outcome["obstacle_end_y"] == s["end_y"]
        and outcome["event_replay"]["required_samples"] == s["perception_samples"]
        and outcome["event_replay"]["minimum_span_m"] == s["perception_span_m"]
        and outcome["event_replay"]["skipped_initial_samples"] == 5,
        "scenario or window drift",
    )
    scope = read(folder / "scope.json")
    require(
        scope["return_code"] == 0
        and scope["cancelled"] is False
        and scope["cleanup"] == dict(actions=[], remaining=[], forced=False, visibility_error=None),
        "original supervisor did not confirm a clean process boundary",
    )
    return result


def register(folder, repeat, screen=None):
    require(not folder.exists(), "retain the existing series")
    source = inputs()
    prerequisite = None
    if repeat == 10:
        require(screen is not None, "an independent screen is required")
        verified = review(screen)
        require(
            verified["policy"] == POLICY
            and verified["state"] == "COMPLETED"
            and verified["planned"] == verified["passed"] == 3
            and verified["inputs"] == source,
            "screen not complete on this installation",
        )
        prerequisite = dict(
            directory=str(screen), sha256=digest(screen / "plan.json"), chain=verified["head"]
        )
    rows = schedule(repeat)
    folder.mkdir(parents=True)
    write(
        folder / "plan.json",
        dict(
            policy=POLICY,
            inputs=source,
            slots=rows,
            prerequisite=prerequisite,
            repeats=repeat,
            planner=PLANNER,
            formal_credit=0,
        ),
    )
    write(folder / "registration.json", dict(plan_sha256=digest(folder / "plan.json"), attempts=0))


def review(folder):
    plan = read(folder / "plan.json")
    seal = digest(folder / "plan.json")
    require(
        read(folder / "registration.json") == dict(plan_sha256=seal, attempts=0)
        and plan["policy"] in (POLICY, LEGACY)
        and plan["planner"] == PLANNER
        and plan["slots"] == schedule(plan["repeats"])
        and plan["formal_credit"] == 0,
        "plan changed",
    )
    if plan["repeats"] == 10:
        ref = plan["prerequisite"]
        screen = Path(ref["directory"])
        require(
            read(screen / "plan.json")["repeats"] == 1
            and ref["sha256"] == digest(screen / "plan.json"),
            "wrong screening series",
        )
        proof = review(screen)
        require(
            proof["policy"] == plan["policy"]
            and proof["state"] == "COMPLETED"
            and proof["head"] == ref["chain"]
            and proof["inputs"] == plan["inputs"],
            "qualification proof changed",
        )
    previous = seal
    rows = []
    failure = None
    vacant = False
    for slot in plan["slots"]:
        directory = folder / f"slot-{slot['slot']:03d}"
        if not directory.exists():
            require(not directory.is_symlink(), "redirected slot")
            vacant = True
            continue
        require(not vacant and not failure and not directory.is_symlink(), "out-of-order execution")
        require(
            (directory / "terminal.json").is_file(),
            "inspect the original open slot before resuming",
        )
        terminal = read(directory / "terminal.json")
        require(
            terminal["slot"] == slot["slot"]
            and terminal["previous"] == previous
            and terminal["artifacts"] == artifacts(directory),
            "slot evidence changed",
        )
        if terminal["state"] == "PASSED":
            require(
                read(directory / "request.json")
                == dict(previous=previous, slot=slot, argv=command(slot, directory)),
                "wrong original command",
            )
            record = check_outputs(directory, slot, plan["policy"])
            require(terminal["result"] == record, "independent replay differs")
            rows.append(record)
        else:
            require(terminal["state"] == "REFUSED", "unexpected verdict")
            failure = dict(
                slot=slot["slot"], scenario=slot["scenario"]["name"], reason=terminal["reason"]
            )
        previous = digest(directory / "terminal.json")
    count = len(rows)
    total = len(plan["slots"])
    return dict(
        policy=plan["policy"],
        inputs=plan["inputs"],
        plan_sha256=seal,
        head=previous,
        planned=total,
        state="REFUSED" if failure else "COMPLETED" if count == total else "READY",
        passed=count,
        refusal=failure,
        unrun=total - count - int(failure is not None),
        results=rows,
        formal_credit=0,
    )


def artifacts(directory):
    return {
        p.name: digest(p)
        for p in sorted(directory.iterdir())
        if p.is_file() and p.name != "terminal.json"
    }


def next_slot(folder, proof):
    from panda_manipulation.experiment_process import (
        ownership_scope,
        owned_processes,
        run_collector,
        visibility_proof,
    )

    require(
        proof["policy"] == POLICY and proof["state"] == "READY" and inputs() == proof["inputs"],
        "unready series or installation drift",
    )
    require(os.geteuid() != 0, "run the simulator as an ordinary user")
    for exe in ("gzserver", "move_group", "move_group_life", "parameter_bridg", "pick_plan_pipel"):
        require(
            subprocess.run(["pgrep", "-x", exe], capture_output=True).returncode == 1,
            "another simulator or ROS runtime may be active: " + exe,
        )
    slot = read(folder / "plan.json")["slots"][proof["passed"]]
    directory = folder / f"slot-{slot['slot']:03d}"
    directory.mkdir()
    terminal = dict(previous=proof["head"], slot=slot["slot"], state="REFUSED")
    try:
        cmd = command(slot, directory)
        write(directory / "request.json", dict(previous=proof["head"], slot=slot, argv=cmd))
        session = digest(directory / "request.json")
        visibility = visibility_proof()
        write(directory / "visibility.json", visibility)
        started = time.monotonic()
        os.environ.update(
            ROS_LOG_DIR=str(directory / "ros"), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"
        )
        with ownership_scope(visibility):
            scope = run_collector(
                cmd,
                ROOT,
                directory,
                directory / "worker.log",
                session,
                lambda: dict(mode="cancel") if time.monotonic() - started > 290 else None,
            )
            write(directory / "scope.json", scope)
            visibility_proof(visibility)
            require(not owned_processes(session), "scope not empty")
        require(inputs() == proof["inputs"], "runtime changed during dispatch")
        result = check_outputs(directory, slot)
        terminal.update(state="PASSED", result=result)
    except Exception as error:
        terminal["reason"] = type(error).__name__ + ": " + str(error)
    terminal["artifacts"] = artifacts(directory)
    write(directory / "terminal.json", terminal)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("action", choices=["register", "next", "review"])
    cli.add_argument("--directory", required=True, type=Path)
    cli.add_argument("--screen", type=Path)
    cli.add_argument("--lock", type=Path, default=RUNS / "dynamic-simulation.lock")
    args = cli.parse_args()
    folder = args.directory.resolve()
    if not folder.is_relative_to(RUNS) or folder == RUNS:
        cli.error("choose a dedicated series directory under artifacts/runs/")
    try:
        if args.action == "review":
            proof = review(folder)
        else:
            RUNS.mkdir(parents=True, exist_ok=True)
            with args.lock.open("a+b") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                if args.action == "register":
                    screen = args.screen.resolve() if args.screen else None
                    register(folder, 10 if screen else 1, screen)
                else:
                    next_slot(folder, review(folder))
                proof = review(folder)
        print(json.dumps(proof, sort_keys=True, allow_nan=False))
        return 2 if proof["state"] == "REFUSED" else 0
    except (
        ValueError,
        TypeError,
        KeyError,
        OSError,
        RuntimeError,
        subprocess.SubprocessError,
    ) as error:
        print("REFUSED:", error, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
