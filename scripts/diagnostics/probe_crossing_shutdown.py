#!/usr/bin/env python3
"""Start only Gazebo and a depth subscriber, then exercise the actual SDK stop."""
import argparse
from base64 import b64decode
import fcntl
import json
import os
from pathlib import Path
import selectors
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnostics.obstacle_witness import prepare, grade, selected_runtime, verify_runtime
from diagnostics.replay_dynamic_trial import prove_exit
from run_gazebo_physics_benchmark import isolated_trial_environment
from python_execution_lifecycle import finish_launch
from run_dynamic_series import write, require, digest
from panda_manipulation.sensor_runtime import SensorRuntimeObserver


def validate_cloud(data):
    msg = json.loads(data)
    require(msg["width"] == 160 and msg["height"] == 120, "unexpected cloud dimensions")
    require(
        len(b64decode(msg["data"], validate=True)) == msg["rowStep"] * 120 > 0, "incomplete cloud"
    )
    stamp = msg["header"]["stamp"]
    return int(stamp.get("sec", 0)) * 10**9 + int(stamp.get("nsec", 0))


def stream_stamps(data, frames):
    messages = data.splitlines()
    require(len(messages) == frames, "wrong number of depth messages")
    stamps = [validate_cloud(m) for m in messages]
    require(
        stamps[0] > 0 and all(b > a for a, b in zip(stamps, stamps[1:])),
        "depth timestamps did not advance",
    )
    return stamps


def probe(folder, index, *, template_transform=None, frames=1):
    require(frames in (1, 3), "unexpected stream length")
    folder.mkdir()
    log = folder / "launch.log"
    env = isolated_trial_environment(index)
    env.update(
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", RCUTILS_COLORIZED_OUTPUT="0", GZ_IP="127.0.0.1"
    )
    runtime = selected_runtime()
    observer = SensorRuntimeObserver(runtime)
    world, token = prepare(log, env, runtime, template_transform=template_transform)
    command = [
        "ros2",
        "launch",
        "ros_gz_sim",
        "gz_server.launch.py",
        f"world_sdf_file:={world}",
        "verbosity_level:=3",
    ]
    write(
        folder / "request.json",
        dict(
            command=command,
            trial=token,
            world_sha256=digest(world),
            runtime=runtime,
            motion_commands=0,
            frames=frames,
        ),
    )
    cloud = folder / ("cloud.json" if frames == 1 else "stream.jsonl")
    subscriber = None
    process = subprocess.Popen(
        command,
        env=env,
        start_new_session=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
    )
    try:
        with log.open("x") as stream, selectors.DefaultSelector() as sel, cloud.open(
            "xb"
        ) as output, (folder / "client.log").open("xb") as err:
            sel.register(process.stdout, selectors.EVENT_READ)
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and process.poll() is None:
                if sel.select(0.1):
                    stream.write(process.stdout.readline())
                    stream.flush()
                observer.tick(log, process.pid, env, time.monotonic())
                if observer.errors:
                    break
                if observer.observation and subscriber is None:
                    subscriber = subprocess.Popen(
                        [
                            "gz",
                            "topic",
                            "-e",
                            "-n",
                            str(frames),
                            "-t",
                            "/depth_camera/points",
                            "--json-output",
                        ],
                        env=env,
                        stdout=output,
                        stderr=err,
                    )
                if subscriber is not None and subscriber.poll() is not None:
                    break
    finally:
        if subscriber is not None and subscriber.poll() is None:
            subscriber.kill()
            subscriber.wait()
        lifecycle = finish_launch(process, env, log, sdk_only=True)
        receipt = dict(
            lifecycle=lifecycle,
            sensor_runtime=observer.report(),
            client_result=subscriber.returncode if subscriber is not None else None,
        )
        write(folder / "receipt.json", receipt)
    text = log.read_text()
    verify_runtime(receipt["sensor_runtime"], runtime, text)
    require(prove_exit(text, lifecycle) == 1, "expected one clean SDK exit")
    cleanup = lifecycle["cleanup"]
    require(
        cleanup["launch_return_code"] == 0 and not cleanup["signals"],
        "launcher did not exit on its own",
    )
    require(receipt["client_result"] == 0, "no depth message")
    stamps = stream_stamps(cloud.read_bytes(), frames)
    stamp = stamps[-1]
    if frames > 1:
        with (folder / "cloud.json").open("xb") as first:
            first.write(cloud.read_bytes().splitlines(keepends=True)[0])
    stream = grade(log.with_suffix(".steps").read_bytes(), token, stamp)
    require(stream["state"] == "CLEAR", "missing coverage or contact")
    result = dict(
        steps=stream["steps"],
        cloud_stamp_ns=stamp,
        observed_stamps_ns=stamps,
        trial=token,
        shutdown_verified=True,
        artifacts={p.name: digest(p) for p in folder.iterdir() if p.is_file()},
    )
    write(folder / "verified.json", result)
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--directory", type=Path, required=True)
    cli.add_argument("--lock", type=Path, required=True)
    args = cli.parse_args()
    path = args.directory.resolve()
    require(
        os.geteuid() != 0 and path.is_relative_to(Path.cwd() / "artifacts/runs"),
        "use a new local run directory as a regular user",
    )
    with args.lock.open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        path.mkdir(parents=True)
        write(path / "plan.json", dict(expected=3, motion_commands=0, stop_on_first_failure=True))
        for n in (1, 2, 3):
            folder = path / f"case-{n}"
            try:
                result = probe(folder, n)
                print(n, result["steps"], result["cloud_stamp_ns"], flush=True)
            except Exception as error:
                write(path / "refused.json", dict(case=n, error=str(error)))
                raise


if __name__ == "__main__":
    main()
