#!/usr/bin/env python3
"""Check the local ROS overlay and replay its file identities without launching nodes."""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
POLICY = "panda_development_preflight_v1"
PY = "panda_manipulation"
CPP = "panda_manipulation_cpp"
SENSORS = "panda_gazebo_sensors"
SDK = "panda_gazebo_lifecycle"
PACKAGES = (PY, CPP, SENSORS, SDK)
EXECUTABLES = {
    PY: (
        "rgbd_target_pose_estimator",
        "depth_obstacle_tracker",
        "dynamic_obstacle_controller",
        "dynamic_obstacle_perception_validator",
        "gazebo_pick_validator",
        "trajectory_safety_monitor",
        "pick_plan_pipeline",
    ),
    CPP: (
        "check_loaded_endpoint",
        "mtc_plan_smoke",
        "mtc_manipulation_smoke",
        "move_group_lifecycle",
    ),
    SDK: ("panda_sdk_stop_client", "panda_sdk_stop_recovery_client"),
}


class Refusal(ValueError):
    def __init__(self, stage, code, detail):
        super().__init__(detail)
        self.stage, self.code = stage, code


def require(ok, stage, code, detail):
    if not ok:
        raise Refusal(stage, code, detail)


def sha(path):
    with path.open("rb") as stream:
        digest = hashlib.sha256()
        for block in iter(lambda: stream.read(1048576), b""):
            digest.update(block)
        return digest.hexdigest()


def ros_paths():
    try:
        from ament_index_python.packages import get_package_prefix
    except (ImportError, RuntimeError) as error:
        raise Refusal("overlay", "AMENT_UNAVAILABLE", "source /opt/ros/jazzy/setup.bash") from error
    result = {}
    for name in PACKAGES:
        try:
            result[name] = Path(get_package_prefix(name))
        except (LookupError, OSError, ValueError, RuntimeError) as error:
            raise Refusal("overlay", "MISSING_PACKAGE", name) from error
    spec = importlib.util.find_spec(PY)
    require(spec and spec.origin, "overlay", "MISSING_MODULE", PY)
    return result, Path(spec.origin).parent


def inspect(root, prefixes, module):
    """Compare installed resources to source and fingerprint selected compiled files."""
    root = root.resolve()
    install = root / "install"
    require(
        set(prefixes) == set(PACKAGES), "overlay", "PACKAGE_SET", "four project packages required"
    )
    version = (root / "VERSION").read_text(encoding="utf-8").strip()
    files = {}

    def member(path, directory):
        key = path.relative_to(root).as_posix()
        require(path.is_file(), "files", "MISSING_FILE", key)
        require(path.resolve().is_relative_to(directory), "files", "FOREIGN_FILE", key)
        files[key] = sha(path)
        return files[key]

    def compare(source, target, package):
        # Restrict development checks to ordinary copy installs and local symlink installs.
        actual = target.resolve()
        pkg = root / "src" / package
        prefix = install / package
        require(
            actual.is_relative_to(prefix)
            or actual == source.resolve()
            or actual.is_relative_to(root / "build" / package),
            "files",
            "FOREIGN_FILE",
            str(target),
        )
        a = member(source, pkg)
        require(target.is_file(), "files", "MISSING_FILE", str(target.relative_to(root)))
        require(a == sha(target), "files", "INSTALL_DRIFT", str(source.relative_to(root)))
        files[target.relative_to(root).as_posix()] = a

    for package in PACKAGES:
        prefix = install / package
        require(
            prefixes[package].resolve() == prefix and prefix.is_dir(),
            "overlay",
            "FOREIGN_PREFIX",
            package,
        )
        xml = root / "src" / package / "package.xml"
        compare(xml, prefix / "share" / package / "package.xml", package)
        doc = ET.parse(xml)
        require(
            bool(version)
            and doc.findtext("name") == package
            and doc.findtext("version") == version,
            "metadata",
            "VERSION_MISMATCH",
            package,
        )
        for name in EXECUTABLES.get(package, ()):
            executable = prefix / "lib" / package / name
            member(executable, prefix if not executable.is_symlink() else root / "build" / package)
            require(os.access(executable, os.X_OK), "files", "NOT_EXECUTABLE", name)
    source = root / "src" / PY
    module = module.absolute()
    require(
        module.is_relative_to(root)
        and any(
            module.resolve().is_relative_to(d)
            for d in (install / PY, source / PY, root / "build" / PY)
        ),
        "overlay",
        "FOREIGN_MODULE",
        PY,
    )
    expected = {p.name for p in (source / PY).glob("*.py")}
    actual = {p.name for p in module.glob("*.py")}
    require(
        "__init__.py" in expected and expected == actual,
        "files",
        "MODULE_SET",
        ", ".join(sorted(expected ^ actual)) or PY,
    )
    for item in sorted((source / PY).glob("*.py")):
        compare(item, module / item.name, PY)
    for pattern in ("launch/*.launch.py", "worlds/*.sdf", "config/*.yaml", "urdf/*.xacro"):
        for item in sorted(source.glob(pattern)):
            compare(item, install / PY / "share" / PY / item.relative_to(source), PY)
    for item in sorted((root / "src" / CPP / "srv").glob("*.srv")):
        compare(item, install / CPP / "share" / CPP / "srv" / item.name, CPP)
    for pkg, rel in (
        (SENSORS, "lib/panda_gazebo_sensors/libgz-sim-sensors-system.so"),
        (SENSORS, "lib/panda_gazebo_sensors/libpanda_obstacle_witness.so"),
        (CPP, "lib/libconditioned_ompl_planner.so"),
        (CPP, "lib/libowned_execute_capability.so"),
    ):
        binary = install / pkg / rel
        member(binary, install / pkg if not binary.is_symlink() else root / "build" / pkg)
    return dict(
        policy=POLICY,
        version=version,
        packages=list(PACKAGES),
        files=files,
        motion_commands=0,
        physical_credit=0,
    )


def source_identity(root):
    git = ["git", "-C", str(root)]
    revision = subprocess.check_output(git + ["rev-parse", "HEAD"], text=True, timeout=10).strip()
    inputs = ["--", "src", "scripts", "VERSION"]
    status = subprocess.check_output(git + ["status", "--porcelain", *inputs], timeout=10)
    # A development build can include uncommitted work. Bind its bytes as well as HEAD.
    names = subprocess.check_output(
        git + ["ls-files", "-z", "--cached", "--others", "--exclude-standard", *inputs], timeout=10
    )
    h = hashlib.sha256()
    for name in sorted(set(names.split(b"\0")) - {b""}):
        path = root / os.fsdecode(name)
        require(path.resolve().is_relative_to(root), "source", "FOREIGN_FILE", str(path))
        h.update(name + b"\0" + (sha(path).encode() if path.is_file() else b"missing") + b"\0")
    return dict(commit=revision, dirty=bool(status), source_sha256=h.hexdigest())


def replay(current, previous):
    require(
        isinstance(previous, dict)
        and previous.get("policy") == POLICY
        and isinstance(previous.get("files"), dict),
        "replay",
        "INVALID_RECEIPT",
        POLICY,
    )
    keys = set(current["files"]) | set(previous["files"])
    changes = [
        key for key in sorted(keys) if current["files"].get(key) != previous["files"].get(key)
    ]
    require(not changes, "replay", "FILES_CHANGED", ", ".join(changes[:8]))
    require(current == previous, "replay", "IDENTITY_CHANGED", "source revision or receipt changed")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--save", type=Path, help="create a new receipt, never replace a previous one"
    )
    group.add_argument("--replay", type=Path, help="compare this installation with a saved receipt")
    args = parser.parse_args(argv)
    try:
        if args.save:
            output = args.save.resolve()
            require(
                not output.is_relative_to(ROOT) or output.is_relative_to(ROOT / "artifacts/runs"),
                "io",
                "OUTPUT_LOCATION",
                "use artifacts/runs/ or a directory outside this checkout",
            )
        require(
            os.environ.get("ROS_DISTRO") == "jazzy", "overlay", "WRONG_ROS", "ROS 2 Jazzy required"
        )
        record = inspect(ROOT, *ros_paths())
        record.update(source_identity(ROOT))
        if args.replay:
            replay(record, json.loads(args.replay.read_bytes()))
        if args.save:
            args.save.parent.mkdir(parents=True, exist_ok=True)
            with args.save.open("x", encoding="utf-8") as out:
                json.dump(record, out, indent=2, sort_keys=True)
                out.write("\n")
        print(
            json.dumps(
                dict(state="PASS", files_checked=len(record.pop("files")), **record), sort_keys=True
            )
        )
        return 0
    except Refusal as error:
        result = dict(stage=error.stage, code=error.code, detail=str(error))
    except (OSError, ValueError, RuntimeError, ET.ParseError, subprocess.SubprocessError) as error:
        result = dict(stage="io", code=type(error).__name__, detail=str(error))
    print(
        json.dumps(
            dict(state="REFUSED", motion_commands=0, physical_credit=0, **result), sort_keys=True
        )
    )
    return 2


if __name__ == "__main__":
    sys.exit(main())
