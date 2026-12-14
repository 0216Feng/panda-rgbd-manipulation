"""Small synthetic installations. No ROS or hardware dependency."""

import importlib.util
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    "development_preflight", ROOT / "scripts/check_development.py"
)
dev = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(dev)


def create(path, data="fixture"):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(data)
    return path


@pytest.fixture
def setup(tmp_path, monkeypatch):
    root = tmp_path.resolve()
    prefixes = {k: root / "install" / k for k in dev.PACKAGES}
    mod = prefixes[dev.PY] / "lib/python/site-packages" / dev.PY
    create(root / "VERSION", "1.1.0")
    for name, prefix in prefixes.items():
        data = f"<package><name>{name}</name><version>1.1.0</version></package>"
        create(root / "src" / name / "package.xml", data)
        create(prefix / "share" / name / "package.xml", data)
        for exe in dev.EXECUTABLES.get(name, ()):
            create(prefix / "lib" / name / exe).chmod(0o755)
    for name in ("__init__.py", "tracker.py"):
        create(root / "src" / dev.PY / dev.PY / name)
        create(mod / name)
    for package, name in [(dev.PY, "worlds/panda.sdf"), (dev.CPP, "srv/Read.srv")]:
        create(root / "src" / package / name)
        create(prefixes[package] / "share" / package / name)
    create(prefixes[dev.SENSORS] / "lib" / dev.SENSORS / "libgz-sim-sensors-system.so")
    create(prefixes[dev.SENSORS] / "lib" / dev.SENSORS / "libpanda_obstacle_witness.so")
    for name in ("libconditioned_ompl_planner.so", "libowned_execute_capability.so"):
        create(prefixes[dev.CPP] / "lib" / name)
    monkeypatch.setattr(dev, "ROOT", root)
    monkeypatch.setattr(dev, "ros_paths", lambda: (prefixes, mod))
    monkeypatch.setattr(dev, "source_identity", lambda _: {"commit": "a" * 40, "dirty": False})
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    return root, prefixes, mod


def test_seal_and_replay_are_read_only(setup, capsys):
    root, _, _ = setup
    path = root / "artifacts/runs/one.json"
    assert dev.main(["--save", str(path)]) == 0
    original = path.read_bytes()
    assert dev.main(["--replay", str(path)]) == 0
    assert dev.main(["--save", str(path)]) == 2
    assert original == path.read_bytes()
    reports = [json.loads(s) for s in capsys.readouterr().out.splitlines()]
    assert (
        reports[0] == reports[1]
        and reports[0]["motion_commands"] == reports[0]["physical_credit"] == 0
    )
    assert reports[2]["code"] == "FileExistsError"


@pytest.mark.parametrize(
    "fault,code",
    [
        ("prefix", "FOREIGN_PREFIX"),
        ("module", "FOREIGN_MODULE"),
        ("extra", "MODULE_SET"),
        ("code", "INSTALL_DRIFT"),
        ("world", "INSTALL_DRIFT"),
        ("service", "INSTALL_DRIFT"),
        ("native", "MISSING_FILE"),
        ("foreign", "FOREIGN_FILE"),
        ("version", "VERSION_MISMATCH"),
    ],
)
def test_invalid_overlay_is_rejected(setup, fault, code, monkeypatch):
    root, prefixes, mod = setup
    if fault == "prefix":
        prefixes[dev.SDK] = root / "other"
    if fault == "module":
        mod = root / "other"
    if fault == "extra":
        create(mod / "obsolete.py")
    if fault == "code":
        create(mod / "tracker.py", "drift")
    if fault == "world":
        create(root / "src" / dev.PY / "worlds/panda.sdf", "changed")
    if fault == "service":
        create(root / "src" / dev.CPP / "srv/Read.srv", "changed")
    if fault == "version":
        create(root / "VERSION", "1.2.0")
    if fault == "native":
        (prefixes[dev.CPP] / "lib/libowned_execute_capability.so").unlink()
    if fault == "foreign":
        path = mod / "tracker.py"
        path.unlink()
        outside = create(root / "outside.py")
        try:
            path.symlink_to(outside)
        except OSError as error:
            if getattr(error, "winerror", None) != 1314:
                raise
            # An unprivileged Windows test can model a redirected path without creating a link.
            create(path)
            resolve = Path.resolve
            monkeypatch.setattr(Path, "resolve", lambda x: outside if x == path else resolve(x))
    with pytest.raises(dev.Refusal) as exc:
        dev.inspect(root, prefixes, mod)
    assert exc.value.code == code


@pytest.mark.parametrize("damage", ["binary", "commit", "truncated", "wrong-policy"])
def test_detects_receipt_drift(setup, damage):
    root, prefixes, mod = setup
    old = dev.inspect(root, prefixes, mod)
    if damage == "binary":
        create(prefixes[dev.CPP] / "lib/libowned_execute_capability.so", "changed")
    if damage == "commit":
        old["commit"] = "a" * 40
    if damage == "truncated":
        old.pop("files")
    if damage == "wrong-policy":
        old["policy"] = "other"
    with pytest.raises(dev.Refusal):
        dev.replay(dev.inspect(root, prefixes, mod), old)


def test_invalid_environment_never_seals(setup, monkeypatch, capsys):
    root, _, _ = setup
    path = root / "artifacts/runs/receipt.json"
    monkeypatch.delenv("ROS_DISTRO")
    assert dev.main(["--save", str(path)]) == 2
    assert not path.exists() and json.loads(capsys.readouterr().out)["code"] == "WRONG_ROS"


def test_refuses_overwriting_project_inputs(setup):
    root, _, _ = setup
    assert dev.main(["--save", str(root / "src/new.json")]) == 2
    assert not (root / "src/new.json").exists()
