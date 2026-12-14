"""Controlled contact, coverage gaps and replay binding for dynamic scenes."""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
from diagnostics import obstacle_witness as witness
import run_dynamic_series as series

ID = "a" * 32
WORLD = ROOT / "src/panda_manipulation/worlds/panda_table.sdf"


def trace(status="0", offset=1):
    return (
        f"OBSTACLE1 {ID} 56\n{1+offset} 1000000 0\n{2+offset} 2000000 {status}\n"
        f"{3+offset} 3000000 0\nEND 3\n"
    ).encode()


@pytest.mark.parametrize("offset", [0, 1])
def test_active_sim_time_and_iterations_are_both_contiguous(offset):
    r = witness.grade(trace(offset=offset), ID, 3000000)
    assert r["state"] == "CLEAR" and r["steps"] == r["covered"] == 3
    assert r["first_iteration"] == 1 + offset and r["last_sim_ns"] == 3000000


def test_positive_and_missing_are_distinct():
    contact = witness.grade(trace("1 56:4:panda::link"), ID, 2500000)
    assert contact["state"] == "CONTACT" and contact["contact_steps"] == 1
    assert contact["first_contact"] == 2 and contact["contact_pairs"] == ["56:4:panda::link"]
    absent = witness.grade(trace("-1"), ID, 2500000)
    assert absent["state"] == "UNOBSERVED" and absent["covered"] == 2
    assert absent["missing_ranges"] == [[2, 2]]


@pytest.mark.parametrize(
    "before,after",
    [
        ("END 3", "END 4"),
        ("END 3\n", ""),
        ("OBSTACLE1", "OTHER"),
        (ID, "b" * 32),
        (" 56\n", " 0\n"),
        ("3 2000000", "2 2000000"),
        ("3 2000000", "3 3000000"),
        ("3 2000000 0\n", ""),
        ("2 1000000", "2 2000000"),
        ("2000000 0", "2000000 -2"),
        ("2000000 0", "2000000 1"),
        ("2000000 0", "2000000 0 extra"),
        ("2000000 0", "2000000 1 3:4:unrelated"),
        ("2000000 0", "2000000 2 56:4:link"),
    ],
)
def test_corrupt_stream_refused(before, after):
    with pytest.raises(ValueError):
        witness.grade(trace().replace(before.encode(), after.encode()), ID, 2000000)


@pytest.mark.parametrize("stamp", [0, None, False, 3000001])
def test_require_coverage_through_last_measured_home(stamp):
    with pytest.raises(ValueError):
        witness.grade(trace(), ID, stamp)


def test_trial_world_diff_and_identity(monkeypatch, tmp_path):
    template = WORLD.read_bytes()
    plugin = tmp_path / "plugin.so"
    plugin.write_bytes(b"test")
    monkeypatch.setattr(witness, "overlay", lambda: (template, plugin))
    log = tmp_path / "launch.log"
    env = {}
    world, token = witness.prepare(log, env)
    xml = ET.fromstring(world.read_bytes())
    model = xml.find(".//model[@name='dynamic_obstacle']")
    link = model.find("link")
    sensor = link.find("sensor")
    assert sensor.findtext("contact/collision") == "collision"
    assert sensor.findtext("update_rate") == "0"
    link.remove(sensor)
    model.remove(model.find("plugin[@name='panda::ObstacleWitness']"))
    assert ET.tostring(xml) == ET.tostring(ET.fromstring(template))
    Path(env["PANDA_OBSTACLE_TRACE"]).write_bytes(trace().replace(ID.encode(), token.encode()))
    home = {"samples": [{"stamp_ns": 3000000}]}
    assert witness.evidence(log, token, home)["state"] == "CLEAR"
    with pytest.raises(ValueError):
        witness.prepare(log, env)
    world.write_bytes(template)
    with pytest.raises(ValueError):
        witness.evidence(log, token, home)


def test_recovery_only_evidence_cannot_pass_new_screen(monkeypatch, tmp_path):
    from diagnostics import replay_dynamic_trial

    monkeypatch.setattr(replay_dynamic_trial, "replay", lambda *a, **k: {})
    with pytest.raises(ValueError, match="coverage"):
        series.check_outputs(tmp_path, {})


def test_legacy_plan_readable_but_never_resumed(monkeypatch, tmp_path):
    monkeypatch.setattr(series, "inputs", lambda: {"commit": "a" * 40})
    monkeypatch.setattr(series, "POLICY", series.LEGACY)
    folder = tmp_path / "legacy"
    series.register(folder, 1)
    monkeypatch.undo()
    proof = series.review(folder)
    assert proof["policy"] == series.LEGACY
    with pytest.raises(ValueError, match="unready"):
        series.next_slot(folder, proof)


@pytest.mark.parametrize(
    "fault",
    [
        "none",
        "other_pid",
        "duplicate_pid",
        "stock",
        "traced",
        "unverified",
        "changed",
        "other_sdk",
        "no_mapping",
    ],
)
def test_sensor_receipt_belongs_to_this_launch(fault):
    from copy import deepcopy

    runtime = dict(
        sdk_path="/gzserver",
        sdk_sha256="1" * 64,
        selected_sensor=dict(implementation="serialized", sha256="2" * 64),
    )
    identity = dict(
        pid=23, parent=10, group=10, start_ticks=200, tracer_pid=0, executable="/gzserver"
    )
    observation = dict(
        identity=identity,
        policy="owned_sdk_sensor_maps_v1",
        read_only=True,
        process_signals_sent=False,
        debugger_involved=False,
        actual_process_maps=True,
        sdk_sha256=runtime["sdk_sha256"],
        selected_sensor=deepcopy(runtime["selected_sensor"]),
    )
    report = dict(
        errors=[],
        frozen_runtime=deepcopy(runtime),
        verified=True,
        files_unchanged=True,
        observed_sdk=observation,
    )
    log = "[INFO] [gzserver-1]: process started with pid [23]\n"
    if fault == "other_pid":
        identity["pid"] = 24
    if fault == "duplicate_pid":
        log += log
    if fault == "stock":
        observation["selected_sensor"]["implementation"] = "stock"
    if fault == "traced":
        identity["tracer_pid"] = 77
    if fault == "unverified":
        report["verified"] = False
    if fault == "changed":
        report["files_unchanged"] = False
    if fault == "other_sdk":
        observation["sdk_sha256"] = "9" * 64
    if fault == "no_mapping":
        observation["actual_process_maps"] = False
    if fault == "none":
        assert witness.verify_runtime(report, runtime, log) == "2" * 64
    else:
        with pytest.raises(ValueError):
            witness.verify_runtime(report, runtime, log)


def test_sensor_selection_only_replaces_camera_system_filename(tmp_path):
    token = "9" * 32
    plugin = tmp_path / "probe.so"
    library = str(tmp_path / "camera.so")
    runtime = dict(selected_sensor=dict(library_path=library))
    base = WORLD.read_bytes()
    modified = witness.bound_world(base, plugin, token, runtime)
    assert modified.count(library.encode()) == 1
    assert modified.replace(library.encode(), b"gz-sim-sensors-system") == witness.world_bytes(
        base, plugin, token
    )
