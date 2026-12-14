from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
import run_v12_preflight as checks


@pytest.mark.parametrize(
    "fault",
    [
        "overlay",
        "paired_plans",
        "observers",
        "observer_replay",
        "moveit_scene",
        "installation_replay",
    ],
)
def test_first_refusal_stops_at_exact_stage(fault, monkeypatch, tmp_path):
    called = []

    def step(name, argv, folder):
        called.append(name)
        if name == fault:
            raise ValueError("simulated refusal")

    monkeypatch.setattr(checks, "run_step", step)
    result = checks.execute(tmp_path)
    names = [n for n, _ in checks.commands(tmp_path)]
    assert called == names[: names.index(fault) + 1]
    assert result["state"] == "REFUSED" and result["stage"] == fault
    assert result == checks.read(tmp_path / "terminal.json")
    with pytest.raises(ValueError, match="did not pass"):
        checks.verify(tmp_path)


def test_existing_evidence_and_outside_paths_cannot_be_overwritten(tmp_path, monkeypatch):
    monkeypatch.setattr(checks, "ROOT", tmp_path)
    runs = tmp_path / "artifacts/runs"
    monkeypatch.setattr(checks, "RUNS", runs)
    old = runs / "prior"
    old.mkdir(parents=True)
    (old / "terminal.json").write_bytes(b"prior")
    assert checks.main(["--output", str(old)]) == 2
    assert (old / "terminal.json").read_bytes() == b"prior"
    assert checks.main(["--output", str(tmp_path / "outside")]) == 2
    assert not (tmp_path / "outside").exists()


@pytest.mark.parametrize("mutation", ["edit", "extra", "remove", "link"])
def test_replay_rejects_any_change_before_starting_tools(tmp_path, monkeypatch, mutation):
    monkeypatch.setattr(checks, "run_step", lambda *a: pytest.fail("unexpected execution"))
    artifact = tmp_path / "record"
    artifact.write_bytes(b"original")
    checks.write(
        tmp_path / "terminal.json",
        dict(policy=checks.POLICY, state="PASS", summary={}, files=checks.inventory(tmp_path)),
    )
    if mutation == "edit":
        artifact.write_bytes(b"different")
    if mutation == "extra":
        (tmp_path / "unrelated").write_bytes(b"other")
    if mutation == "remove":
        artifact.unlink()
    if mutation == "link":
        try:
            (tmp_path / "alias").symlink_to(artifact)
        except OSError as error:
            if getattr(error, "winerror", None) != 1314:
                raise
            original = Path.is_symlink
            monkeypatch.setattr(Path, "is_symlink", lambda x: x == artifact or original(x))
    with pytest.raises(ValueError):
        checks.verify(tmp_path)


def test_original_motion_claim_must_be_rejected(tmp_path):
    (tmp_path / "observers").mkdir()
    checks.write(
        tmp_path / "observers/terminal.json",
        dict(
            state="PASS",
            synthetic_inputs=True,
            latch_verified=True,
            negative_control=dict(code="CANCEL_UNCONFIRMED"),
            motion_commands=1,
            physical_credit=0,
        ),
    )
    checks.write(tmp_path / "planning.json", {})
    checks.write(tmp_path / "installation.json", {})
    with pytest.raises(ValueError):
        checks.summary(tmp_path)
