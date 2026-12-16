from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from diagnostics.run_v13_holdout import cases, dual_case, split_case, joint_fixture
from diagnostics.run_feasibility_screen import native_connect
from diagnostics.report_v13_dual import LABELS, NATIVE_MODEL, summarize_dual


def sample(block=0, barriers=24, gain=0.06, free=-0.01):
    rows = []
    for index, t in enumerate(cases(dual_case, block * 40)):
        task = t["task"]["id"]
        label = LABELS[t["planner"], t["mode"]]
        barrier = task.endswith("_barrier")
        solved = not (label == "upstream" and barrier)
        if label == "standard" and barrier:
            solved = barriers > 0
            barriers -= 1
        # Upstream is intentionally cheaper than staged, and solves no barriers.
        cost = dict(
            upstream=0.5, standard=1.0, accelerated=3.0, staged=1 - (gain if barrier else free)
        )[label]
        rows.append(
            dict(
                t,
                task=task,
                solved=solved,
                cost=cost if solved else None,
                length=0.4,
                clearance=0.008 if barrier else None,
                quality=True,
                stages=[dict(first_s=0.1, search_s=1.0)] * 3,
                solve_s=[1.1] * 3,
                final_stages=[{}] * 3 if solved else [],
                margin=0.2,
                squared_acceleration=1.0,
                timeout_codes=int(not solved),
                planning_interface_s=3.4,
                native_model_sha256=NATIVE_MODEL,
                log_sha256=f"{block*160+index:064x}",
            )
        )
    return rows


def test_distinct_inputs_and_controls():
    inputs = (
        cases()
        + cases(split_case)
        + cases(split_case, 40)
        + cases(dual_case)
        + cases(dual_case, 40)
    )
    assert len({x["seed"] for x in inputs}) == 200
    assert len({tuple(joint_fixture(x["task"]["id"])["start_positions"]) for x in inputs}) == 200
    for i in (-1, 80, False, 0.2):
        with pytest.raises(ValueError):
            dual_case(i)


def test_orthogonal_references():
    entries = sample(barriers=20, gain=0.05)
    verdict = summarize_dual(entries)["overall"]
    assert verdict["passed"] and not verdict["extension_eligible"]
    assert verdict["solve_vs_rrtstar"]["wins"] == 24
    assert verdict["cost_vs_rrtconnect"]["barrier"]["gain"]["n"] == 20
    assert verdict["cost_vs_rrtconnect"]["free"]["gain"]["median"] == pytest.approx(-0.01)
    for r in entries:
        if LABELS[r["planner"], r["mode"]] == "standard" and r["solved"]:
            r["cost"] = 0.5
    revised = summarize_dual(entries)["overall"]
    assert revised["solve_vs_rrtstar"] == verdict["solve_vs_rrtstar"]
    assert not revised["passed"] and not revised["extension_eligible"]


def test_count_and_interval_are_distinct():
    a = sample(barriers=12)
    assert summarize_dual(a)["overall"]["extension_eligible"]
    assert summarize_dual(a, sample(1, barriers=12))["overall"]["passed"]
    assert not summarize_dual(sample(barriers=0))["overall"]["extension_eligible"]
    with pytest.raises(ValueError):
        summarize_dual(sample(free=-0.011), sample(1))


@pytest.mark.parametrize(
    "field,value",
    [
        ("native_model_sha256", "fake"),
        ("seed", 71),
        ("planner", "RRTstarkConfigDefault"),
        ("log_sha256", "0" * 64),
    ],
)
def test_changed_reference_rejected(field, value):
    entries = sample()
    entries[2][field] = value
    with pytest.raises(ValueError):
        summarize_dual(entries)


def test_reject_custom_control_and_count_only_exact():
    log = (
        "will use planner 'geometric::RRTConnect'\n"
        'CONNECT_CLOCK_V1 {"valid":true,"search_s":0.3,"approximate":false}\n'
    )
    task = dict(
        final_state="FAILED",
        planner_interface_wall_time_s=[0.6],
        planner_interface_call_success=[False],
    )
    manifest = dict(
        mode="upstream",
        command=[
            "planner_id:=RRTConnectkConfigDefault",
            "conditioned_ompl:=false",
            "conditioning_objective:=false",
            "planner_range:=0.0",
            "planner_goal_bias:=-1.0",
            "planner_objective:=path_length",
        ],
    )
    assert native_connect(log, task, manifest, [])[0]["first_s"] is None
    for marker in ("BOUNDED_SEED_V1", "SOFT_COST_V1", "WORLD_MARGIN_V1", "FEASIBLE_FIRST_V1"):
        with pytest.raises(ValueError):
            native_connect(log + marker, task, manifest, [])
    with pytest.raises(ValueError):
        native_connect(log, task, manifest, [{}])
