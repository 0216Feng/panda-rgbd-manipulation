from hashlib import sha256
import pytest
from optimizer_study import matrix, optimizer_trace, PROTOCOL, validate_rows, summarize


def dataset():
    rows = []
    for i, t in enumerate(matrix(), 1):
        truth = t["method"] == "staged"
        scene = t["task"]["scene_profile"]
        cost = 3.0 if truth else 4.0
        s = dict(
            first_s=0.2,
            search_s=0.4,
            exact=True,
            approximate=False,
            goal_wait_s=0.01,
            updates=2,
            iterations=5,
        )
        clearance = 0.008 if scene == "barrier" else None
        rows.append(
            dict(
                case=t["task"]["id"],
                seed=t["seed"],
                scene=scene,
                slot=i,
                method=t["method"],
                budget=t["budget"],
                log_sha256=f"{i:064x}",
                receipt_sha256=f"{i+999:064x}",
                fingerprint=sha256(t["task"]["id"].encode()).hexdigest(),
                model_sha256=PROTOCOL["model_hashes"][t["method"]],
                cost=cost,
                length=2.0,
                clearance=clearance,
                solved=True,
                timeout=False,
                stages=[s.copy() for _ in range(3)],
                interface_s=[0.6] * 3,
                final_stages=[
                    dict(cost=cost / 3, length_rad=2 / 3, clearance_m=clearance) for _ in range(3)
                ],
            )
        )
    return rows


def test_no_new_layout_or_duplicate_budget():
    m = matrix()
    assert len(m) == len(set((t["method"], t["budget"], t["seed"]) for t in m)) == 360
    assert len({t["task"]["id"] for t in m}) == 40
    for budget in (1, 2, 3):
        starts = [t["method"] for t in m[::3] if t["budget"] == budget]
        assert sorted(starts.count(name) for name in set(starts)) == [13, 13, 14]
    assert sum(t["task"]["scene_profile"] == "barrier" for t in m) == 216
    assert not {t["seed"] for t in m}.intersection(t["seed"] for t in matrix(True))


def test_preserve_actual_failures_and_overruns():
    rows = dataset()
    row = rows[0]
    row.update(
        cost=None,
        length=None,
        solved=False,
        timeout=True,
        stages=[
            dict(
                exact=False,
                approximate=True,
                first_s=None,
                search_s=1.02,
                updates=0,
                iterations=23,
                goal_wait_s=0.01,
            )
        ],
        interface_s=[1.08],
        final_stages=[],
    )
    report = summarize(rows)["by_budget"]["1"]
    m = report["methods"]["InformedRRTstar"]
    assert (
        m["solved"] == 39
        and m["timeout_tasks"] == m["approximate_stages"] == m["budget_overruns"] == 1
    )
    assert report["against"]["InformedRRTstar"]["quality"]["none"]["matched"] == 15
    assert report["against"]["BITstar"]["quality"]["barrier"]["matched"] == 24


@pytest.mark.parametrize(
    "mutation", ["identity", "clock", "receipt", "order", "score", "missing", "approx", "model"]
)
def test_reject_unreliable_evidence(mutation):
    rows = dataset()
    if mutation == "identity":
        rows[1]["fingerprint"] = "different"
    if mutation == "clock":
        rows[1]["stages"][0]["first_s"] = 0.61
    if mutation == "receipt":
        rows[1]["receipt_sha256"] = rows[0]["receipt_sha256"]
    if mutation == "order":
        rows[1], rows[2] = rows[2], rows[1]
    if mutation == "score":
        rows[2]["cost"] = 0.1
    if mutation == "missing":
        rows.pop()
    if mutation == "approx":
        rows[2]["stages"][1]["approximate"] = True
    if mutation == "model":
        rows[1]["model_sha256"] = rows[2]["model_sha256"]
    with pytest.raises(ValueError):
        validate_rows(rows)


def test_native_clock_requires_actual_method_and_config():
    t = matrix()[1]
    task = dict(planner_interface_wall_time_s=[1.0], final_state="FAILED")
    log = """will use planner 'geometric::BITstar'
OPT_CONTEXT_V1 name=BITstarkConfigDefault budget=1.0 resolution=0.0001
OPT_GOAL_V1 wait=0.01 count=10
OPT_BIT_V1 pruning=0
OPT_REF_V1 algorithm=BITstar exact=0 approx=0 first=-1.0 elapsed=0.99 reports=0 iterations=10
"""
    assert optimizer_trace(log, t, task)[0]["first_s"] is None
    for k, v in [
        ("pruning=0", "pruning=1"),
        ("budget=1", "budget=3"),
        ("resolution=0.0001", "resolution=0.01"),
        ("algorithm=BITstar", "algorithm=RRTstar"),
        ("first=-1.0", "first=0.25"),
    ]:
        with pytest.raises(ValueError):
            optimizer_trace(log.replace(k, v), t, task)
