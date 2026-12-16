from stage_envelope import ENVELOPE, inputs, summarize, admit
from optimizer_study import matrix
import pytest


def sample():
    result = []
    for i, t in enumerate(inputs(), 1):
        k = t["task"]["id"]
        scene = t["task"]["scene_profile"]
        role = t["method"]
        ok = not (role == "upstream" and scene == "barrier")
        clearance = 0.007 if scene == "barrier" and ok else None
        cost = 0.80 if role == "staged" else 1.0
        result.append(
            dict(
                case=k,
                seed=t["seed"],
                scene=scene,
                method=role,
                budget=2,
                model_sha256=ENVELOPE["models"][role],
                slot=i,
                solved=ok,
                log_sha256=str(i),
                receipt_sha256=str(i),
                interface_s=[0.5, 2.5, 1.0],
                cost=cost if ok else None,
                clearance=clearance,
                timeout=not ok,
                stages=[{}] * 3,
                final_stages=[dict(cost=cost / 3, clearance_m=clearance)] * 3 if ok else [],
                fingerprint=k,
            )
        )
    return result


def test_exact_deadline_and_nonfinite_values():
    assert admit(dict(solved=True, interface_s=[1, 2, 3]))
    assert not admit(dict(solved=True, interface_s=[1, 2, 3.000001]))
    with pytest.raises(ValueError):
        admit(dict(solved=True, interface_s=[1, 2, float("nan")]))


def test_independent_block_and_deadline_gate():
    assert not {r["seed"] for r in matrix()}.intersection(t["seed"] for t in inputs())
    entries = sample()
    assert summarize(entries)["decision"]["passed"]
    entries[2]["interface_s"][1] = 3.000002
    s = summarize(entries)
    assert (
        s["methods"]["staged"]["solved"] == 40 and s["methods"]["staged"]["within_envelope"] == 39
    )
    assert not s["decision"]["passed"]
    assert not s["decision"]["gates"]["all_candidate_pipeline_calls_within_3s"]


def test_different_reference_or_layout():
    for field, v in (("method", "staged"), ("seed", 0), ("fingerprint", "x"), ("budget", 3)):
        entries = sample()
        entries[0][field] = v
        with pytest.raises(ValueError):
            summarize(entries)
