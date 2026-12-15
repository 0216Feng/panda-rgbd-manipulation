"""Check archival replay independently from ROS and the original Linux runtime."""

import pytest

from archive_v13_split import agrees, check_block, split_case, ARMS


def records():
    result = []
    for i in range(40):
        name, _, scene, seed = split_case(i)
        methods = list(ARMS)
        for planner, mode in methods[i % 3 :] + methods[: i % 3]:
            clearance = 0.007 if scene == "barrier" else None
            result.append(
                dict(
                    task=name,
                    seed=seed,
                    planner=planner,
                    mode=mode,
                    solved=True,
                    length=3.0,
                    cost=5.4,
                    clearance=clearance,
                    final_stages=[
                        dict(length_rad=1.0, cost=1.8, clearance_m=clearance) for _ in range(3)
                    ],
                )
            )
    return result


def test_archived_block_validates_stage_evidence_and_order():
    rows = records()
    check_block(rows, 0)
    with pytest.raises(ValueError, match="order"):
        check_block(rows, 1)
    rows[2], rows[1] = rows[1], rows[2]
    with pytest.raises(ValueError, match="order"):
        check_block(rows, 0)
    rows = records()
    rows[0]["solved"] = False
    with pytest.raises(ValueError, match="incomplete"):
        check_block(rows, 0)
    rows[0]["final_stages"] = []
    check_block(rows, 0)
    with pytest.raises(ValueError, match="number"):
        check_block(rows[:-1], 0)


@pytest.mark.parametrize("field", ["cost", "length_rad", "clearance_m"])
def test_stage_tamper(field):
    rows = records()
    rows[4]["final_stages"][0][field] -= 0.00001
    with pytest.raises(ValueError, match="changed"):
        check_block(rows, 0)


def test_compare_result_never_coerces_gates_to_numbers():
    ref = {"passed": False, "scores": [0.4, None, 40]}
    assert agrees(ref, {"passed": False, "scores": [0.4 + 1e-16, None, 40]})
    assert not agrees(ref, {"passed": 0, "scores": [0.4, None, 40]})
    assert not agrees(ref, {"passed": False, "scores": [0.4, None, 41]})
    assert not agrees(ref, {"passed": False})


def test_within_solve_uses_summed_costs_and_separate_failures():
    from archive_v13_split import refinement

    rows = records()
    for row in rows:
        row["stages"] = [dict(initial=x, final=1.0, search_s=0.4) for x in (1.0, 1.0, 4.0)]
        row["cost"] = 3.1
    staged = [
        r
        for r in rows
        if ARMS[r["planner"], r["mode"]] == "staged" and r["task"].endswith("_barrier")
    ]
    staged[0].update(solved=False, stages=[])
    s = refinement(rows)["scenes"]["barrier"]
    assert s["within_solve_gain"]["median"] == 0.5
    assert s["attempted"] == 24 and s["solved"] == 23
    assert s["median_absolute_adapter_change"] == pytest.approx(0.1 / 3)
    staged[1]["stages"][0]["final"] = 1.1
    with pytest.raises(ValueError, match="invalid refinement"):
        refinement(rows)
