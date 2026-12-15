"""Check the common post-adapter stage scores in v1.3 plan-only runs."""

import json
from math import isfinite
import re

MARKER = "FINAL_STAGES_V1 "
ORDER = ["move to pre-grasp", "transfer above place", "return home"]


def _check(ok, message):
    if not ok:
        raise ValueError(message)


def _number(v):
    return type(v) in (float, int) and isfinite(v) and v >= 0


def final_stages(log, task):
    solved = task["final_state"] == "SUCCESS"
    _check(task["final_state"] in ("SUCCESS", "FAILED"), "unknown terminal")
    _check(log.count("FINAL_STAGES_V1") == int(solved), "unexpected stage record count")
    if not solved:
        return []
    text = log.partition(MARKER)[2].split("\n", 1)[0]
    rows = json.loads(re.sub(r"\x1b\[[0-9;]*m", "", text))
    _check(
        isinstance(rows, list)
        and len(rows) == 3
        and task["validated_motion_stage_count"] == 3
        and task["stage_names"] == ORDER
        and task["trajectory_validation_passed"] is True
        and task["conditioning_metrics_valid"] is True,
        "incomplete validation",
    )
    for name, r in zip(ORDER, rows, strict=True):
        _check(
            type(r) is dict
            and set(r) == {"name", "cost", "length_rad", "clearance_m"}
            and r["name"] == name
            and _number(r["length_rad"])
            and _number(r["cost"])
            and r["cost"] >= r["length_rad"],
            "invalid stage evidence",
        )

    # Only the aggregate payload is rounded to six decimal places.
    def matches(key, value):
        _check(_number(task[key]) and abs(task[key] - value) <= 0.500001e-6, f"{key} mismatch")

    matches("conditioning_joint_path_length_l2_rad", sum(r["length_rad"] for r in rows))
    matches("conditioning_integrated_cost", sum(r["cost"] for r in rows))
    clearance = [r["clearance_m"] for r in rows]
    if task["scene_object_count"] > 0:
        _check(all(_number(v) for v in clearance), "missing clearance")
        matches("minimum_clearance_m", min(clearance))
    else:
        _check(
            task["scene_object_count"] == 0
            and all(v is None for v in clearance)
            and task["minimum_clearance_m"] is None,
            "unexpected clearance",
        )
    return rows
