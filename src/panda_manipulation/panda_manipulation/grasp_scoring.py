"""Explainable score profiles for collision-prevalidated grasp candidates."""

from __future__ import annotations

from typing import Dict, Iterable, List, Mapping


GRASP_SCORE_PROFILES = {
    "legacy": {
        "cartesian_fraction": 100.0,
        "joint_limit_margin": 0.0,
        "translational_isotropy": 0.0,
        "normalized_obstacle_clearance": 0.0,
        "joint_path_length_rad": -0.5,
        "planning_time_s": -0.1,
        "absolute_yaw_offset_deg": -0.001,
    },
    "joint_margin": {
        "cartesian_fraction": 100.0,
        "joint_limit_margin": 5.0,
        "translational_isotropy": 0.0,
        "normalized_obstacle_clearance": 0.0,
        "joint_path_length_rad": -0.5,
        "planning_time_s": -0.1,
        "absolute_yaw_offset_deg": -0.001,
    },
    "full": {
        "cartesian_fraction": 100.0,
        "joint_limit_margin": 5.0,
        "translational_isotropy": 10.0,
        "normalized_obstacle_clearance": 10.0,
        "joint_path_length_rad": -0.5,
        "planning_time_s": -0.1,
        "absolute_yaw_offset_deg": -0.001,
    },
}


def grasp_score_components(candidate: Mapping[str, object]) -> Dict[str, float]:
    """Normalize raw candidate telemetry into bounded scoring components."""
    clearance_reference = max(
        1e-6, float(candidate.get("scene_clearance_reference_m", 0.2))
    )
    return {
        "cartesian_fraction": max(
            0.0, min(1.0, float(candidate.get("cartesian_fraction", 0.0)))
        ),
        "joint_limit_margin": max(
            0.0, min(1.0, float(candidate.get("joint_limit_margin", 0.0)))
        ),
        "translational_isotropy": max(
            0.0, min(1.0, float(candidate.get("translational_isotropy", 0.0)))
        ),
        "normalized_obstacle_clearance": max(
            0.0,
            min(
                1.0,
                float(
                    candidate.get(
                        "minimum_obstacle_clearance_m",
                        candidate.get("minimum_scene_clearance_m", 0.0),
                    )
                )
                / clearance_reference,
            ),
        ),
        "joint_path_length_rad": max(
            0.0, float(candidate.get("joint_path_length_rad", 0.0))
        ),
        "planning_time_s": max(
            0.0, float(candidate.get("planning_time_s", 0.0))
        ),
        "absolute_yaw_offset_deg": abs(
            float(candidate.get("yaw_offset_deg", 0.0))
        ),
    }


def score_grasp_candidate(
    candidate: Mapping[str, object],
    profile: str = "full",
) -> float:
    """Score one candidate under a named, versioned ablation profile."""
    if profile not in GRASP_SCORE_PROFILES:
        raise ValueError(f"unknown grasp score profile: {profile}")
    components = grasp_score_components(candidate)
    weights = GRASP_SCORE_PROFILES[profile]
    return sum(components[name] * weight for name, weight in weights.items())


def rank_grasp_candidates(
    candidates: Iterable[Mapping[str, object]],
    profile: str = "full",
) -> List[Dict[str, object]]:
    """Return deterministic best-first candidate rows for offline analysis."""
    rows = []
    for index, candidate in enumerate(candidates):
        row = dict(candidate)
        row["candidate_index"] = index
        row["ablation_profile"] = profile
        row["ablation_score"] = score_grasp_candidate(candidate, profile)
        rows.append(row)
    rows.sort(
        key=lambda row: (
            -float(row["ablation_score"]),
            abs(float(row.get("yaw_offset_deg", 0.0))),
            int(row["candidate_index"]),
        )
    )
    for rank, row in enumerate(rows, start=1):
        row["rank"] = rank
    return rows
