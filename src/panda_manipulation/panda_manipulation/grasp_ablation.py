"""Offline ablation reports for grasp-candidate score profiles."""

from __future__ import annotations

import csv
import html
import json
from pathlib import Path
from statistics import mean
from typing import Dict, Iterable, List, Mapping, Sequence

from .grasp_scoring import GRASP_SCORE_PROFILES, rank_grasp_candidates


REPORT_FIELDS = (
    "candidate_set",
    "profile",
    "rank",
    "selected",
    "yaw_offset_deg",
    "cartesian_fraction",
    "joint_limit_margin",
    "translational_manipulability",
    "translational_isotropy",
    "minimum_singular_value",
    "minimum_obstacle_clearance_m",
    "minimum_obstacle_clearance_robot_link",
    "minimum_obstacle_clearance_world_object",
    "minimum_scene_clearance_m",
    "minimum_scene_clearance_robot_link",
    "minimum_scene_clearance_world_object",
    "joint_path_length_rad",
    "max_joint_step_rad",
    "joint_path_tortuosity",
    "planning_time_s",
    "score",
)


def extract_result_payloads(text: str) -> List[Dict[str, object]]:
    """Extract pick result JSON from plain JSON, ROS echo, or launch logs."""
    decoder = json.JSONDecoder()
    payloads: List[Dict[str, object]] = []
    offset = 0
    while True:
        start = text.find("{", offset)
        if start < 0:
            break
        try:
            value, end = decoder.raw_decode(text, start)
        except json.JSONDecodeError:
            offset = start + 1
            continue
        offset = end
        if isinstance(value, dict) and (
            "grasp_candidate_prevalidation_results" in value
            or "grasp_candidate_prevalidation_history" in value
        ):
            payloads.append(value)
    return payloads


def candidate_sets_from_payloads(
    payloads: Sequence[Mapping[str, object]],
    *,
    preserve_trial_ids: bool = False,
) -> List[Dict[str, object]]:
    """Group strict-feasible candidate telemetry by trial and search round."""
    grouped: Dict[str, List[Dict[str, object]]] = {}
    candidate_trial_index = 0
    seen_trial_ids = set()
    for payload in payloads:
        if preserve_trial_ids:
            trial_id = payload.get("trial")
            if type(trial_id) is not int or trial_id < 1 or trial_id in seen_trial_ids:
                raise ValueError("expected unique positive trial IDs from one benchmark matrix")
            seen_trial_ids.add(trial_id)
        current_round = int(payload.get("grasp_candidate_prevalidation_round", 1))
        accepted_by_round: Dict[int, List[Dict[str, object]]] = {}
        collections = (
            payload.get("grasp_candidate_prevalidation_history", []),
            payload.get("grasp_candidate_prevalidation_results", []),
        )
        for collection in collections:
            if not isinstance(collection, list):
                continue
            for candidate in collection:
                if not isinstance(candidate, dict) or "score" not in candidate:
                    continue
                if not bool(candidate.get("feasible")):
                    continue
                if candidate.get("place_endpoint_valid") is False:
                    continue
                if candidate.get("loaded_path_valid") is False:
                    continue
                round_index = int(candidate.get("round", current_round))
                accepted_by_round.setdefault(round_index, []).append(dict(candidate))
        if not accepted_by_round:
            continue
        candidate_trial_index += 1
        trial_index = trial_id if preserve_trial_ids else candidate_trial_index
        for round_index, candidates in accepted_by_round.items():
            key = f"trial_{trial_index:03d}_round_{round_index:02d}"
            grouped.setdefault(key, []).extend(candidates)
    return [
        {"candidate_set": key, "candidates": candidates}
        for key, candidates in sorted(grouped.items())
        if candidates
    ]


def run_score_ablation(
    candidate_sets: Iterable[Mapping[str, object]],
    profiles: Sequence[str] = tuple(GRASP_SCORE_PROFILES),
) -> List[Dict[str, object]]:
    """Rank each fixed candidate set under every requested score profile."""
    rows: List[Dict[str, object]] = []
    for candidate_set in candidate_sets:
        name = str(candidate_set["candidate_set"])
        candidates = candidate_set["candidates"]
        for profile in profiles:
            ranked = rank_grasp_candidates(candidates, profile)
            for row in ranked:
                rows.append(
                    {
                        "candidate_set": name,
                        "profile": profile,
                        "rank": int(row["rank"]),
                        "selected": int(row["rank"]) == 1,
                        "yaw_offset_deg": float(row.get("yaw_offset_deg", 0.0)),
                        "cartesian_fraction": float(
                            row.get("cartesian_fraction", 0.0)
                        ),
                        "joint_limit_margin": float(
                            row.get("joint_limit_margin", 0.0)
                        ),
                        "translational_manipulability": float(
                            row.get("translational_manipulability", 0.0)
                        ),
                        "translational_isotropy": float(
                            row.get("translational_isotropy", 0.0)
                        ),
                        "minimum_singular_value": float(
                            row.get("minimum_singular_value", 0.0)
                        ),
                        "minimum_obstacle_clearance_m": float(
                            row.get("minimum_obstacle_clearance_m", 0.0)
                        ),
                        "minimum_obstacle_clearance_robot_link": str(
                            row.get("minimum_obstacle_clearance_robot_link", "")
                        ),
                        "minimum_obstacle_clearance_world_object": str(
                            row.get("minimum_obstacle_clearance_world_object", "")
                        ),
                        "minimum_scene_clearance_m": float(
                            row.get("minimum_scene_clearance_m", 0.0)
                        ),
                        "minimum_scene_clearance_robot_link": str(
                            row.get("minimum_scene_clearance_robot_link", "")
                        ),
                        "minimum_scene_clearance_world_object": str(
                            row.get("minimum_scene_clearance_world_object", "")
                        ),
                        "joint_path_length_rad": float(
                            row.get("joint_path_length_rad", 0.0)
                        ),
                        "max_joint_step_rad": float(
                            row.get("max_joint_step_rad", 0.0)
                        ),
                        "joint_path_tortuosity": float(
                            row.get("joint_path_tortuosity", 0.0)
                        ),
                        "planning_time_s": float(
                            row.get("planning_time_s", 0.0)
                        ),
                        "score": float(row["ablation_score"]),
                    }
                )
    return rows


def selected_profile_summary(rows: Sequence[Mapping[str, object]]):
    """Aggregate metrics for rank-one candidates in each profile."""
    selected = [row for row in rows if bool(row["selected"])]
    summary = {}
    for profile in GRASP_SCORE_PROFILES:
        profile_rows = [row for row in selected if row["profile"] == profile]
        if not profile_rows:
            continue
        summary[profile] = {
            "candidate_sets": len(profile_rows),
            "mean_joint_limit_margin": mean(
                float(row["joint_limit_margin"]) for row in profile_rows
            ),
            "mean_translational_isotropy": mean(
                float(row["translational_isotropy"]) for row in profile_rows
            ),
            "mean_minimum_obstacle_clearance_m": mean(
                float(row["minimum_obstacle_clearance_m"])
                for row in profile_rows
            ),
            "mean_joint_path_length_rad": mean(
                float(row["joint_path_length_rad"]) for row in profile_rows
            ),
            "mean_max_joint_step_rad": mean(
                float(row["max_joint_step_rad"]) for row in profile_rows
            ),
            "mean_joint_path_tortuosity": mean(
                float(row["joint_path_tortuosity"]) for row in profile_rows
            ),
        }
    return summary


def write_ablation_csv(path: Path, rows: Sequence[Mapping[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=REPORT_FIELDS)
        writer.writeheader()
        writer.writerows({key: row.get(key, "") for key in REPORT_FIELDS} for row in rows)


def write_ablation_markdown(path: Path, rows: Sequence[Mapping[str, object]]) -> None:
    selected = [row for row in rows if bool(row["selected"])]
    summary = selected_profile_summary(rows)
    legacy = {
        row["candidate_set"]: row["yaw_offset_deg"]
        for row in selected
        if row["profile"] == "legacy"
    }
    full = {
        row["candidate_set"]: row["yaw_offset_deg"]
        for row in selected
        if row["profile"] == "full"
    }
    changed = sum(
        legacy.get(name) != yaw for name, yaw in full.items() if name in legacy
    )
    lines = [
        "# Grasp Candidate Score Ablation",
        "",
        f"- Fixed candidate sets: {len(set(row['candidate_set'] for row in rows))}",
        f"- Profiles: {', '.join(summary)}",
        f"- Full-profile selections changed from legacy: {changed}",
        "",
        "Only candidates that passed collision-aware OMPL/Cartesian validation and "
        "enabled endpoint gates are ranked. This is an offline policy comparison; "
        "it does not claim additional physical trials.",
        "",
        "## Selected Candidate Means",
        "",
        "| Profile | Sets | Joint-limit margin | Translational isotropy | Min obstacle clearance (m) | Path length (rad) | Max joint step (rad) | Tortuosity |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for profile, values in summary.items():
        lines.append(
            f"| {profile} | {values['candidate_sets']} | "
            f"{values['mean_joint_limit_margin']:.4f} | "
            f"{values['mean_translational_isotropy']:.4f} | "
            f"{values['mean_minimum_obstacle_clearance_m']:.4f} | "
            f"{values['mean_joint_path_length_rad']:.4f} | "
            f"{values['mean_max_joint_step_rad']:.4f} | "
            f"{values['mean_joint_path_tortuosity']:.4f} |"
        )
    lines.extend(
        [
            "",
            "## Rank-One Selections",
            "",
            "| Candidate set | Profile | Yaw (deg) | Score | Margin | Isotropy | Clearance (m) | Closest pair | Path (rad) | Max step (rad) | Tortuosity |",
            "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |",
        ]
    )
    for row in selected:
        lines.append(
            f"| {row['candidate_set']} | {row['profile']} | "
            f"{float(row['yaw_offset_deg']):.1f} | {float(row['score']):.3f} | "
            f"{float(row['joint_limit_margin']):.4f} | "
            f"{float(row['translational_isotropy']):.4f} | "
            f"{float(row['minimum_obstacle_clearance_m']):.4f} | "
            f"{row['minimum_obstacle_clearance_robot_link']} / "
            f"{row['minimum_obstacle_clearance_world_object']} | "
            f"{float(row['joint_path_length_rad']):.4f} | "
            f"{float(row['max_joint_step_rad']):.4f} | "
            f"{float(row['joint_path_tortuosity']):.4f} |"
        )
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_ablation_svg(path: Path, rows: Sequence[Mapping[str, object]]) -> None:
    summary = selected_profile_summary(rows)
    profiles = list(summary)
    width, height = 1560, 480
    colors = {"legacy": "#64748b", "joint_margin": "#0f766e", "full": "#2563eb"}
    metrics = (
        ("mean_joint_limit_margin", "Joint-limit margin", 1.0),
        ("mean_translational_isotropy", "Translational isotropy", 1.0),
        ("mean_minimum_obstacle_clearance_m", "Min obstacle clearance (m)", None),
        ("mean_joint_path_length_rad", "Joint path length (rad)", None),
        ("mean_max_joint_step_rad", "Max joint step (rad)", None),
    )
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        '<text x="40" y="44" font-family="sans-serif" font-size="24" font-weight="700" fill="#111827">Grasp candidate score ablation</text>',
        '<text x="40" y="70" font-family="sans-serif" font-size="13" fill="#475569">Rank-one means over fixed collision-prevalidated candidate sets</text>',
    ]
    panel_width = 270
    for metric_index, (key, label, fixed_max) in enumerate(metrics):
        x0 = 40 + metric_index * 305
        parts.append(
            f'<text x="{x0}" y="112" font-family="sans-serif" font-size="15" font-weight="600" fill="#1f2937">{html.escape(label)}</text>'
        )
        values = [float(summary[p][key]) for p in profiles]
        maximum = fixed_max or max(values + [1e-9]) * 1.1
        for index, profile in enumerate(profiles):
            value = float(summary[profile][key])
            y = 140 + index * 82
            bar_width = max(1.0, panel_width * value / maximum)
            parts.extend(
                [
                    f'<text x="{x0}" y="{y}" font-family="sans-serif" font-size="12" fill="#334155">{html.escape(profile)}</text>',
                    f'<rect x="{x0}" y="{y + 10}" width="{panel_width}" height="24" rx="3" fill="#e2e8f0"/>',
                    f'<rect x="{x0}" y="{y + 10}" width="{bar_width:.2f}" height="24" rx="3" fill="{colors.get(profile, "#334155")}"/>',
                    f'<text x="{x0 + 6}" y="{y + 27}" font-family="monospace" font-size="12" fill="#0f172a">{value:.4f}</text>',
                ]
            )
    parts.append("</svg>")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(parts) + "\n", encoding="utf-8")
