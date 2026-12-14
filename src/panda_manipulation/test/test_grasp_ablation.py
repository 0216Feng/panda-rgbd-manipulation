import json
from pathlib import Path
import tempfile
import unittest

from panda_manipulation.grasp_ablation import (
    candidate_sets_from_payloads,
    extract_result_payloads,
    run_score_ablation,
    selected_profile_summary,
    write_ablation_csv,
    write_ablation_markdown,
    write_ablation_svg,
)


def candidate(yaw, margin, isotropy, path, clearance=0.05):
    return {
        "yaw_offset_deg": yaw,
        "feasible": True,
        "score": 1.0,
        "cartesian_fraction": 1.0,
        "joint_limit_margin": margin,
        "translational_manipulability": 0.02,
        "translational_isotropy": isotropy,
        "minimum_singular_value": 0.1,
        "minimum_obstacle_clearance_m": clearance,
        "minimum_obstacle_clearance_robot_link": "panda_link7",
        "minimum_obstacle_clearance_world_object": "obstacle",
        "minimum_scene_clearance_m": 0.02,
        "minimum_scene_clearance_robot_link": "panda_leftfinger",
        "minimum_scene_clearance_world_object": "table",
        "joint_path_length_rad": path,
        "max_joint_step_rad": 0.2,
        "joint_path_tortuosity": 1.2,
        "planning_time_s": 0.5,
        "place_endpoint_valid": True,
        "loaded_path_valid": True,
    }


class GraspAblationTests(unittest.TestCase):
    def test_extracts_payload_from_ros_log_text(self):
        payload = {"grasp_candidate_prevalidation_results": []}
        text = "[node] [INFO] result: " + json.dumps(payload)
        self.assertEqual(extract_result_payloads(text), [payload])

    def test_candidate_set_number_ignores_empty_waiting_payloads(self):
        good = candidate(0.0, 0.2, 0.3, 1.0)
        sets = candidate_sets_from_payloads(
            [
                {"grasp_candidate_prevalidation_results": []},
                {"grasp_candidate_prevalidation_results": [good]},
            ]
        )
        self.assertEqual(sets[0]["candidate_set"], "trial_001_round_01")

    def test_filters_failed_and_endpoint_invalid_candidates(self):
        good = candidate(0.0, 0.2, 0.3, 1.0)
        failed = dict(candidate(90.0, 0.3, 0.4, 1.0), feasible=False)
        invalid = dict(candidate(-90.0, 0.3, 0.4, 1.0), loaded_path_valid=False)
        sets = candidate_sets_from_payloads(
            [{"grasp_candidate_prevalidation_results": [good, failed, invalid]}]
        )
        self.assertEqual(len(sets), 1)
        self.assertEqual(sets[0]["candidates"], [good])

    def test_benchmark_ids_keep_failed_trial_gaps(self):
        good = candidate(0.0, 0.2, 0.3, 1.0)
        sets = candidate_sets_from_payloads([
            {"trial": 1, "grasp_candidate_prevalidation_results": []},
            {"trial": 3, "grasp_candidate_prevalidation_results": [good]},
            {"trial": 6, "grasp_candidate_prevalidation_results": [good]},
        ], preserve_trial_ids=True)
        self.assertEqual([row["candidate_set"] for row in sets],
                         ["trial_003_round_01", "trial_006_round_01"])

    def test_benchmark_ids_reject_ambiguous_trial_inventory(self):
        for value in (None, 0, True, "2", 1):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "unique positive trial IDs"):
                candidate_sets_from_payloads([{"trial": 1}, {"trial": value}], preserve_trial_ids=True)

    def test_full_profile_can_change_legacy_selection(self):
        sets = [{
            "candidate_set": "fixed",
            "candidates": [
                candidate(0.0, 0.1, 0.05, 1.0),
                candidate(90.0, 0.8, 0.8, 1.4),
            ],
        }]
        rows = run_score_ablation(sets)
        selected = {
            row["profile"]: row["yaw_offset_deg"]
            for row in rows
            if row["selected"]
        }
        self.assertEqual(selected["legacy"], 0.0)
        self.assertEqual(selected["full"], 90.0)
        full_summary = selected_profile_summary(rows)["full"]
        self.assertEqual(full_summary["candidate_sets"], 1)
        self.assertAlmostEqual(
            full_summary["mean_minimum_obstacle_clearance_m"], 0.05
        )
        self.assertAlmostEqual(full_summary["mean_max_joint_step_rad"], 0.2)
        self.assertAlmostEqual(full_summary["mean_joint_path_tortuosity"], 1.2)

    def test_report_writers_create_all_artifacts(self):
        rows = run_score_ablation(
            [{"candidate_set": "fixed", "candidates": [candidate(0, 0.5, 0.4, 1.0)]}]
        )
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            write_ablation_csv(root / "report.csv", rows)
            write_ablation_markdown(root / "report.md", rows)
            write_ablation_svg(root / "report.svg", rows)
            self.assertIn("candidate_set", (root / "report.csv").read_text())
            markdown = (root / "report.md").read_text()
            self.assertIn("Score Ablation", markdown)
            self.assertIn("Max joint step", markdown)
            svg = (root / "report.svg").read_text()
            self.assertIn("<svg", svg)
            self.assertIn("Max joint step", svg)


if __name__ == "__main__":
    unittest.main()
