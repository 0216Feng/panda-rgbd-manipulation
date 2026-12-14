import unittest

from panda_manipulation.grasp_scoring import (
    grasp_score_components,
    rank_grasp_candidates,
    score_grasp_candidate,
)


class GraspScoringTests(unittest.TestCase):
    def test_components_are_bounded_and_costs_are_nonnegative(self):
        components = grasp_score_components(
            {
                "cartesian_fraction": 1.2,
                "joint_limit_margin": -0.1,
                "translational_isotropy": 1.4,
                "minimum_obstacle_clearance_m": 0.2,
                "scene_clearance_reference_m": 0.1,
                "joint_path_length_rad": -2.0,
                "planning_time_s": -1.0,
                "yaw_offset_deg": -45.0,
            }
        )
        self.assertEqual(components["cartesian_fraction"], 1.0)
        self.assertEqual(components["joint_limit_margin"], 0.0)
        self.assertEqual(components["translational_isotropy"], 1.0)
        self.assertEqual(components["normalized_obstacle_clearance"], 1.0)
        self.assertEqual(components["joint_path_length_rad"], 0.0)
        self.assertEqual(components["planning_time_s"], 0.0)
        self.assertEqual(components["absolute_yaw_offset_deg"], 45.0)

    def test_ablation_profiles_isolate_new_safety_terms(self):
        candidate = {
            "cartesian_fraction": 1.0,
            "joint_limit_margin": 0.4,
            "translational_isotropy": 0.3,
            "joint_path_length_rad": 2.0,
            "planning_time_s": 1.0,
            "yaw_offset_deg": 0.0,
        }
        legacy = score_grasp_candidate(candidate, "legacy")
        joint_margin = score_grasp_candidate(candidate, "joint_margin")
        full = score_grasp_candidate(candidate, "full")
        self.assertAlmostEqual(joint_margin - legacy, 2.0)
        self.assertAlmostEqual(full - joint_margin, 3.0)

    def test_full_profile_rewards_clearance_without_changing_legacy(self):
        near = {
            "cartesian_fraction": 1.0,
            "minimum_obstacle_clearance_m": 0.01,
            "scene_clearance_reference_m": 0.10,
        }
        far = dict(near, minimum_obstacle_clearance_m=0.08)
        self.assertAlmostEqual(
            score_grasp_candidate(near, "legacy"),
            score_grasp_candidate(far, "legacy"),
        )
        self.assertGreater(
            score_grasp_candidate(far, "full"),
            score_grasp_candidate(near, "full"),
        )

    def test_ranking_is_deterministic_for_equal_scores(self):
        candidates = [
            {"yaw_offset_deg": 90.0},
            {"yaw_offset_deg": 0.0},
            {"yaw_offset_deg": -90.0},
        ]
        rows = rank_grasp_candidates(candidates)
        self.assertEqual([row["candidate_index"] for row in rows], [1, 0, 2])

    def test_unknown_profile_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "unknown grasp score profile"):
            score_grasp_candidate({}, "missing")


if __name__ == "__main__":
    unittest.main()
