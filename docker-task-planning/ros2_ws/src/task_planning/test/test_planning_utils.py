import unittest

from task_planning.planning_utils import (
    BIN_POSITIONS,
    choose_candidate,
    grasp_height,
    is_ignored,
)


class PlanningUtilsTests(unittest.TestCase):
    def test_colors_map_to_the_correct_bins(self):
        self.assertEqual(BIN_POSITIONS["red"], (-0.4, 0.45))
        self.assertEqual(BIN_POSITIONS["blue"], (0.4, 0.45))

    def test_candidate_selection_skips_recently_processed_targets(self):
        detections = {
            "red": [(-0.1, 0.4, 0.05), (0.15, 0.4, 0.05)],
            "blue": [(0.05, 0.4, 0.05)],
        }
        selected = choose_candidate(
            detections,
            [("red", -0.1, 0.4)],
            ignore_radius=0.045,
        )
        self.assertEqual(selected, ("blue", (0.05, 0.4, 0.05)))

    def test_ignore_radius_is_color_specific(self):
        ignored = [("red", 0.1, 0.2)]
        self.assertTrue(is_ignored("red", 0.12, 0.2, ignored, 0.03))
        self.assertFalse(is_ignored("blue", 0.12, 0.2, ignored, 0.03))

    def test_grasp_height_uses_offset_and_table_clearance(self):
        self.assertAlmostEqual(grasp_height(0.08, 0.025, 0.01), 0.055)
        self.assertAlmostEqual(grasp_height(0.02, 0.025, 0.01), 0.01)


if __name__ == "__main__":
    unittest.main()
