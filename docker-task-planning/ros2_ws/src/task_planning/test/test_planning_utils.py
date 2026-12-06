import unittest

from task_planning.planning_utils import (
    BIN_POSITIONS,
    BIN_SLOT_OFFSETS,
    HOME_POSITION,
    WORKCELL_TRANSIT_POSITION,
    build_pick_steps,
    build_place_steps,
    build_retreat_steps,
    choose_candidate,
    grasp_height,
    is_ignored,
)


class PlanningUtilsTests(unittest.TestCase):
    def test_colors_map_to_the_correct_bins(self):
        self.assertEqual(BIN_POSITIONS["red"], (-0.40, 0.45))
        self.assertEqual(BIN_POSITIONS["blue"], (0.40, 0.45))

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

    def test_pick_and_place_steps_use_safe_transit_and_return_home(self):
        pick = build_pick_steps(
            0.10, 0.50, 0.06, approach_height=0.30, grasp_offset=0.025, minimum_grasp_height=0.01
        )
        self.assertEqual(pick[0], ("gripper", 0.085))
        self.assertEqual(pick[1], ("move", (0.10, 0.50, 0.30)))
        self.assertAlmostEqual(pick[2][1][2], 0.035)
        self.assertEqual(pick[3], ("gripper", 0.0))

        place = build_place_steps(0.10, 0.50, "red", clearance_height=0.35, drop_height=0.20)
        red_drop_position = (
            BIN_POSITIONS["red"][0] + BIN_SLOT_OFFSETS[0][0],
            BIN_POSITIONS["red"][1] + BIN_SLOT_OFFSETS[0][1],
        )
        # Vor der Rückkehr zur Ausgangsposition über den Behälter und den Transitwegpunkt anheben
        self.assertEqual(place[0], ("move", (0.10, 0.50, 0.35)))
        self.assertEqual(place[1], ("move", (*WORKCELL_TRANSIT_POSITION, 0.35)))
        self.assertEqual(place[2], ("move", (*red_drop_position, 0.35)))
        self.assertEqual(place[3], ("move", (*red_drop_position, 0.20)))
        self.assertEqual(place[4], ("gripper", 0.085))
        self.assertEqual(place[5], ("move", (*red_drop_position, 0.35)))
        self.assertEqual(place[6], ("move", (*WORKCELL_TRANSIT_POSITION, 0.35)))
        self.assertEqual(place[7], ("move", HOME_POSITION))

    def test_each_color_uses_four_distinct_drop_positions_inside_its_bin(self):
        for color, (bin_x, bin_y) in BIN_POSITIONS.items():
            positions = []
            for placement_index in range(len(BIN_SLOT_OFFSETS)):
                steps = build_place_steps(
                    0.0,
                    0.5,
                    color,
                    clearance_height=0.35,
                    drop_height=0.20,
                    placement_index=placement_index,
                )
                positions.append(steps[3][1][:2])

            self.assertEqual(len(set(positions)), 4)
            for x, y in positions:
                self.assertLessEqual(abs(x - bin_x), 0.14)
                self.assertLessEqual(abs(y - bin_y), 0.19)

    def test_placement_index_wraps_around_for_more_than_four_objects(self):
        first = build_place_steps(0.0, 0.5, "red", 0.35, 0.20, placement_index=0)
        fifth = build_place_steps(0.0, 0.5, "red", 0.35, 0.20, placement_index=4)
        self.assertEqual(first[3], fifth[3])

    def test_retreat_steps_return_home_via_transit(self):
        retreat = build_retreat_steps(0.10, 0.50, approach_height=0.30, clearance_height=0.35)
        self.assertEqual(
            retreat,
            [
                ("move", (0.10, 0.50, 0.30)),
                ("move", (0.10, 0.50, 0.35)),
                ("move", (*WORKCELL_TRANSIT_POSITION, 0.35)),
                ("move", HOME_POSITION),
            ],
        )


if __name__ == "__main__":
    unittest.main()
