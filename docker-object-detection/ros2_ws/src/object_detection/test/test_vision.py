import unittest

import cv2
import numpy as np

from object_detection.vision import (
    build_color_masks,
    camera_to_world,
    component_centers,
    inside_sorting_workspace,
    pixel_to_camera,
    valid_depth_median,
)


class VisionTests(unittest.TestCase):
    def test_detects_red_and_blue_components(self):
        image = np.zeros((100, 120, 3), dtype=np.uint8)
        cv2.circle(image, (25, 30), 10, (255, 0, 0), -1)
        cv2.rectangle(image, (70, 50), (100, 80), (0, 0, 255), -1)

        red_mask, blue_mask = build_color_masks(image)

        red = component_centers(red_mask, min_area=30)
        blue = component_centers(blue_mask, min_area=30)
        self.assertEqual(len(red), 1)
        self.assertEqual(len(blue), 1)
        self.assertAlmostEqual(red[0][0], 25.0, delta=1.0)
        self.assertAlmostEqual(blue[0][0], 85.0, delta=1.0)

    def test_pixel_depth_and_extrinsics_transform_to_world(self):
        point_camera = pixel_to_camera(
            60.0,
            20.0,
            2.0,
            [100.0, 0.0, 50.0, 0.0, 100.0, 40.0, 0.0, 0.0, 1.0],
        )
        point_world = camera_to_world(
            point_camera,
            (0.1, 0.2, 0.3),
            (0.0, 0.0, 0.0, 1.0),
        )
        np.testing.assert_allclose(point_world, (0.3, -0.2, 2.3), atol=1e-8)

    def test_camera_transform_normalizes_quaternion(self):
        half_sqrt = np.sqrt(0.5)
        point_world = camera_to_world(
            (1.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, half_sqrt * 2.0, half_sqrt * 2.0),
        )
        np.testing.assert_allclose(point_world, (0.0, 1.0, 0.0), atol=1e-8)

    def test_invalid_depth_samples_are_ignored(self):
        self.assertEqual(valid_depth_median([np.nan, 0.0, 1.0, 3.0]), 2.0)
        self.assertIsNone(valid_depth_median([np.nan, 0.0, -1.0]))

    def test_invalid_intrinsics_and_zero_quaternion_are_rejected(self):
        with self.assertRaises(ValueError):
            pixel_to_camera(0.0, 0.0, 1.0, [0.0, 0.0, 0.0, 0.0, 1.0])
        with self.assertRaises(ValueError):
            camera_to_world((1.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0, 0, 0, 0))

    def test_workspace_filter_matches_search_area(self):
        # Innerhalb des Suchbereichs: x in [-0.25, 0.25], y in [0.20, 0.80], z in [0.005, 0.15]
        self.assertTrue(
            inside_sorting_workspace(
                0.20, 0.45, 0.05, -0.25, 0.25, 0.20, 0.80, 0.005, 0.15
            )
        )
        # Im rechten Behälter (x > 0.25) -> ausgeschlossen
        self.assertFalse(
            inside_sorting_workspace(
                0.40, 0.45, 0.05, -0.25, 0.25, 0.20, 0.80, 0.005, 0.15
            )
        )
        # Hinter der Roboterbasis / außerhalb des y-Suchbereichs -> ausgeschlossen
        self.assertFalse(
            inside_sorting_workspace(
                0.0, 0.10, 0.05, -0.25, 0.25, 0.20, 0.80, 0.005, 0.15
            )
        )
        self.assertFalse(
            inside_sorting_workspace(
                0.0, 0.90, 0.05, -0.25, 0.25, 0.20, 0.80, 0.005, 0.15
            )
        )
        # Boden unter dem Tisch oder zu weit über dem Tisch -> ausgeschlossen
        self.assertFalse(
            inside_sorting_workspace(
                0.10, 0.45, -0.70, -0.25, 0.25, 0.20, 0.80, 0.005, 0.15
            )
        )
        self.assertFalse(
            inside_sorting_workspace(
                0.10, 0.45, 0.20, -0.25, 0.25, 0.20, 0.80, 0.005, 0.15
            )
        )


if __name__ == "__main__":
    unittest.main()
