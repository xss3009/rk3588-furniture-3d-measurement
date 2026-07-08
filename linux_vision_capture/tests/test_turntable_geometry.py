from pathlib import Path
import sys
import math
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from turntable_scan import (
    crop_circular_platform,
    inverse_turntable_rotation,
    process_capture_geometry,
)


class TurntableGeometryTests(unittest.TestCase):
    def test_crop_circular_platform_keeps_points_inside_radius_and_height(self):
        points = np.array(
            [
                [0.0, 10.0, 0.0],
                [44.9, 20.0, 0.0],
                [45.1, 20.0, 0.0],
                [0.0, -6.0, 0.0],
                [0.0, 60.0, 0.0],
            ],
            dtype=float,
        )

        cropped = crop_circular_platform(
            points,
            center_xz=(0.0, 0.0),
            radius_mm=50.0,
            margin_mm=5.0,
            min_height_mm=0.0,
            max_height_mm=50.0,
        )

        np.testing.assert_allclose(
            cropped,
            np.array([[0.0, 10.0, 0.0], [44.9, 20.0, 0.0]], dtype=float),
        )

    def test_crop_circular_platform_disabled_keeps_camera_depth_points(self):
        points = np.array(
            [
                [-405.0, 310.0, 738.0],
                [8.0, 319.0, 782.0],
                [468.0, 352.0, 837.0],
            ],
            dtype=float,
        )

        cropped = crop_circular_platform(
            points,
            center_xz=(0.0, 0.0),
            radius_mm=0.0,
            margin_mm=5.0,
        )

        np.testing.assert_allclose(cropped, points)

    def test_inverse_turntable_rotation_maps_captured_frame_to_zero_frame(self):
        zero_frame_point = np.array([[10.0, 5.0, 0.0]], dtype=float)
        angle = 90.0
        capture_frame_point = inverse_turntable_rotation(
            zero_frame_point,
            angle_deg=-angle,
            center_xz=(0.0, 0.0),
        )

        restored = inverse_turntable_rotation(
            capture_frame_point,
            angle_deg=angle,
            center_xz=(0.0, 0.0),
        )

        np.testing.assert_allclose(restored, zero_frame_point, atol=1e-9)

    def test_four_angle_merge_keeps_platform_object_and_rejects_outside_points(self):
        base_points = np.array(
            [
                [18.0, 9.0, -6.0],
                [25.0, 14.0, 8.0],
                [21.0, 12.0, -2.0],
                [23.0, 10.0, 5.0],
            ],
            dtype=float,
        )
        outside_points = np.array(
            [
                [52.0, 11.0, 0.0],
                [0.0, 15.0, -60.0],
            ],
            dtype=float,
        )

        merged = []
        for angle in (0.0, 90.0, 180.0, 270.0):
            capture_points = inverse_turntable_rotation(
                base_points,
                angle_deg=angle,
                center_xz=(0.0, 0.0),
            )
            capture_points = np.vstack([capture_points, outside_points])
            processed_points = process_capture_geometry(
                capture_points,
                angle_deg=angle,
                center_xz=(0.0, 0.0),
                radius_mm=50.0,
                margin_mm=5.0,
                min_height_mm=0.0,
                max_height_mm=50.0,
                voxel_mm=0.0,
                neighbors=0,
            )
            merged.append(processed_points)

        merged_points = np.vstack(merged)
        mins = merged_points.min(axis=0)
        maxs = merged_points.max(axis=0)

        np.testing.assert_allclose(mins, np.array([18.0, 9.0, -6.0], dtype=float), atol=1e-9)
        np.testing.assert_allclose(maxs, np.array([25.0, 14.0, 8.0], dtype=float), atol=1e-9)
        self.assertEqual(len(merged_points), 16)


if __name__ == "__main__":
    unittest.main()
