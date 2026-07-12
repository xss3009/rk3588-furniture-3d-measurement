from pathlib import Path
import sys
import math
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from turntable_scan import (
    build_arg_parser,
    crop_cylindrical_roi,
    crop_circular_platform,
    inverse_turntable_rotation,
    main,
    process_capture,
    process_capture_geometry,
    rotate_points_about_axis,
)


class TurntableGeometryTests(unittest.TestCase):
    def test_main_reports_empty_roi_before_open3d_reduction(self):
        outside = np.array([[1000.0, 1000.0, 1000.0]], dtype=float)

        with mock.patch("turntable_scan.read_points", return_value=(outside, None)):
            with self.assertRaisesRegex(ValueError, "ROI kept zero points"):
                main(
                    [
                        "--capture",
                        "0=capture.ply",
                        "--axis-point-mm",
                        "0,0,0",
                        "--axis-direction",
                        "0,1,0",
                        "--radius-mm",
                        "125",
                        "--min-height-mm",
                        "2",
                        "--max-height-mm",
                        "400",
                    ]
                )

    def test_main_rejects_failed_ply_write(self):
        point = np.array([[0.0, 10.0, 0.0]], dtype=float)
        fake_open3d = mock.Mock()
        fake_open3d.io.write_point_cloud.return_value = False

        with mock.patch("turntable_scan.read_points", return_value=(point, None)), mock.patch(
            "turntable_scan.process_capture_geometry", return_value=point
        ), mock.patch("turntable_scan.filter_cloud", return_value=point), mock.patch(
            "turntable_scan.make_point_cloud", return_value=object()
        ), mock.patch("turntable_scan._load_open3d", return_value=fake_open3d):
            with self.assertRaisesRegex(OSError, "failed to write merged point cloud"):
                main(["--capture", "0=capture.ply", "--output", "merged.ply"])

    def test_cli_accepts_arbitrary_axis_vectors(self):
        args = build_arg_parser().parse_args(
            [
                "--capture",
                "0=capture.ply",
                "--axis-point-mm",
                "1,2,3",
                "--axis-direction",
                "1,1,0",
            ]
        )

        self.assertEqual(args.axis_point_mm, (1.0, 2.0, 3.0))
        self.assertEqual(args.axis_direction, (1.0, 1.0, 0.0))

    def test_cylindrical_roi_uses_arbitrary_axis_and_required_boundaries(self):
        axis_point = np.array([10.0, -5.0, 2.0])
        axis_direction = np.array([1.0, 1.0, 0.0])
        axis_unit = axis_direction / np.linalg.norm(axis_direction)
        radial_unit = np.array([0.0, 0.0, 1.0])
        points = np.array(
            [
                axis_point + axis_unit * 2.0,
                axis_point + axis_unit * 400.0 + radial_unit * 122.0,
                axis_point + axis_unit * 20.0 + radial_unit * 122.001,
                axis_point + axis_unit * 1.999,
                axis_point + axis_unit * 400.001,
            ]
        )

        cropped = crop_cylindrical_roi(
            points,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        np.testing.assert_allclose(cropped, points[:2], atol=1e-9)

    def test_rotate_points_about_arbitrary_axis_round_trips(self):
        points = np.array([[4.0, 3.0, 9.0], [-2.0, 8.0, 1.0]], dtype=float)
        axis_point = (1.0, -3.0, 2.0)
        axis_direction = (1.0, 2.0, 3.0)

        rotated = rotate_points_about_axis(
            points,
            angle_deg=73.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )
        restored = rotate_points_about_axis(
            rotated,
            angle_deg=-73.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        np.testing.assert_allclose(restored, points, atol=1e-9)

    def test_arbitrary_axis_geometry_rejects_zero_direction(self):
        with self.assertRaisesRegex(ValueError, "axis_direction"):
            crop_cylindrical_roi(
                np.array([[0.0, 0.0, 0.0]]),
                axis_point_mm=(0.0, 0.0, 0.0),
                axis_direction=(0.0, 0.0, 0.0),
            )

    def test_process_capture_geometry_accepts_arbitrary_axis(self):
        axis_point = np.array([3.0, 4.0, 5.0])
        axis_direction = np.array([1.0, 1.0, 1.0])
        axis_unit = axis_direction / np.linalg.norm(axis_direction)
        zero_frame = np.array(
            [
                axis_point + axis_unit * 10.0 + np.array([5.0, -5.0, 0.0]),
                axis_point + axis_unit * 30.0 + np.array([-4.0, 4.0, 0.0]),
            ]
        )
        captured = rotate_points_about_axis(
            zero_frame,
            angle_deg=90.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        restored = process_capture_geometry(
            captured,
            angle_deg=90.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
            voxel_mm=0.0,
            neighbors=0,
        )

        np.testing.assert_allclose(restored, zero_frame, atol=1e-9)

    def test_legacy_y_axis_and_explicit_rodrigues_axis_use_the_same_inverse_sign(self):
        points = np.array([[10.0, 5.0, 0.0], [3.0, 9.0, -7.0]], dtype=float)

        legacy = process_capture_geometry(
            points,
            angle_deg=90.0,
            center_xz=(0.0, 0.0),
            radius_mm=100.0,
            margin_mm=0.0,
            min_height_mm=None,
            max_height_mm=None,
            voxel_mm=0.0,
            neighbors=0,
        )
        explicit = process_capture_geometry(
            points,
            angle_deg=90.0,
            axis_point_mm=(0.0, 0.0, 0.0),
            axis_direction=(0.0, 1.0, 0.0),
            radius_mm=100.0,
            margin_mm=0.0,
            min_height_mm=None,
            max_height_mm=None,
            voxel_mm=0.0,
            neighbors=0,
        )
        inverse = inverse_turntable_rotation(
            points,
            angle_deg=90.0,
            center_xz=(0.0, 0.0),
        )

        np.testing.assert_allclose(legacy, explicit, atol=1e-9)
        np.testing.assert_allclose(explicit, inverse, atol=1e-9)

    def test_process_capture_accepts_arbitrary_axis(self):
        axis_point = np.array([3.0, 4.0, 5.0])
        axis_direction = np.array([1.0, 1.0, 1.0])
        axis_unit = axis_direction / np.linalg.norm(axis_direction)
        zero_frame = np.array([axis_point + axis_unit * 20.0 + np.array([4.0, -4.0, 0.0])])
        captured = rotate_points_about_axis(
            zero_frame,
            angle_deg=45.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        with mock.patch("turntable_scan.read_points", return_value=(captured, None)):
            restored = process_capture(
                Path("unused.ply"),
                angle_deg=45.0,
                axis_point_mm=axis_point,
                axis_direction=axis_direction,
                voxel_mm=0.0,
                neighbors=0,
            )

        np.testing.assert_allclose(restored, zero_frame, atol=1e-9)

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

    def test_inverse_turntable_rotation_preserves_legacy_positive_angle_direction(self):
        rotated = inverse_turntable_rotation(
            np.array([[10.0, 5.0, 0.0]], dtype=float),
            angle_deg=90.0,
            center_xz=(0.0, 0.0),
        )

        np.testing.assert_allclose(rotated, np.array([[0.0, 5.0, 10.0]]), atol=1e-9)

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
            capture_points = rotate_points_about_axis(
                base_points,
                angle_deg=angle,
                axis_point_mm=(0.0, 0.0, 0.0),
                axis_direction=(0.0, 1.0, 0.0),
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
