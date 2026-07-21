from pathlib import Path
import json
import sys
import math
import tempfile
import unittest
from unittest import mock

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import turntable_scan
from turntable_scan import (
    apply_registered_foreground_mask,
    align_points_to_axis_frame,
    build_measurement_summary,
    build_arg_parser,
    crop_cylindrical_roi,
    crop_circular_platform,
    estimate_top_surface_warp,
    inverse_turntable_rotation,
    main,
    process_capture,
    process_capture_geometry,
    registration_transform_matrix,
    rotate_points_about_axis,
)


class TurntableGeometryTests(unittest.TestCase):
    def test_foreground_quality_rejects_full_frame_background_mask(self):
        evaluator = getattr(turntable_scan, "evaluate_foreground_quality", None)
        self.assertIsNotNone(evaluator, "foreground quality evaluator is required")
        depth = np.full((40, 40), 500, dtype=np.uint16)
        mask = np.full((40, 40), 255, dtype=np.uint8)
        points = np.column_stack(
            (
                np.linspace(-20.0, 20.0, 400),
                np.linspace(5.0, 45.0, 400),
                np.linspace(-10.0, 10.0, 400),
            )
        )

        quality = evaluator(mask, depth, points, min_points=100)

        self.assertFalse(quality["available"])
        self.assertEqual(quality["reason"], "foreground_coverage_too_high")

    def test_foreground_quality_rejects_flat_turntable_as_object(self):
        evaluator = getattr(turntable_scan, "evaluate_foreground_quality", None)
        self.assertIsNotNone(evaluator, "foreground quality evaluator is required")
        depth = np.full((40, 40), 500, dtype=np.uint16)
        mask = np.zeros((40, 40), dtype=np.uint8)
        mask[10:30, 10:30] = 255
        x, z = np.meshgrid(np.linspace(-30.0, 30.0, 20), np.linspace(-30.0, 30.0, 20))
        points = np.column_stack((x.ravel(), np.full(x.size, 2.2), z.ravel()))

        quality = evaluator(mask, depth, points, min_points=100)

        self.assertFalse(quality["available"])
        self.assertEqual(quality["reason"], "object_height_span_too_small")

    def test_foreground_quality_accepts_centered_3d_object(self):
        evaluator = getattr(turntable_scan, "evaluate_foreground_quality", None)
        self.assertIsNotNone(evaluator, "foreground quality evaluator is required")
        depth = np.full((40, 40), 500, dtype=np.uint16)
        mask = np.zeros((40, 40), dtype=np.uint8)
        mask[10:30, 10:30] = 255
        x, y = np.meshgrid(np.linspace(-15.0, 15.0, 20), np.linspace(4.0, 44.0, 20))
        points = np.column_stack((x.ravel(), y.ravel(), np.linspace(-12.0, 12.0, x.size)))

        quality = evaluator(mask, depth, points, min_points=100)

        self.assertTrue(quality["available"])
        self.assertEqual(quality["reason"], "")
        self.assertGreater(quality["height_span_mm"], 30.0)

    def test_registration_quality_rejects_one_misaligned_frame(self):
        evaluator = getattr(turntable_scan, "evaluate_registration_quality", None)
        self.assertIsNotNone(evaluator, "registration quality evaluator is required")
        rng = np.random.default_rng(20260713)
        object_points = rng.uniform((-20.0, 5.0, -15.0), (20.0, 55.0, 15.0), size=(500, 3))
        frames = [object_points.copy() for _ in range(3)]
        frames.append(object_points + np.array([30.0, 0.0, 0.0]))

        quality = evaluator(
            frames,
            overlap_distance_mm=3.0,
            min_overlap=0.8,
            max_rmse_mm=2.0,
        )

        self.assertFalse(quality["available"])
        self.assertEqual(quality["reason"], "registration_overlap_below_threshold")
        self.assertEqual(quality["failed_frame_index"], 3)

    def test_registration_quality_accepts_four_consistent_frames(self):
        evaluator = getattr(turntable_scan, "evaluate_registration_quality", None)
        self.assertIsNotNone(evaluator, "registration quality evaluator is required")
        rng = np.random.default_rng(20260713)
        object_points = rng.uniform((-20.0, 5.0, -15.0), (20.0, 55.0, 15.0), size=(500, 3))
        frames = [object_points + rng.normal(0.0, 0.2, object_points.shape) for _ in range(4)]

        quality = evaluator(
            frames,
            overlap_distance_mm=3.0,
            min_overlap=0.8,
            max_rmse_mm=2.0,
        )

        self.assertTrue(quality["available"])
        self.assertEqual(quality["reason"], "")
        self.assertEqual(len(quality["frames"]), 4)

    def test_registration_quality_rejects_two_duplicate_frame_groups(self):
        evaluator = getattr(turntable_scan, "evaluate_registration_quality", None)
        self.assertIsNotNone(evaluator, "registration quality evaluator is required")
        rng = np.random.default_rng(2026071302)
        first_layer = rng.uniform((-20.0, 5.0, -15.0), (20.0, 55.0, 15.0), size=(500, 3))
        second_layer = first_layer + np.array([80.0, 0.0, 0.0])
        frames = [first_layer.copy(), second_layer.copy(), first_layer.copy(), second_layer.copy()]

        quality = evaluator(
            frames,
            overlap_distance_mm=3.0,
            min_overlap=0.8,
            max_rmse_mm=2.0,
        )

        self.assertFalse(quality["available"])
        self.assertEqual(quality["reason"], "registration_frames_split_into_multiple_groups")
        self.assertEqual(quality["connected_components"], [[0, 2], [1, 3]])
        self.assertEqual(len(quality["pairwise"]), 6)

    def test_registration_quality_rejects_rmse_above_threshold(self):
        evaluator = getattr(turntable_scan, "evaluate_registration_quality", None)
        self.assertIsNotNone(evaluator, "registration quality evaluator is required")
        x, y, z = np.meshgrid(
            np.arange(5, dtype=float) * 10.0,
            np.arange(5, dtype=float) * 10.0 + 5.0,
            np.arange(5, dtype=float) * 10.0,
        )
        object_points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
        frames = [object_points.copy() for _ in range(3)]
        frames.append(object_points + np.array([1.0, 0.0, 0.0]))

        quality = evaluator(
            frames,
            overlap_distance_mm=3.0,
            min_overlap=0.9,
            max_rmse_mm=0.5,
        )

        self.assertFalse(quality["available"])
        self.assertEqual(quality["reason"], "registration_rmse_above_threshold")
        self.assertEqual(quality["failed_frame_index"], 3)

    def test_angle_sign_validation_rejects_materially_better_opposite_sign(self):
        evaluator = getattr(turntable_scan, "evaluate_angle_sign_validation", None)
        self.assertIsNotNone(evaluator, "angle-sign validation evaluator is required")
        selected = {
            "available": True,
            "reason": "",
            "frames": [
                {"overlap": 0.42, "rmse_mm": 3.4},
                {"overlap": 0.45, "rmse_mm": 3.2},
                {"overlap": 0.44, "rmse_mm": 3.3},
                {"overlap": 0.43, "rmse_mm": 3.1},
            ],
        }
        alternate = {
            "available": True,
            "reason": "",
            "frames": [
                {"overlap": 0.78, "rmse_mm": 1.2},
                {"overlap": 0.80, "rmse_mm": 1.1},
                {"overlap": 0.79, "rmse_mm": 1.3},
                {"overlap": 0.81, "rmse_mm": 1.2},
            ],
        }

        validation = evaluator(selected, alternate, selected_sign=1)

        self.assertFalse(validation["available"])
        self.assertEqual(validation["reason"], "alternate_angle_sign_materially_better")
        self.assertEqual(validation["selected_sign"], 1)
        self.assertEqual(validation["alternate_sign"], -1)
        self.assertTrue(validation["alternate_materially_better"])

    def test_angle_sign_validation_accepts_selected_sign_and_records_evidence(self):
        evaluator = getattr(turntable_scan, "evaluate_angle_sign_validation", None)
        self.assertIsNotNone(evaluator, "angle-sign validation evaluator is required")
        selected = {
            "available": True,
            "reason": "",
            "frames": [
                {"overlap": 0.82, "rmse_mm": 1.1},
                {"overlap": 0.80, "rmse_mm": 1.2},
                {"overlap": 0.81, "rmse_mm": 1.0},
                {"overlap": 0.83, "rmse_mm": 1.1},
            ],
        }
        alternate = {
            "available": False,
            "reason": "registration_overlap_below_threshold",
            "frames": [
                {"overlap": 0.15, "rmse_mm": 2.8},
                {"overlap": 0.18, "rmse_mm": 2.7},
                {"overlap": 0.16, "rmse_mm": 2.9},
                {"overlap": 0.17, "rmse_mm": 2.8},
            ],
        }

        validation = evaluator(selected, alternate, selected_sign=-1)

        self.assertTrue(validation["available"])
        self.assertEqual(validation["reason"], "")
        self.assertEqual(validation["selected_sign"], -1)
        self.assertEqual(validation["alternate_sign"], 1)
        self.assertGreater(validation["selected"]["mean_overlap"], validation["alternate"]["mean_overlap"])

    def test_empty_foreground_mask_writes_unavailable_summary(self):
        depth = np.full((320, 320), 500, dtype=np.uint16)
        points = np.column_stack(
            (
                np.linspace(-20.0, 20.0, depth.size),
                np.full(depth.size, 10.0),
                np.full(depth.size, 500.0),
            )
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            summary_path = root / "measurement.json"
            arguments = []
            for angle in (0, 90, 180, 270):
                capture_path = root / f"capture_{angle:03d}.ply"
                depth_path = root / f"depth_{angle:03d}.tiff"
                mask_path = root / f"mask_{angle:03d}.u8"
                capture_path.write_text("ply", encoding="ascii")
                Image.fromarray(depth).save(depth_path)
                mask_path.write_bytes(bytes(320 * 320))
                arguments.extend(["--capture", f"{angle}={capture_path}"])
                arguments.extend(["--depth-raw", f"{angle}={depth_path}"])
                arguments.extend(["--mask", f"{angle}={mask_path}"])

            with mock.patch("turntable_scan.read_points", return_value=(points, None)):
                with self.assertRaises(ValueError):
                    main([*arguments, "--summary-json", str(summary_path)])

            self.assertTrue(summary_path.is_file(), "unavailable measurement summary must be persisted")
            summary = json.loads(summary_path.read_text(encoding="utf-8"))

        self.assertEqual(summary["state"], "unavailable")
        self.assertEqual(summary["unavailable_reason"], "foreground_coverage_too_low")
        self.assertIsNone(summary["warp_mm"])

    def test_four_frame_merge_without_foreground_segmentation_uses_debug_ply_name(self):
        points = np.array([[1.0, 2.0, 3.0], [11.0, 22.0, 33.0]])
        fake_open3d = mock.Mock()

        def write_point_cloud(path, _cloud):
            Path(path).write_text("ply", encoding="ascii")
            return True

        fake_open3d.io.write_point_cloud.side_effect = write_point_cloud
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            summary_path = root / "measurement.json"
            output_path = root / "merged.ply"
            captures = []
            for angle in (0, 90, 180, 270):
                capture_path = root / f"capture_{angle:03d}.ply"
                capture_path.write_text("ply", encoding="ascii")
                captures.extend(["--capture", f"{angle}={capture_path}"])

            with mock.patch("turntable_scan.read_points", return_value=(points, None)), mock.patch(
                "turntable_scan.filter_cloud", side_effect=lambda value, **_kwargs: value
            ), mock.patch("turntable_scan.make_point_cloud", return_value=object()), mock.patch(
                "turntable_scan._load_open3d", return_value=fake_open3d
            ), mock.patch(
                "turntable_scan.evaluate_registration_quality",
                return_value={"available": True, "reason": "", "frames": []},
            ) as registration_quality:
                result = main(
                    [
                        *captures,
                        "--voxel-mm",
                        "0",
                        "--neighbors",
                        "0",
                        "--summary-json",
                        str(summary_path),
                        "--output",
                        str(output_path),
                    ]
                )

            summary = json.loads(summary_path.read_text(encoding="utf-8"))
            output_exists = output_path.is_file()
            debug_output = root / "merged_geometry_debug.ply"
            debug_output_exists = debug_output.is_file()
            geometry_rmse_limit = registration_quality.call_args.kwargs["max_rmse_mm"]

        self.assertEqual(result, 0)
        self.assertFalse(output_exists)
        self.assertTrue(debug_output_exists)
        self.assertEqual(summary["output_ply"], str(debug_output))
        self.assertEqual(summary["pointcloud_source"], "geometry_roi")
        self.assertFalse(summary["foreground_available"])
        self.assertFalse(summary["final_result_available"])
        self.assertEqual(
            summary["final_result_reason"],
            "foreground_segmentation_unavailable",
        )
        self.assertEqual(summary["state"], "unavailable")
        self.assertEqual(summary["unavailable_reason"], "foreground_segmentation_unavailable")
        self.assertIsNone(summary["warp_mm"])
        self.assertFalse(summary["warpage"]["available"])
        self.assertTrue(summary["pointcloud"]["available"])
        self.assertEqual(geometry_rmse_limit, 4.0)
        self.assertTrue(summary["measurement_quality"]["angle_sign_validation"]["available"])
        self.assertEqual(summary["measurement_quality"]["angle_sign_validation"]["selected_sign"], 1)

    def test_registered_foreground_mask_preserves_ply_depth_pixel_order(self):
        depth = np.array([[100, 0], [200, 300]], dtype=np.uint16)
        points = np.array(
            [
                [1.0, 0.0, 100.0],
                [2.0, 0.0, 200.0],
                [3.0, 0.0, 300.0],
            ]
        )
        mask = np.array([[255, 0], [0, 255]], dtype=np.uint8)

        filtered = apply_registered_foreground_mask(points, depth, mask)

        np.testing.assert_allclose(filtered, points[[0, 2]])

    def test_registered_foreground_mask_rejects_ply_depth_count_mismatch(self):
        with self.assertRaisesRegex(ValueError, "point count"):
            apply_registered_foreground_mask(
                np.array([[1.0, 2.0, 3.0]]),
                np.array([[100, 200]], dtype=np.uint16),
                np.array([[255, 255]], dtype=np.uint8),
            )

    def test_axis_frame_alignment_makes_turntable_axis_positive_y(self):
        axis_point = np.array([10.0, -20.0, 30.0])
        axis_direction = np.array([0.2, 0.8, -0.5])
        axis_unit = axis_direction / np.linalg.norm(axis_direction)
        radial = np.array([4.0, -1.0, 0.0])
        radial -= axis_unit * np.dot(radial, axis_unit)
        points = np.array(
            [
                axis_point,
                axis_point + axis_unit * 25.0,
                axis_point + radial,
            ]
        )

        aligned = align_points_to_axis_frame(
            points,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        np.testing.assert_allclose(aligned[0], [0.0, 0.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(aligned[1], [0.0, 25.0, 0.0], atol=1e-9)
        self.assertAlmostEqual(aligned[2, 1], 0.0, places=9)

    def test_upright_base_plane_filter_removes_turntable_but_keeps_object(self):
        filter_base = getattr(turntable_scan, "remove_turntable_base_plane", None)
        self.assertIsNotNone(filter_base, "upright turntable base-plane filter is required")
        points = np.array(
            [
                [-30.0, -0.5, 10.0],
                [0.0, 0.8, 0.0],
                [25.0, 2.5, -15.0],
                [-10.0, 4.5, 5.0],
                [15.0, 35.0, -8.0],
                [4.0, 40.0, 12.0],
            ],
            dtype=float,
        )

        filtered, evidence = filter_base(
            points,
            clearance_mm=3.0,
            reference_radius_mm=40.0,
        )

        np.testing.assert_allclose(filtered, points[3:])
        self.assertEqual(evidence["source_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(evidence["points_before"], 6)
        self.assertEqual(evidence["points_removed"], 3)
        self.assertEqual(evidence["points_after"], 3)
        self.assertEqual(evidence["clearance_mm"], 3.0)

    def test_base_plane_filter_requires_calibrated_reference_radius(self):
        points = np.array(
            [
                [-20.0, 3.1, -10.0],
                [0.0, 4.9, 0.0],
                [10.0, 5.1, 12.0],
                [15.0, 30.0, -8.0],
            ],
            dtype=float,
        )

        filtered, evidence = turntable_scan.remove_turntable_base_plane(points)

        np.testing.assert_allclose(filtered, points)
        self.assertEqual(evidence["clearance_mm"], 5.0)
        self.assertFalse(evidence["available"])
        self.assertEqual(evidence["reason"], "reference_plane_radius_required")

    def test_base_plane_filter_uses_unmasked_reference_and_excludes_clearance_band(self):
        reference = np.array(
            [
                [-80.0, 0.0, -80.0],
                [80.0, 0.0, -80.0],
                [-80.0, 0.0, 80.0],
                [80.0, 0.0, 80.0],
                [-90.0, 0.0, 0.0],
                [90.0, 0.0, 0.0],
                [0.0, 0.0, -90.0],
                [0.0, 0.0, 90.0],
            ],
            dtype=float,
        )
        foreground = np.array(
            [
                [0.0, 4.999, 0.0],
                [1.0, 5.0, 1.0],
                [2.0, 5.001, 2.0],
                [3.0, 30.0, 3.0],
            ],
            dtype=float,
        )

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            foreground,
            clearance_mm=5.0,
            reference_radius_mm=120.0,
            reference_points_upright=reference,
        )

        np.testing.assert_allclose(filtered, foreground[2:])
        self.assertTrue(evidence["available"])
        self.assertEqual(evidence["reference_points"], len(reference))
        self.assertEqual(evidence["points_removed"], 2)

    def test_base_plane_filter_uses_robust_reference_plane_instead_of_absolute_zero(self):
        x, z = np.meshgrid(np.linspace(-40.0, 40.0, 5), np.linspace(-30.0, 30.0, 5))
        y = 6.0 + 0.015 * x - 0.01 * z
        base = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
        object_points = np.array(
            [
                [0.0, 10.8, 0.0],
                [18.0, 14.2, -12.0],
                [-16.0, 19.5, 14.0],
            ],
            dtype=float,
        )
        points = np.vstack((base, object_points))

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            points,
            clearance_mm=3.0,
            reference_radius_mm=50.0,
        )

        np.testing.assert_allclose(filtered, object_points, atol=1e-9)
        self.assertTrue(evidence["available"])
        self.assertEqual(evidence["reason"], "")
        self.assertEqual(evidence["method"], "calibrated-outer-ring-reference-plane")
        self.assertGreater(evidence["plane_y_mm"], 5.0)
        self.assertLess(evidence["plane_y_mm"], 7.0)

    def test_base_plane_filter_reports_unavailable_when_reference_span_is_too_small(self):
        points = np.array(
            [
                [0.0, 0.4, 0.0],
                [0.0, 0.8, 0.0],
                [0.0, 1.2, 0.0],
                [0.0, 4.8, 0.0],
                [0.0, 9.0, 0.0],
                [0.0, 15.0, 0.0],
            ],
            dtype=float,
        )

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            points,
            clearance_mm=3.0,
            reference_radius_mm=50.0,
        )

        np.testing.assert_allclose(filtered, points)
        self.assertFalse(evidence["available"])
        self.assertEqual(evidence["reason"], "reference_plane_span_too_small")
        self.assertEqual(evidence["points_removed"], 0)
        self.assertEqual(evidence["points_after"], len(points))

    def test_base_plane_filter_rejects_small_sloped_sample_without_removing_points(self):
        points = np.array(
            [
                [-10.0, 2.0, -10.0],
                [10.0, 8.0, -10.0],
                [0.0, 5.0, 10.0],
            ],
            dtype=float,
        )

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            points,
            clearance_mm=3.0,
            reference_radius_mm=100.0,
        )

        np.testing.assert_allclose(filtered, points)
        self.assertFalse(evidence["available"])
        self.assertEqual(evidence["reason"], "insufficient_reference_plane_points")
        self.assertEqual(evidence["points_removed"], 0)

    def test_base_plane_filter_rejects_furniture_bottom_without_outer_platform_support(self):
        x, z = np.meshgrid(np.linspace(-20.0, 20.0, 9), np.linspace(-20.0, 20.0, 9))
        furniture_bottom = np.column_stack((x.ravel(), np.zeros(x.size), z.ravel()))
        furniture_top = furniture_bottom.copy()
        furniture_top[:, 1] = 40.0
        points = np.vstack((furniture_bottom, furniture_top))

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            points,
            clearance_mm=3.0,
            reference_radius_mm=100.0,
        )

        np.testing.assert_allclose(filtered, points)
        self.assertFalse(evidence["available"])
        self.assertEqual(evidence["reason"], "reference_plane_outer_support_too_small")
        self.assertEqual(evidence["points_removed"], 0)

    def test_base_plane_filter_accepts_xtion_depth_noise_with_outer_platform_support(self):
        x, z = np.meshgrid(np.linspace(-100.0, 100.0, 21), np.linspace(-100.0, 100.0, 21))
        platform = np.column_stack((x.ravel(), np.zeros(x.size), z.ravel()))
        noise = np.resize(np.array([-1.8, -1.2, -0.6, 0.0, 0.6, 1.2, 1.8]), len(platform))
        platform[:, 1] = noise
        object_points = np.array(
            [
                [-10.0, 25.0, -10.0],
                [10.0, 25.0, -10.0],
                [-10.0, 25.0, 10.0],
                [10.0, 25.0, 10.0],
            ],
            dtype=float,
        )
        points = np.vstack((platform, object_points))

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            points,
            clearance_mm=5.0,
            reference_radius_mm=122.0,
        )

        self.assertTrue(evidence["available"])
        self.assertLessEqual(
            evidence["fit_residual_p95_mm"],
            turntable_scan.BASE_PLANE_MAX_RESIDUAL_MM,
        )
        self.assertEqual(len(filtered), len(object_points))
        np.testing.assert_allclose(filtered, object_points)

    def test_base_plane_filter_ignores_lower_background_plane_and_uses_calibrated_outer_ring(self):
        angles = np.linspace(0.0, 2.0 * np.pi, 72, endpoint=False)
        radii = np.linspace(88.0, 120.0, 9)
        ring_radius, ring_angle = np.meshgrid(radii, angles)
        ring_x = (ring_radius * np.cos(ring_angle)).ravel()
        ring_z = (ring_radius * np.sin(ring_angle)).ravel()
        ring_y = 4.0 + 0.002 * ring_x - 0.003 * ring_z
        platform_ring = np.column_stack((ring_x, ring_y, ring_z))

        background_x, background_z = np.meshgrid(
            np.linspace(-115.0, 115.0, 35),
            np.linspace(-115.0, 115.0, 35),
        )
        background_radius = np.hypot(background_x, background_z)
        background = np.column_stack(
            (
                background_x[background_radius <= 120.0],
                np.full(np.count_nonzero(background_radius <= 120.0), -96.0),
                background_z[background_radius <= 120.0],
            )
        )
        object_points = np.array(
            [
                [-25.0, 30.0, -20.0],
                [25.0, 35.0, -20.0],
                [-20.0, 80.0, 25.0],
                [20.0, 120.0, 25.0],
            ],
            dtype=float,
        )
        points = np.vstack((platform_ring, object_points))
        reference = np.vstack((background, platform_ring, object_points))

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            points,
            clearance_mm=5.0,
            reference_radius_mm=122.0,
            reference_points_upright=reference,
        )

        self.assertTrue(evidence["available"])
        self.assertEqual(evidence["method"], "calibrated-outer-ring-reference-plane")
        self.assertGreater(evidence["plane_y_mm"], 3.0)
        self.assertLess(evidence["plane_y_mm"], 5.0)
        np.testing.assert_allclose(filtered, object_points)

    def test_base_plane_filter_robustly_rejects_outer_ring_clutter(self):
        angles = np.linspace(0.0, 2.0 * np.pi, 72, endpoint=False)
        radii = np.linspace(88.0, 120.0, 9)
        ring_radius, ring_angle = np.meshgrid(radii, angles)
        ring_x = (ring_radius * np.cos(ring_angle)).ravel()
        ring_z = (ring_radius * np.sin(ring_angle)).ravel()
        noise = np.resize(np.array([-1.8, -1.2, -0.6, 0.0, 0.6, 1.2, 1.8]), ring_x.size)
        ring_y = 4.0 + 0.002 * ring_x - 0.003 * ring_z + noise
        platform_ring = np.column_stack((ring_x, ring_y, ring_z))
        clutter = platform_ring[::5].copy()
        clutter[:, 1] = 10.5
        object_points = np.array(
            [
                [-20.0, 30.0, -20.0],
                [20.0, 45.0, -20.0],
                [-15.0, 80.0, 20.0],
                [15.0, 120.0, 20.0],
            ],
            dtype=float,
        )

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            np.vstack((platform_ring, object_points)),
            clearance_mm=5.0,
            reference_radius_mm=122.0,
            reference_points_upright=np.vstack((platform_ring, clutter, object_points)),
        )

        self.assertTrue(evidence["available"])
        self.assertLessEqual(
            evidence["fit_residual_p95_mm"],
            turntable_scan.BASE_PLANE_MAX_RESIDUAL_MM,
        )
        self.assertLess(evidence["fit_inlier_points"], evidence["candidate_points_raw"])
        np.testing.assert_allclose(filtered, object_points)

    def test_base_plane_filter_keeps_object_when_low_band_is_not_planar(self):
        points = np.array(
            [
                [-16.0, 2.0, -16.0],
                [16.0, 2.0, -16.0],
                [-16.0, 2.0, 16.0],
                [16.0, 5.0, 16.0],
                [-14.0, 8.0, -14.0],
                [14.0, 10.0, -14.0],
                [-14.0, 13.0, 14.0],
                [14.0, 16.0, 14.0],
            ],
            dtype=float,
        )

        filtered, evidence = turntable_scan.remove_turntable_base_plane(
            points,
            clearance_mm=3.0,
            reference_radius_mm=30.0,
        )

        np.testing.assert_allclose(filtered, points)
        self.assertFalse(evidence["available"])
        self.assertEqual(evidence["reason"], "reference_plane_residual_too_large")
        self.assertEqual(evidence["points_removed"], 0)

    def test_main_marks_measurement_unavailable_when_base_plane_reference_is_underconstrained(self):
        points = np.array(
            [
                [0.0, 0.4, 0.0],
                [0.0, 0.8, 0.0],
                [0.0, 1.2, 0.0],
                [0.0, 4.8, 0.0],
                [0.0, 9.0, 0.0],
                [0.0, 15.0, 0.0],
            ],
            dtype=float,
        )
        depth = np.zeros((320, 320), dtype=np.uint16)
        depth.ravel()[: len(points)] = 500
        mask = np.zeros((320, 320), dtype=np.uint8)
        mask.ravel()[: len(points)] = 255

        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            summary_path = root / "measurement.json"
            arguments = ["--voxel-mm", "0", "--neighbors", "0", "--min-height-mm", "0", "--summary-json", str(summary_path)]
            for angle in (0, 90, 180, 270):
                capture_path = root / f"capture_{angle:03d}.ply"
                depth_path = root / f"depth_{angle:03d}.tiff"
                mask_path = root / f"mask_{angle:03d}.u8"
                capture_path.write_text("ply", encoding="ascii")
                Image.fromarray(depth).save(depth_path)
                mask_path.write_bytes(mask.tobytes())
                arguments.extend(["--capture", f"{angle}={capture_path}"])
                arguments.extend(["--depth-raw", f"{angle}={depth_path}"])
                arguments.extend(["--mask", f"{angle}={mask_path}"])

            with mock.patch("turntable_scan.read_points", return_value=(points, None)):
                with self.assertRaisesRegex(ValueError, "measurement unavailable: reference_plane_span_too_small"):
                    main(arguments)

            summary = json.loads(summary_path.read_text(encoding="utf-8"))

        self.assertEqual(summary["unavailable_reason"], "reference_plane_span_too_small")
        frame = summary["measurement_quality"]["background_filter"]["frames"][0]
        self.assertFalse(frame["available"])
        self.assertEqual(frame["reason"], "reference_plane_span_too_small")

    def test_main_fits_base_plane_from_unmasked_points_before_foreground_filtering(self):
        base_x, base_z = np.meshgrid(np.linspace(-110.0, 110.0, 41), np.linspace(-110.0, 110.0, 41))
        base = np.column_stack((base_x.ravel(), np.zeros(base_x.size), base_z.ravel()))
        base = base[np.hypot(base[:, 0], base[:, 2]) <= 122.0]
        object_x, object_z = np.meshgrid(np.linspace(-35.0, 35.0, 24), np.linspace(-25.0, 25.0, 24))
        object_points = np.column_stack(
            (
                object_x.ravel(),
                20.0 + 0.1 * object_x.ravel(),
                object_z.ravel(),
            )
        )
        zero_frame = np.vstack((base, object_points))

        depth = np.zeros((320, 320), dtype=np.uint16)
        center_indices = np.flatnonzero(
            np.pad(np.ones((80, 80), dtype=bool), ((120, 120), (120, 120))).ravel()
        )[: len(zero_frame)]
        depth.ravel()[center_indices] = 500
        mask = np.zeros((320, 320), dtype=np.uint8)
        mask.ravel()[center_indices[len(base) :]] = 255

        fake_open3d = mock.Mock()

        def write_point_cloud(path, _cloud):
            Path(path).write_text("ply", encoding="ascii")
            return True

        fake_open3d.io.write_point_cloud.side_effect = write_point_cloud

        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            summary_path = root / "measurement.json"
            output_path = root / "merged.ply"
            captures: dict[str, np.ndarray] = {}
            arguments = [
                "--axis-point-mm",
                "0,0,0",
                "--axis-direction",
                "0,1,0",
                "--radius-mm",
                "125",
                "--margin-mm",
                "3",
                "--min-height-mm",
                "5",
                "--max-height-mm",
                "400",
                "--voxel-mm",
                "0",
                "--neighbors",
                "0",
                "--output",
                str(output_path),
                "--summary-json",
                str(summary_path),
            ]
            for angle in (0, 90, 180, 270):
                capture_path = root / f"capture_{angle:03d}.ply"
                depth_path = root / f"depth_{angle:03d}.tiff"
                mask_path = root / f"mask_{angle:03d}.u8"
                capture_path.write_text("ply", encoding="ascii")
                Image.fromarray(depth).save(depth_path)
                mask_path.write_bytes(mask.tobytes())
                captures[capture_path.name] = rotate_points_about_axis(
                    zero_frame,
                    angle_deg=float(angle),
                    axis_point_mm=(0.0, 0.0, 0.0),
                    axis_direction=(0.0, 1.0, 0.0),
                )
                arguments.extend(["--capture", f"{angle}={capture_path}"])
                arguments.extend(["--depth-raw", f"{angle}={depth_path}"])
                arguments.extend(["--mask", f"{angle}={mask_path}"])

            with mock.patch(
                "turntable_scan.read_points",
                side_effect=lambda path: (captures[Path(path).name], None),
            ), mock.patch("turntable_scan.filter_cloud", side_effect=lambda points, **_kwargs: points), mock.patch(
                "turntable_scan.make_point_cloud",
                return_value=object(),
            ), mock.patch("turntable_scan._load_open3d", return_value=fake_open3d):
                result = main(arguments)

            summary = json.loads(summary_path.read_text(encoding="utf-8"))

        self.assertEqual(result, 0)
        self.assertEqual(summary["state"], "ready")
        self.assertEqual(summary["coordinate_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(summary["axis_mapping"], {"length": "X", "width": "Z", "height": "Y"})
        base_frames = summary["measurement_quality"]["background_filter"]["frames"]
        self.assertEqual(len(base_frames), 4)
        self.assertTrue(all(frame["available"] for frame in base_frames))
        self.assertTrue(all(frame["reference_points"] > frame["points_before"] for frame in base_frames))

    def test_measurement_height_can_reference_calibrated_turntable_plane(self):
        points = np.array(
            [
                [-10.0, 5.5, -6.0],
                [20.0, 35.0, 14.0],
                [5.0, 22.0, 3.0],
            ],
            dtype=float,
        )

        summary = build_measurement_summary(points, reference_plane_y_mm=0.0)

        self.assertEqual(summary["aabb_min_mm"], [-10.0, 0.0, -6.0])
        self.assertEqual(summary["size_mm_xyz"], [30.0, 35.0, 20.0])
        self.assertEqual(summary["height_mm"], 35.0)
        self.assertEqual(summary["height_reference"], "calibrated_turntable_plane_y")

    def test_measurement_summary_uses_robust_horizontal_bounds_without_trimming_height(self):
        rng = np.random.default_rng(20260717)
        points = rng.uniform((-55.0, 10.0, -50.0), (55.0, 110.0, 50.0), size=(10000, 3))
        points[0, 1] = 121.0
        points = np.vstack((points, [[-100.0, 20.0, -90.0], [95.0, 119.0, 80.0]]))
        expected_x = np.percentile(points[:, 0], [0.1, 99.9])
        expected_z = np.percentile(points[:, 2], [0.1, 99.9])

        summary = build_measurement_summary(
            points,
            reference_plane_y_mm=0.0,
            horizontal_percentile=0.1,
        )

        self.assertAlmostEqual(summary["aabb_min_mm"][0], round(float(expected_x[0]), 3), places=3)
        self.assertAlmostEqual(summary["aabb_max_mm"][0], round(float(expected_x[1]), 3), places=3)
        self.assertAlmostEqual(summary["aabb_min_mm"][2], round(float(expected_z[0]), 3), places=3)
        self.assertAlmostEqual(summary["aabb_max_mm"][2], round(float(expected_z[1]), 3), places=3)
        self.assertEqual(summary["aabb_min_mm"][1], 0.0)
        self.assertEqual(summary["aabb_max_mm"][1], 121.0)
        self.assertEqual(summary["height_mm"], 121.0)
        self.assertEqual(summary["method"], "horizontal-percentile-aabb")
        self.assertEqual(summary["horizontal_bounds_method"], "percentile")
        self.assertEqual(summary["horizontal_percentile"], 0.1)

    def test_horizontal_axes_are_canonicalized_so_length_is_not_shorter_than_width(self):
        canonicalize = getattr(turntable_scan, "canonicalize_horizontal_axes", None)
        self.assertIsNotNone(canonicalize, "horizontal axis canonicalization is required")
        x, y, z = np.meshgrid(
            np.linspace(-15.0, 15.0, 9),
            np.linspace(0.0, 20.0, 5),
            np.linspace(-25.0, 25.0, 11),
        )
        points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))

        aligned, evidence = canonicalize(points, percentile=0.0)
        summary = build_measurement_summary(aligned)

        self.assertTrue(evidence["swapped"])
        self.assertEqual(evidence["rotation_about_y_deg"], 90.0)
        np.testing.assert_allclose(aligned[:, 0], points[:, 2])
        np.testing.assert_allclose(aligned[:, 1], points[:, 1])
        np.testing.assert_allclose(aligned[:, 2], -points[:, 0])
        self.assertEqual(summary["length_mm"], 50.0)
        self.assertEqual(summary["width_mm"], 30.0)
        self.assertGreaterEqual(summary["length_mm"], summary["width_mm"])

    def test_measurement_summary_rejects_explicit_aabb_with_horizontal_percentile(self):
        points = np.array([[0.0, 1.0, 0.0], [10.0, 11.0, 12.0]], dtype=float)

        with self.assertRaisesRegex(ValueError, "horizontal_percentile cannot be combined"):
            build_measurement_summary(
                points,
                aabb_min_mm=[0.0, 1.0, 0.0],
                aabb_max_mm=[10.0, 11.0, 12.0],
                horizontal_percentile=0.1,
            )

    def test_registration_transform_matrix_maps_tilted_capture_directly_to_upright_frame(self):
        axis_point = np.array([10.0, -20.0, 30.0])
        axis_direction = np.array([0.2, 0.8, -0.5])
        zero_frame = np.array([[14.0, 5.0, 8.0], [-2.0, 9.0, 17.0]])
        captured = rotate_points_about_axis(
            zero_frame,
            angle_deg=90.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )
        transform = registration_transform_matrix(
            registration_angle_deg=90.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        homogeneous = np.column_stack((captured, np.ones(len(captured))))
        transformed = (transform @ homogeneous.T).T[:, :3]
        expected = align_points_to_axis_frame(
            zero_frame,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        np.testing.assert_allclose(transformed, expected, atol=1e-9)

    def test_top_surface_warp_uses_robust_plane_residuals(self):
        x, z = np.meshgrid(np.linspace(-50.0, 50.0, 31), np.linspace(-40.0, 40.0, 25))
        y = 100.0 + 0.001 * x * x
        points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
        points = np.vstack((points, [[0.0, 150.0, 0.0]]))

        result = estimate_top_surface_warp(points, top_band_mm=60.0, min_points=100)

        self.assertTrue(result["available"])
        self.assertGreater(result["warp_mm"], 1.0)
        self.assertLess(result["warp_mm"], 3.0)
        self.assertGreaterEqual(result["points_used"], 700)
        self.assertEqual(result["method"], "robust-top-plane-p95-p05")

    def test_top_surface_warp_is_unavailable_when_points_are_insufficient(self):
        result = estimate_top_surface_warp(
            np.array([[0.0, 10.0, 0.0], [1.0, 10.0, 1.0]]),
            min_points=10,
        )

        self.assertFalse(result["available"])
        self.assertIsNone(result["warp_mm"])
        self.assertEqual(result["reason"], "insufficient_top_surface_points")

    def test_top_surface_warp_rejects_rank_deficient_line_without_reporting_flatness(self):
        x = np.linspace(-50.0, 50.0, 240)
        points = np.column_stack((x, np.full_like(x, 100.0), np.zeros_like(x)))

        result = estimate_top_surface_warp(points, top_band_mm=5.0, min_points=200)

        self.assertFalse(result["available"])
        self.assertIsNone(result["warp_mm"])
        self.assertIsNone(result["flatness_mm"])
        self.assertEqual(result["reason"], "top_surface_plane_rank_too_small")

    def test_top_surface_warp_ignores_extreme_height_outliers(self):
        x, z = np.meshgrid(np.linspace(-50.0, 50.0, 31), np.linspace(-40.0, 40.0, 25))
        y = 100.0 + 0.001 * x * x
        points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
        points = np.vstack((points, [[0.0, 10000.0, 0.0], [10.0, -9000.0, 10.0]]))

        result = estimate_top_surface_warp(points, top_band_mm=20.0, min_points=100)

        self.assertTrue(result["available"])
        self.assertGreater(result["warp_mm"], 1.0)
        self.assertLess(result["warp_mm"], 3.0)

    def test_top_surface_warp_keeps_real_top_when_side_points_are_more_numerous(self):
        side_x = np.linspace(-50.0, 50.0, 800)
        side = np.column_stack((side_x, np.zeros_like(side_x), np.full_like(side_x, -40.0)))
        top_x, top_z = np.meshgrid(np.linspace(-50.0, 50.0, 20), np.linspace(-40.0, 40.0, 10))
        top_y = 100.0 + 0.001 * top_x * top_x
        top = np.column_stack((top_x.ravel(), top_y.ravel(), top_z.ravel()))
        points = np.vstack((side, top, [[0.0, 10000.0, 0.0]]))

        result = estimate_top_surface_warp(points, top_band_mm=20.0, min_points=100)

        self.assertTrue(result["available"])
        self.assertGreater(result["warp_mm"], 1.0)
        self.assertLess(result["warp_mm"], 3.0)
        self.assertGreaterEqual(result["points_used"], 180)

    def test_top_surface_warp_rejects_steep_non_horizontal_surface(self):
        x, z = np.meshgrid(np.linspace(-50.0, 50.0, 31), np.linspace(-40.0, 40.0, 25))
        y = 100.0 + 0.7 * x
        points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))

        result = estimate_top_surface_warp(points, top_band_mm=80.0, min_points=100)

        self.assertFalse(result["available"])
        self.assertIsNone(result["warp_mm"])
        self.assertEqual(result["reason"], "top_surface_plane_tilt_too_large")

    def test_connected_foreground_filter_keeps_dominant_object_and_removes_platform_fragments(self):
        filter_component = getattr(turntable_scan, "keep_dominant_connected_foreground", None)
        self.assertIsNotNone(filter_component, "dominant 3D foreground component filter is required")
        x, y, z = np.meshgrid(
            np.linspace(-50.0, 50.0, 21),
            np.linspace(5.0, 120.0, 24),
            np.linspace(-48.0, 48.0, 20),
        )
        object_points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
        fragments = np.array(
            [
                [-100.0, 8.0, -55.0],
                [-99.0, 8.5, -55.0],
                [-98.0, 9.0, -55.0],
                [75.0, 7.0, 45.0],
                [76.0, 7.5, 45.0],
            ],
            dtype=float,
        )

        filtered, evidence = filter_component(
            np.vstack((object_points, fragments)),
            radius_mm=6.0,
            min_neighbors=4,
            min_points=200,
            min_fraction=0.8,
        )

        self.assertTrue(evidence["available"])
        self.assertEqual(evidence["points_removed"], len(fragments))
        self.assertGreaterEqual(evidence["dominant_fraction"], 0.99)
        np.testing.assert_allclose(filtered, object_points)

    def test_connected_foreground_filter_keeps_supported_disconnected_furniture_legs(self):
        seat_x, seat_y, seat_z = np.meshgrid(
            np.arange(-20.0, 20.1, 2.0),
            np.arange(50.0, 54.1, 2.0),
            np.arange(-20.0, 20.1, 2.0),
        )
        seat = np.column_stack((seat_x.ravel(), seat_y.ravel(), seat_z.ravel()))
        legs = []
        for center_x, center_z in ((-14.0, -14.0), (-14.0, 14.0), (14.0, -14.0), (14.0, 14.0)):
            leg_x, leg_y, leg_z = np.meshgrid(
                np.arange(center_x - 1.0, center_x + 1.1, 1.0),
                np.arange(10.0, 42.1, 2.0),
                np.arange(center_z - 1.0, center_z + 1.1, 1.0),
            )
            legs.append(np.column_stack((leg_x.ravel(), leg_y.ravel(), leg_z.ravel())))
        legs = np.vstack(legs)
        fragment_x, fragment_y, fragment_z = np.meshgrid(
            np.arange(75.0, 80.1, 1.0),
            np.arange(8.0, 10.1, 1.0),
            np.arange(45.0, 50.1, 1.0),
        )
        platform_fragment = np.column_stack(
            (fragment_x.ravel(), fragment_y.ravel(), fragment_z.ravel())
        )

        filtered, evidence = turntable_scan.keep_dominant_connected_foreground(
            np.vstack((seat, legs, platform_fragment)),
            radius_mm=2.5,
            min_neighbors=4,
            min_points=200,
            min_fraction=0.5,
            fragment_min_points=20,
            horizontal_support_mm=2.5,
        )

        self.assertTrue(evidence["available"])
        self.assertEqual(evidence["retained_fragment_components"], 4)
        self.assertEqual(evidence["retained_fragment_points"], len(legs))
        self.assertEqual(evidence["points_removed"], len(platform_fragment))
        self.assertAlmostEqual(float(np.min(filtered[:, 1])), 10.0)
        self.assertLess(float(np.max(filtered[:, 0])), 30.0)

    def test_measurement_summary_rejects_empty_nonfinite_and_zero_size_clouds(self):
        invalid_clouds = (
            (np.empty((0, 3)), "empty"),
            (np.array([[0.0, 0.0, 0.0], [1.0, np.nan, 1.0]]), "finite"),
            (np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 2.0]]), "zero"),
        )
        for points, message in invalid_clouds:
            with self.subTest(message=message):
                with self.assertRaisesRegex(ValueError, message):
                    build_measurement_summary(points)

    def test_main_writes_structured_measurement_summary(self):
        points = np.array([[1.0, 2.0, 3.0], [11.0, 22.0, 33.0]], dtype=float)
        fake_open3d = mock.Mock()
        def write_point_cloud(path, _cloud):
            Path(path).write_text("ply", encoding="ascii")
            return True

        fake_open3d.io.write_point_cloud.side_effect = write_point_cloud

        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            summary_path = root / "measurement.json"
            output_path = root / "merged.ply"
            with mock.patch("turntable_scan.read_points", return_value=(points, None)), mock.patch(
                "turntable_scan.process_capture_geometry", return_value=points
            ), mock.patch("turntable_scan.filter_cloud", return_value=points), mock.patch(
                "turntable_scan.make_point_cloud", return_value=object()
            ), mock.patch("turntable_scan._load_open3d", return_value=fake_open3d):
                result = main(
                    [
                        "--capture",
                        "0=capture.ply",
                        "--output",
                        str(output_path),
                        "--summary-json",
                        str(summary_path),
                    ]
                )

            summary = json.loads(summary_path.read_text(encoding="utf-8"))

        self.assertEqual(result, 0)
        self.assertEqual(summary["schema_version"], 1)
        self.assertEqual(summary["method"], "open3d-aabb")
        self.assertEqual(summary["units"], "mm")
        self.assertEqual(summary["coordinate_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(
            summary["axis_mapping"],
            {"length": "X", "width": "Z", "height": "Y"},
        )
        self.assertEqual(summary["points_filtered"], 2)
        self.assertEqual(summary["aabb_min_mm"], [1.0, 2.0, 3.0])
        self.assertEqual(summary["aabb_max_mm"], [11.0, 22.0, 33.0])
        self.assertEqual(summary["size_mm"], [10.0, 20.0, 30.0])
        self.assertEqual(summary["size_mm_xyz"], [10.0, 20.0, 30.0])
        self.assertEqual(summary["length_mm"], 10.0)
        self.assertEqual(summary["width_mm"], 30.0)
        self.assertEqual(summary["height_mm"], 20.0)
        self.assertEqual(summary["state"], "ready")
        self.assertIsNone(summary["flatness_mm"])
        self.assertIsNone(summary["warp_mm"])
        self.assertEqual(len(summary["registration"]["frames"]), 1)
        frame = summary["registration"]["frames"][0]
        self.assertEqual(frame["registration_angle_deg"], 0.0)
        self.assertEqual(frame["inverse_rotation_deg"], 0.0)
        self.assertEqual(frame["source_ply"], "capture.ply")
        self.assertEqual(np.asarray(frame["transform_to_turntable_upright"]).shape, (4, 4))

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
        point = np.array([[0.0, 10.0, 0.0], [1.0, 11.0, 1.0]], dtype=float)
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

    def test_explicit_angle_sign_overrides_turntable_roi_for_calibration_trial(self):
        points = np.array([[1.0, 5.0, 2.0], [4.0, 9.0, 8.0]], dtype=float)
        fake_open3d = mock.Mock()

        def write_point_cloud(path, _cloud):
            Path(path).write_text("ply", encoding="ascii")
            return True

        fake_open3d.io.write_point_cloud.side_effect = write_point_cloud
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            roi_path = root / "turntable_roi.json"
            roi_path.write_text(
                json.dumps(
                    {
                        "schema": "turntable_roi",
                        "version": 1,
                        "units": "mm",
                        "axis": {
                            "point_mm": [0.0, 0.0, 0.0],
                            "direction": [0.0, 1.0, 0.0],
                            "angle_sign": 1,
                        },
                        "pose": {"height_mm": 375.0, "pan_deg": 0.0, "tilt_deg": 70.0},
                        "roi": {
                            "diameter_mm": 250.0,
                            "radius_mm": 125.0,
                            "edge_margin_mm": 3.0,
                            "min_height_mm": 5.0,
                            "max_height_mm": 400.0,
                        },
                        "pose_tolerance": {"height_mm": 0.5, "pan_deg": 0.5, "tilt_deg": 0.5},
                    }
                ),
                encoding="utf-8",
            )
            output_path = root / "merged.ply"
            with mock.patch("turntable_scan.read_points", return_value=(points, None)), mock.patch(
                "turntable_scan.process_capture_geometry", return_value=points
            ) as process, mock.patch("turntable_scan.filter_cloud", return_value=points), mock.patch(
                "turntable_scan.make_point_cloud", return_value=object()
            ), mock.patch("turntable_scan._load_open3d", return_value=fake_open3d):
                result = main(
                    [
                        "--capture",
                        "0=capture.ply",
                        "--turntable-roi",
                        str(roi_path),
                        "--angle-sign",
                        "-1",
                        "--output",
                        str(output_path),
                    ]
                )

        self.assertEqual(result, 0)
        self.assertEqual(process.call_args.kwargs["angle_sign"], -1)

    def test_cylindrical_roi_uses_arbitrary_axis_and_required_boundaries(self):
        axis_point = np.array([10.0, -5.0, 2.0])
        axis_direction = np.array([1.0, 1.0, 0.0])
        axis_unit = axis_direction / np.linalg.norm(axis_direction)
        radial_unit = np.array([0.0, 0.0, 1.0])
        points = np.array(
            [
                axis_point + axis_unit * 5.0,
                axis_point + axis_unit * 400.0 + radial_unit * 122.0,
                axis_point + axis_unit * 20.0 + radial_unit * 122.001,
                axis_point + axis_unit * 4.999,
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

    def test_angle_sign_keeps_inverse_rotation_explicit_when_axis_direction_is_flipped(self):
        axis_point = np.array([3.0, 4.0, 5.0])
        axis_direction = np.array([0.2, 0.8, -0.5])
        reference = np.array([[12.0, 24.0, 31.0], [-5.0, 19.0, 27.0]], dtype=float)
        captured = rotate_points_about_axis(
            reference,
            angle_deg=90.0,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        normal = process_capture_geometry(
            captured,
            angle_deg=90.0,
            angle_sign=1,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
            radius_mm=0.0,
            min_height_mm=None,
            max_height_mm=None,
            voxel_mm=0.0,
            neighbors=0,
        )
        flipped = process_capture_geometry(
            captured,
            angle_deg=90.0,
            angle_sign=-1,
            axis_point_mm=axis_point,
            axis_direction=-axis_direction,
            radius_mm=0.0,
            min_height_mm=None,
            max_height_mm=None,
            voxel_mm=0.0,
            neighbors=0,
        )

        np.testing.assert_allclose(normal, reference, atol=1e-9)
        np.testing.assert_allclose(flipped, reference, atol=1e-9)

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

    def test_four_registration_angles_about_tilted_axis_share_one_upright_frame(self):
        axis_point = np.array([11.0, -7.0, 23.0])
        axis_direction = np.array([0.3, 0.8, -0.4])
        axis_unit = axis_direction / np.linalg.norm(axis_direction)
        radial_x = np.cross(axis_unit, [0.0, 0.0, 1.0])
        radial_x /= np.linalg.norm(radial_x)
        radial_z = np.cross(axis_unit, radial_x)
        zero_frame = np.array(
            [
                axis_point + axis_unit * 10.0 + radial_x * 5.0 + radial_z * 2.0,
                axis_point + axis_unit * 30.0 - radial_x * 7.0 + radial_z * 4.0,
                axis_point + axis_unit * 18.0 + radial_x * 3.0 - radial_z * 6.0,
            ]
        )
        expected = align_points_to_axis_frame(
            zero_frame,
            axis_point_mm=axis_point,
            axis_direction=axis_direction,
        )

        registered = []
        for registration_angle in (0.0, 90.0, 180.0, 270.0):
            captured = rotate_points_about_axis(
                zero_frame,
                angle_deg=registration_angle,
                axis_point_mm=axis_point,
                axis_direction=axis_direction,
            )
            restored = process_capture_geometry(
                captured,
                angle_deg=registration_angle,
                axis_point_mm=axis_point,
                axis_direction=axis_direction,
                radius_mm=100.0,
                margin_mm=0.0,
                min_height_mm=0.0,
                max_height_mm=100.0,
                voxel_mm=0.0,
                neighbors=0,
            )
            registered.append(
                align_points_to_axis_frame(
                    restored,
                    axis_point_mm=axis_point,
                    axis_direction=axis_direction,
                )
            )

        for frame in registered:
            np.testing.assert_allclose(frame, expected, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
