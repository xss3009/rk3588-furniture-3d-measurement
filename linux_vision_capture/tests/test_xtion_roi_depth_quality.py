from __future__ import annotations

import hashlib
import inspect
import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import xtion_pointcloud_capture


def _turntable_roi_payload() -> dict[str, object]:
    return {
        "schema": "turntable_roi",
        "version": 1,
        "units": "mm",
        "axis": {
            "point_mm": [0.0, 0.0, 1000.0],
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


class _Frame:
    def __init__(
        self,
        kind: str,
        timestamp_us: int,
        frame_index: int,
        depth: np.ndarray,
    ) -> None:
        self.kind = kind
        self.timestamp = timestamp_us
        self.frameIndex = frame_index
        self.depth = depth
        self.height, self.width = depth.shape

    def get_buffer_as_uint8(self) -> bytes:
        return np.zeros((self.height, self.width, 3), dtype=np.uint8).tobytes()

    def get_buffer_as_uint16(self) -> bytes:
        return self.depth.tobytes()


class _Stream:
    def __init__(self, kind: str, depth: np.ndarray) -> None:
        self.kind = kind
        self.depth = depth
        self.read_count = 0

    def set_video_mode(self, _mode: object) -> None:
        pass

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def close(self) -> None:
        pass

    def read_frame(self) -> _Frame:
        self.read_count += 1
        offset_us = 0 if self.kind == "color" else 5_000
        return _Frame(
            self.kind,
            1_000_000 + offset_us,
            self.read_count,
            self.depth,
        )


class _Device:
    def __init__(self, depth: np.ndarray) -> None:
        self.color = _Stream("color", depth)
        self.depth = _Stream("depth", depth)

    def create_color_stream(self) -> _Stream:
        return self.color

    def create_depth_stream(self) -> _Stream:
        return self.depth

    def is_image_registration_mode_supported(self, _mode: object) -> bool:
        return True

    def set_image_registration_mode(self, _mode: object) -> None:
        pass

    def set_depth_color_sync_enabled(self, _enabled: bool) -> None:
        pass

    def close(self) -> None:
        pass


class _OpenNI:
    IMAGE_REGISTRATION_DEPTH_TO_COLOR = 1

    def __init__(self, depth: np.ndarray, projector: object | None = None) -> None:
        self.device = _Device(depth)
        self.Device = SimpleNamespace(open_any=lambda: self.device)
        self.wait_index = 0
        self.projector = projector or (
            lambda x, y, z: (12.0 + x / 25.0, 18.0 - y / 40.0, z)
        )

    def initialize(self, _path: str) -> None:
        pass

    def unload(self) -> None:
        pass

    def VideoMode(self, **kwargs: object) -> dict[str, object]:
        return dict(kwargs)

    def wait_for_any_stream(self, _streams: list[_Stream], _timeout_ms: int) -> int:
        index = self.wait_index % 2
        self.wait_index += 1
        return index

    def convert_depth_to_world(
        self, _stream: object, x: float, y: float, z: float
    ) -> tuple[float, float, float]:
        return x, y, z

    def convert_world_to_depth(
        self, _stream: object, x: float, y: float, z: float
    ) -> tuple[float, float, float]:
        return self.projector(x, y, z)


def _primesense_modules(openni: _OpenNI) -> dict[str, object]:
    c_api = SimpleNamespace(
        OniPixelFormat=SimpleNamespace(
            ONI_PIXEL_FORMAT_RGB888=1,
            ONI_PIXEL_FORMAT_DEPTH_1_MM=100,
        )
    )
    return {"primesense": SimpleNamespace(openni2=openni, _openni2=c_api)}


class XtionRoiDepthQualityTests(unittest.TestCase):
    def assert_has_roi_availability_contract(self, stats: dict[str, object]) -> None:
        self.assertIn("roi_depth_available", stats)
        self.assertIn("roi_depth_unavailable_reason", stats)
        self.assertIn("roi_depth_source", stats)
        self.assertIn("roi_depth_evidence", stats)
        evidence = stats["roi_depth_evidence"]
        self.assertIn("calibration_valid", evidence)
        self.assertIn("projection_available", evidence)
        self.assertIn("projection_inside_frame", evidence)
        self.assertIn("mask_area_valid", evidence)
        self.assertIn("mask_pixels", evidence)
        self.assertIn("projected_pixel_count", evidence)
        self.assertIn("depth_valid_count", evidence)
        self.assertIn("deprojection_valid_count", evidence)
        self.assertIn("cylinder_valid_count", evidence)
        self.assertIn("ratio_denominator", evidence)
        self.assertIn("ratio_denominator_field", evidence)
        self.assertIn("calibration_sha256", evidence)
        self.assertIn("rejection_reason", evidence)

    def _projection(self) -> dict[str, object]:
        depth = np.zeros((24, 24), dtype=np.uint16)
        with tempfile.TemporaryDirectory() as tmp:
            calibration_path = Path(tmp) / "turntable_roi.json"
            calibration_path.write_text(
                json.dumps(_turntable_roi_payload()),
                encoding="utf-8",
            )
            openni = _OpenNI(depth)
            projection = xtion_pointcloud_capture.build_turntable_roi_projection_mask(
                image_shape=depth.shape,
                calibration_path=calibration_path,
                projector=openni.convert_world_to_depth,
                depth_stream=openni.device.depth,
            )
        self.assertTrue(projection["available"])
        return projection

    def _evaluate_3d(
        self,
        depth: np.ndarray,
        projection: dict[str, object],
        **kwargs: object,
    ) -> dict[str, object]:
        parameters = inspect.signature(
            xtion_pointcloud_capture.evaluate_roi_depth_quality
        ).parameters
        self.assertIn("world_points_mm", parameters)
        self.assertIn("depth_scale_mm_per_unit", parameters)
        self.assertIn("world_points_coordinate_frame", parameters)
        return xtion_pointcloud_capture.evaluate_roi_depth_quality(
            depth,
            projection,
            **kwargs,
        )

    def _capture(
        self,
        depth: np.ndarray,
        *,
        calibration: dict[str, object] | None = None,
        projector: object | None = None,
    ) -> tuple[dict[str, object], str]:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            calibration_path = root / "turntable_roi.json"
            if calibration is not None:
                calibration_path.write_text(json.dumps(calibration), encoding="utf-8")
            openni = _OpenNI(depth, projector)

            with mock.patch.object(
                xtion_pointcloud_capture,
                "DEFAULT_TURNTABLE_ROI_PATH",
                calibration_path,
                create=True,
            ), mock.patch.object(
                xtion_pointcloud_capture,
                "ensure_primesense_import_path",
                return_value=True,
            ), mock.patch.dict(sys.modules, _primesense_modules(openni)):
                stats = xtion_pointcloud_capture.capture_rgb_depth_ply(
                    rgb_path=root / "rgb.png",
                    depth_path=root / "depth.png",
                    depth_raw_path=root / "depth.tiff",
                    ply_path=root / "capture.ply",
                    color_width=24,
                    color_height=24,
                    depth_width=24,
                    depth_height=24,
                    warmup=0,
                )
            return stats, str(calibration_path)

    def test_valid_background_cannot_hide_fully_invalid_turntable_roi(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)
        depth[6:20, 6:20] = 0
        stats, calibration_path = self._capture(
            depth,
            calibration=_turntable_roi_payload(),
        )

        self.assertEqual(stats["roi_depth_scope"], "turntable_roi_projection")
        self.assert_has_roi_availability_contract(stats)
        self.assertTrue(stats["roi_depth_available"])
        self.assertIsNone(stats["roi_depth_unavailable_reason"])
        self.assertEqual(stats["roi_depth_source"], "turntable_roi_calibration")
        self.assertEqual(stats["roi_depth_valid_pixels"], 0)
        self.assertGreaterEqual(stats["roi_depth_total_pixels"], 64)
        self.assertEqual(stats["roi_depth_valid_ratio"], 0.0)
        self.assertEqual(stats["roi_depth_evidence"]["diameter_mm"], 250.0)
        self.assertEqual(stats["roi_depth_evidence"]["calibration_path"], calibration_path)
        self.assertTrue(stats["roi_depth_evidence"]["calibration_valid"])
        self.assertTrue(stats["roi_depth_evidence"]["projection_available"])
        self.assertTrue(stats["roi_depth_evidence"]["projection_inside_frame"])
        self.assertTrue(stats["roi_depth_evidence"]["mask_area_valid"])

    def test_projected_roi_filled_by_far_wall_has_zero_cylinder_valid_ratio(self) -> None:
        calibration = _turntable_roi_payload()
        depth = np.full((24, 24), 2000, dtype=np.uint16)

        stats, calibration_path = self._capture(depth, calibration=calibration)

        evidence = stats["roi_depth_evidence"]
        expected_hash = hashlib.sha256(
            json.dumps(calibration).encode("utf-8")
        ).hexdigest()
        self.assertTrue(stats["roi_depth_available"])
        self.assertEqual(stats["roi_depth_valid_ratio"], 0.0)
        self.assertEqual(stats["roi_depth_valid_pixels"], 0)
        self.assertEqual(stats["roi_depth_total_pixels"], evidence["projected_pixel_count"])
        self.assertEqual(evidence["depth_valid_count"], evidence["projected_pixel_count"])
        self.assertEqual(evidence["cylinder_valid_count"], 0)
        self.assertEqual(evidence["ratio_denominator"], evidence["projected_pixel_count"])
        self.assertEqual(evidence["ratio_denominator_field"], "projected_pixel_count")
        self.assertEqual(evidence["calibration_path"], calibration_path)
        self.assertEqual(evidence["calibration_sha256"], expected_hash)
        self.assertEqual(
            evidence["rejected_pixel_counts"]["outside_finite_cylinder"],
            evidence["projected_pixel_count"],
        )
        self.assertIsNone(evidence["rejection_reason"])

    def test_ratio_counts_cylinder_points_but_rejects_wall_at_same_projected_pixels(self) -> None:
        depth = np.full((24, 24), 2000, dtype=np.uint16)
        depth[:, :12] = 1000

        stats, _ = self._capture(depth, calibration=_turntable_roi_payload())

        evidence = stats["roi_depth_evidence"]
        self.assertTrue(stats["roi_depth_available"])
        self.assertIn("depth_valid_count", evidence)
        self.assertIn("projected_pixel_count", evidence)
        self.assertEqual(evidence["depth_valid_count"], evidence["projected_pixel_count"])
        self.assertGreater(evidence["cylinder_valid_count"], 0)
        self.assertLess(evidence["cylinder_valid_count"], evidence["depth_valid_count"])
        self.assertEqual(stats["roi_depth_valid_pixels"], evidence["cylinder_valid_count"])
        self.assertAlmostEqual(
            stats["roi_depth_valid_ratio"],
            evidence["cylinder_valid_count"] / evidence["projected_pixel_count"],
        )
        self.assertGreater(stats["roi_depth_valid_ratio"], 0.3)
        self.assertLess(stats["roi_depth_valid_ratio"], 0.7)

    def test_fully_valid_roi_reports_one_even_when_background_is_invalid(self) -> None:
        depth = np.zeros((24, 24), dtype=np.uint16)
        depth[6:20, 6:20] = 1000

        stats, _ = self._capture(depth, calibration=_turntable_roi_payload())

        self.assert_has_roi_availability_contract(stats)
        self.assertTrue(stats["roi_depth_available"])
        self.assertGreaterEqual(stats["roi_depth_total_pixels"], 64)
        self.assertEqual(stats["roi_depth_valid_pixels"], stats["roi_depth_total_pixels"])
        self.assertEqual(stats["roi_depth_valid_ratio"], 1.0)

    def test_partially_valid_roi_uses_mask_pixels_as_denominator(self) -> None:
        depth = np.zeros((24, 24), dtype=np.uint16)
        yy, xx = np.indices(depth.shape)
        depth[6:20, 6:20] = np.where((yy[6:20, 6:20] + xx[6:20, 6:20]) % 2, 1000, 0)

        stats, _ = self._capture(depth, calibration=_turntable_roi_payload())

        self.assert_has_roi_availability_contract(stats)
        self.assertTrue(stats["roi_depth_available"])
        self.assertGreater(stats["roi_depth_valid_pixels"], 0)
        self.assertLess(stats["roi_depth_valid_pixels"], stats["roi_depth_total_pixels"])
        self.assertAlmostEqual(
            stats["roi_depth_valid_ratio"],
            stats["roi_depth_valid_pixels"] / stats["roi_depth_total_pixels"],
        )
        self.assertGreater(stats["roi_depth_valid_ratio"], 0.45)
        self.assertLess(stats["roi_depth_valid_ratio"], 0.55)

    def test_missing_deprojection_capability_reports_unavailable(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)
        projection = self._projection()

        stats = self._evaluate_3d(
            depth,
            projection,
            world_points_mm=None,
            depth_scale_mm_per_unit=1.0,
            world_points_coordinate_frame="openni_depth_camera_world_mm",
        )

        evidence = stats["roi_depth_evidence"]
        self.assertFalse(stats["roi_depth_available"])
        self.assertIsNone(stats["roi_depth_valid_ratio"])
        self.assertIn("camera_intrinsics_unavailable", stats["roi_depth_unavailable_reason"])
        self.assertEqual(evidence["depth_valid_count"], evidence["projected_pixel_count"])
        self.assertEqual(evidence["cylinder_valid_count"], 0)
        self.assertEqual(evidence["rejection_reason"], stats["roi_depth_unavailable_reason"])

    def test_invalid_depth_scale_reports_unavailable(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)
        projection = self._projection()
        world_points = np.zeros(depth.shape + (3,), dtype=np.float32)

        for invalid_scale in (0.0, float("nan"), 0.001, True):
            with self.subTest(depth_scale_mm_per_unit=invalid_scale):
                stats = self._evaluate_3d(
                    depth,
                    projection,
                    world_points_mm=world_points,
                    depth_scale_mm_per_unit=invalid_scale,
                    world_points_coordinate_frame="openni_depth_camera_world_mm",
                )

                self.assertFalse(stats["roi_depth_available"])
                self.assertIsNone(stats["roi_depth_valid_ratio"])
                self.assertIn("depth_scale", stats["roi_depth_unavailable_reason"])
                self.assertEqual(
                    stats["roi_depth_evidence"]["rejection_reason"],
                    stats["roi_depth_unavailable_reason"],
                )

    def test_coordinate_frame_mismatch_reports_unavailable(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)
        projection = self._projection()
        world_points = np.zeros(depth.shape + (3,), dtype=np.float32)

        stats = self._evaluate_3d(
            depth,
            projection,
            world_points_mm=world_points,
            depth_scale_mm_per_unit=1.0,
            world_points_coordinate_frame="color_optical_frame",
        )

        self.assertFalse(stats["roi_depth_available"])
        self.assertIsNone(stats["roi_depth_valid_ratio"])
        self.assertIn("coordinate_frame_mismatch", stats["roi_depth_unavailable_reason"])

    def test_nonfinite_depth_and_world_points_are_excluded(self) -> None:
        depth = np.full((24, 24), 1000.0, dtype=np.float32)
        projection = self._projection()
        yy, xx = np.indices(depth.shape)
        world_points = np.stack(
            (xx.astype(np.float32), yy.astype(np.float32), depth.copy()),
            axis=2,
        )
        mask_y, mask_x = np.nonzero(projection["mask"])
        depth[mask_y[0], mask_x[0]] = float("nan")
        world_points[mask_y[1], mask_x[1], 0] = float("inf")

        stats = self._evaluate_3d(
            depth,
            projection,
            world_points_mm=world_points,
            depth_scale_mm_per_unit=1.0,
            world_points_coordinate_frame="openni_depth_camera_world_mm",
        )

        evidence = stats["roi_depth_evidence"]
        self.assertTrue(stats["roi_depth_available"])
        self.assertEqual(evidence["depth_valid_count"], evidence["projected_pixel_count"] - 1)
        self.assertEqual(
            evidence["deprojection_valid_count"],
            evidence["projected_pixel_count"] - 2,
        )
        self.assertEqual(evidence["cylinder_valid_count"], evidence["projected_pixel_count"] - 2)
        self.assertEqual(evidence["rejected_pixel_counts"]["invalid_depth"], 1)
        self.assertEqual(evidence["rejected_pixel_counts"]["invalid_world_point"], 1)
        self.assertAlmostEqual(
            stats["roi_depth_valid_ratio"],
            (evidence["projected_pixel_count"] - 2) / evidence["projected_pixel_count"],
        )

    def test_missing_calibration_reports_unavailable_instead_of_using_full_frame(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)

        stats, calibration_path = self._capture(depth, calibration=None)

        self.assert_has_roi_availability_contract(stats)
        self.assertFalse(stats["roi_depth_available"])
        self.assertIsNone(stats["roi_depth_valid_ratio"])
        self.assertEqual(stats["roi_depth_valid_pixels"], 0)
        self.assertEqual(stats["roi_depth_total_pixels"], 0)
        self.assertIn("calibration_unavailable", stats["roi_depth_unavailable_reason"])
        self.assertEqual(stats["roi_depth_evidence"]["calibration_path"], calibration_path)
        self.assertFalse(stats["roi_depth_evidence"]["calibration_valid"])
        self.assertFalse(stats["roi_depth_evidence"]["projection_available"])

    def test_invalid_calibration_reports_unavailable_reason(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)
        calibration = _turntable_roi_payload()
        calibration["roi"] = dict(calibration["roi"], diameter_mm=251.0)

        stats, _ = self._capture(depth, calibration=calibration)

        self.assert_has_roi_availability_contract(stats)
        self.assertFalse(stats["roi_depth_available"])
        self.assertIsNone(stats["roi_depth_valid_ratio"])
        self.assertIn("calibration_invalid", stats["roi_depth_unavailable_reason"])
        self.assertIn("diameter_mm", stats["roi_depth_unavailable_reason"])

    def test_projection_outside_frame_reports_unavailable_reason(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)

        stats, _ = self._capture(
            depth,
            calibration=_turntable_roi_payload(),
            projector=lambda x, y, z: (112.0 + x / 25.0, 18.0 - y / 40.0, z),
        )

        self.assert_has_roi_availability_contract(stats)
        self.assertFalse(stats["roi_depth_available"])
        self.assertIsNone(stats["roi_depth_valid_ratio"])
        self.assertIn("projection_out_of_frame", stats["roi_depth_unavailable_reason"])
        self.assertFalse(stats["roi_depth_evidence"]["projection_inside_frame"])

    def test_projected_area_below_minimum_reports_unavailable_reason(self) -> None:
        depth = np.full((24, 24), 1000, dtype=np.uint16)

        stats, _ = self._capture(
            depth,
            calibration=_turntable_roi_payload(),
            projector=lambda x, y, z: (12.0 + x / 10_000.0, 12.0 + y / 10_000.0, z),
        )

        self.assert_has_roi_availability_contract(stats)
        self.assertFalse(stats["roi_depth_available"])
        self.assertIsNone(stats["roi_depth_valid_ratio"])
        self.assertIn("projected_area_too_small", stats["roi_depth_unavailable_reason"])
        self.assertTrue(stats["roi_depth_evidence"]["projection_inside_frame"])
        self.assertFalse(stats["roi_depth_evidence"]["mask_area_valid"])
        self.assertLess(
            stats["roi_depth_evidence"]["mask_pixels"],
            stats["roi_depth_evidence"]["minimum_mask_pixels"],
        )


if __name__ == "__main__":
    unittest.main()
