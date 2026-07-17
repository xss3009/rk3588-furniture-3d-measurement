import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from turntable_calibration import (
    CalibrationError,
    load_turntable_roi,
    parse_turntable_roi_json,
    validate_pose_tolerance,
    validate_turntable_roi,
)


def valid_config() -> dict:
    return {
        "schema": "turntable_roi",
        "version": 1,
        "units": "mm",
        "axis": {
            "point_mm": [10.0, 20.0, 30.0],
            "direction": [0.0, 2.0, 0.0],
            "angle_sign": 1,
        },
        "pose": {
            "height_mm": 375.0,
            "pan_deg": 0.0,
            "tilt_deg": 65.0,
        },
        "roi": {
            "diameter_mm": 250.0,
            "radius_mm": 125.0,
            "edge_margin_mm": 3.0,
            "min_height_mm": 5.0,
            "max_height_mm": 400.0,
        },
    }


class TurntableCalibrationTests(unittest.TestCase):
    def test_repository_calibration_uses_selected_capture_pose(self):
        calibration_path = Path(__file__).resolve().parents[1] / "turntable_roi.json"

        calibration = load_turntable_roi(calibration_path)

        np.testing.assert_allclose(
            calibration.axis.point_mm,
            (-8.137, -21.6741, 678.9162),
            atol=0.75,
        )
        np.testing.assert_allclose(
            calibration.axis.direction,
            (0.0246765, 0.8118189, -0.5833877),
            atol=0.01,
        )
        self.assertEqual(calibration.axis.angle_sign, -1)
        self.assertEqual(calibration.pose.height_mm, 390.0)
        self.assertEqual(calibration.pose.pan_deg, -0.5)
        self.assertEqual(calibration.pose.tilt_deg, 62.0)
        self.assertEqual(calibration.roi.min_height_mm, 5.0)

    def test_45_degree_tilt_is_a_supported_capture_pose(self):
        config = valid_config()
        config["pose"]["tilt_deg"] = 45.0

        calibration = validate_turntable_roi(config)

        self.assertEqual(calibration.pose.tilt_deg, 45.0)
    def test_validate_v1_config_normalizes_axis_direction(self):
        source = valid_config()

        calibration = validate_turntable_roi(source)

        self.assertEqual(calibration.version, 1)
        self.assertEqual(calibration.axis.point_mm, (10.0, 20.0, 30.0))
        self.assertEqual(calibration.axis.direction, (0.0, 1.0, 0.0))
        self.assertEqual(calibration.axis.angle_sign, 1)
        self.assertEqual(calibration.roi.effective_radius_mm, 122.0)
        self.assertEqual(calibration.pose.height_mm, 375.0)
        self.assertEqual(calibration.pose.pan_deg, 0.0)
        self.assertEqual(calibration.pose.tilt_deg, 65.0)
        self.assertEqual(calibration.pose_tolerance.height_mm, 0.5)
        self.assertEqual(calibration.pose_tolerance.pan_deg, 0.5)
        self.assertEqual(calibration.pose_tolerance.tilt_deg, 0.5)
        self.assertEqual(source["axis"]["direction"], [0.0, 2.0, 0.0])

    def test_parse_and_load_turntable_roi_json(self):
        payload = json.dumps(valid_config())

        parsed = parse_turntable_roi_json(payload)
        with tempfile.TemporaryDirectory() as tmpdir:
            path = Path(tmpdir) / "turntable_roi.json"
            path.write_text(payload, encoding="utf-8")
            loaded = load_turntable_roi(path)

        self.assertEqual(parsed, loaded)

    def test_rejects_unknown_schema_version(self):
        config = valid_config()
        config["version"] = 2

        with self.assertRaisesRegex(CalibrationError, "version"):
            validate_turntable_roi(config)

    def test_v1_schema_rejects_unknown_fields(self):
        for section, field in (
            (None, "unexpected"),
            ("axis", "unexpected"),
            ("pose", "unexpected"),
            ("roi", "raduis_mm"),
            ("pose_tolerance", "angle_degrees"),
        ):
            with self.subTest(section=section):
                config = valid_config()
                if section == "pose_tolerance":
                    config[section] = {}
                target = config if section is None else config[section]
                target[field] = 1
                with self.assertRaisesRegex(CalibrationError, "unknown"):
                    validate_turntable_roi(config)

    def test_rejects_pose_outside_fixed_candidates(self):
        for field, invalid_value in (("height_mm", 399.0), ("tilt_deg", 63.1)):
            with self.subTest(field=field):
                config = valid_config()
                config["pose"][field] = invalid_value
                with self.assertRaisesRegex(CalibrationError, field):
                    validate_turntable_roi(config)

    def test_rejects_nonstandard_roi_dimensions(self):
        for field, invalid_value in (
            ("diameter_mm", 251.0),
            ("radius_mm", 124.0),
            ("edge_margin_mm", 4.0),
            ("min_height_mm", 0.0),
            ("max_height_mm", 401.0),
        ):
            with self.subTest(field=field):
                config = valid_config()
                config["roi"][field] = invalid_value
                with self.assertRaisesRegex(CalibrationError, field):
                    validate_turntable_roi(config)

    def test_rejects_zero_axis_and_nonfinite_numbers(self):
        zero_axis = valid_config()
        zero_axis["axis"]["direction"] = [0.0, 0.0, 0.0]
        with self.assertRaisesRegex(CalibrationError, "direction"):
            validate_turntable_roi(zero_axis)

        nonfinite = valid_config()
        nonfinite["axis"]["point_mm"][0] = float("nan")
        with self.assertRaisesRegex(CalibrationError, "point_mm"):
            validate_turntable_roi(nonfinite)

    def test_rejects_invalid_axis_angle_sign(self):
        for invalid in (0, 2, -2, 1.0, True):
            with self.subTest(invalid=invalid):
                config = valid_config()
                config["axis"]["angle_sign"] = invalid
                with self.assertRaisesRegex(CalibrationError, "angle_sign"):
                    validate_turntable_roi(config)

    def test_pose_tolerance_accepts_pose_within_limits(self):
        calibration = validate_turntable_roi(valid_config())

        result = validate_pose_tolerance(
            calibration,
            height_mm=375.5,
            pan_deg=0.5,
            tilt_deg=65.5,
        )

        self.assertEqual(result.height_error_mm, 0.5)
        self.assertEqual(result.pan_error_deg, 0.5)
        self.assertEqual(result.tilt_error_deg, 0.5)

    def test_pose_tolerance_rejects_each_out_of_tolerance_axis(self):
        calibration = validate_turntable_roi(valid_config())

        for field, actual in (
            ("height", (375.501, 0.0, 65.0)),
            ("pan", (375.0, 0.501, 65.0)),
            ("tilt", (375.0, 0.0, 65.501)),
        ):
            with self.subTest(field=field):
                with self.assertRaisesRegex(CalibrationError, field):
                    validate_pose_tolerance(
                        calibration,
                        height_mm=actual[0],
                        pan_deg=actual[1],
                        tilt_deg=actual[2],
                    )


if __name__ == "__main__":
    unittest.main()
