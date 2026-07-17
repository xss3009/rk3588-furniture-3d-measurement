from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest import mock

import numpy as np


REPO_ROOT = Path(__file__).resolve().parents[2]
VISION_ROOT = REPO_ROOT / "linux_vision_capture"
DASHBOARD_ROOT = REPO_ROOT / "linux_dashboard"
for module_dir in (REPO_ROOT, VISION_ROOT, DASHBOARD_ROOT):
    if str(module_dir) not in sys.path:
        sys.path.insert(0, str(module_dir))
if "termios" not in sys.modules:
    sys.modules["termios"] = types.ModuleType("termios")

from capture_session import FourAngleCaptureService, SESSION_SCHEMA_VERSION
import dashboard_server
from turntable_scan import build_measurement_summary


class ResultPipelineEndToEndTests(unittest.TestCase):
    @staticmethod
    def _measured_cloud() -> np.ndarray:
        x, z = np.meshgrid(np.linspace(-50.0, 50.0, 24), np.linspace(-30.0, 30.0, 24))
        y = 40.0 + 1.5 * np.sin(x / 12.0) * np.cos(z / 10.0)
        return np.column_stack((x.ravel(), y.ravel(), z.ravel()))

    def test_ply_measurement_session_api_and_ui_contract_are_consistent(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            session_dir = root / "sessions" / "measured"
            session_dir.mkdir(parents=True)
            session = {
                "schema_version": SESSION_SCHEMA_VERSION,
                "session_id": "measured",
                "captures": [{"angle_deg": angle} for angle in (0, 90, 180, 270)],
            }
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")
            measurement = build_measurement_summary(self._measured_cloud())

            def merge_with_measurement(_session_dir: Path, output_path: Path) -> dict[str, object]:
                output_path.write_text("ply\n", encoding="ascii")
                return {
                    "ok": True,
                    "output": str(output_path),
                    "measurement": {**measurement, "output_ply": str(output_path)},
                    "processing": {
                        "pointcloud": {"available": True, "source": "npu_mask", "reason": ""},
                        "measurement": {"available": True, "reason": ""},
                        "npu": {"mode": "required", "success": True, "fallback_used": False},
                    },
                }

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=object(),
                merge_func=merge_with_measurement,
            )
            service.current_session_dir = session_dir
            merge_result = service.merge_current_session()
            persisted_session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            persisted_measurement = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))

            with mock.patch.object(dashboard_server, "RESULTS_DIR", root / "sessions"):
                api_payload = dashboard_server.list_capture_results()

        self.assertTrue(merge_result["ok"])
        self.assertEqual(persisted_measurement, persisted_session["measurement"])
        self.assertTrue(persisted_session["npu"]["success"])
        self.assertEqual(persisted_measurement["coordinate_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(
            persisted_measurement["axis_mapping"],
            {"length": "X", "width": "Z", "height": "Y"},
        )
        self.assertTrue(persisted_measurement["size_ready"])
        self.assertTrue(persisted_measurement["warp_available"])
        result = api_payload["results"][0]
        self.assertTrue(result["ply_available"])
        self.assertTrue(result["measurement_available"])
        self.assertTrue(result["warp_available"])
        self.assertEqual(result["length_mm"], persisted_measurement["size_mm_xyz"][0])
        self.assertEqual(result["width_mm"], persisted_measurement["size_mm_xyz"][2])
        self.assertEqual(result["height_mm"], persisted_measurement["size_mm_xyz"][1])
        self.assertEqual(result["warp_mm"], persisted_measurement["warp_mm"])

        app_js = (DASHBOARD_ROOT / "static" / "app.js").read_text(encoding="utf-8")
        self.assertIn("item.ply_available", app_js)
        self.assertIn("item.measurement_available", app_js)
        self.assertIn("item.warp_available", app_js)
        self.assertIn("item.measurement_reason", app_js)
        self.assertIn("item.warp_reason", app_js)

    def test_unavailable_measurement_reaches_api_as_null_not_zero(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            session_dir = root / "sessions" / "unavailable"
            session_dir.mkdir(parents=True)
            session = {
                "schema_version": SESSION_SCHEMA_VERSION,
                "session_id": "unavailable",
                "captures": [{"angle_deg": angle} for angle in (0, 90, 180, 270)],
            }
            (session_dir / "session.json").write_text(json.dumps(session), encoding="utf-8")

            def merge_without_measurement(_session_dir: Path, output_path: Path) -> dict[str, object]:
                output_path.write_text("ply\n", encoding="ascii")
                return {"ok": True, "output": str(output_path)}

            service = FourAngleCaptureService(
                xtion_dir=root,
                motion_backend=object(),
                merge_func=merge_without_measurement,
            )
            service.current_session_dir = session_dir
            merge_result = service.merge_current_session()
            persisted_session = json.loads((session_dir / "session.json").read_text(encoding="utf-8"))
            persisted_measurement = json.loads((session_dir / "measurement.json").read_text(encoding="utf-8"))
            with mock.patch.object(dashboard_server, "RESULTS_DIR", root / "sessions"):
                result = dashboard_server.list_capture_results()["results"][0]

        self.assertTrue(merge_result["ok"])
        self.assertEqual(persisted_measurement, persisted_session["measurement"])
        self.assertFalse(persisted_session["foreground_available"])
        self.assertFalse(persisted_session["final_result_available"])
        self.assertEqual(persisted_session["merged_ply"], "")
        self.assertEqual(persisted_measurement["state"], "unavailable")
        self.assertFalse(persisted_measurement["size_ready"])
        self.assertFalse(persisted_measurement["warp_available"])
        self.assertIsNone(persisted_measurement["coordinate_frame"])
        self.assertIsNone(persisted_measurement["axis_mapping"])
        self.assertIsNone(persisted_measurement["size_mm"])
        self.assertIsNone(persisted_measurement["warp_mm"])
        self.assertTrue(result["ply_available"])
        self.assertEqual(result["ply_kind"], "debug_merged")
        self.assertFalse(result["measurement_available"])
        self.assertFalse(result["warp_available"])
        self.assertIsNone(result["length_mm"])
        self.assertIsNone(result["width_mm"])
        self.assertIsNone(result["height_mm"])
        self.assertIsNone(result["warp_mm"])


if __name__ == "__main__":
    unittest.main()
