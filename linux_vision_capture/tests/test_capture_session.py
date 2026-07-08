from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from capture_session import FourAngleCaptureService, SCAN_ANGLES


class FakeMotionBackend:
    name = "fake"

    def __init__(self) -> None:
        self.homed_axes: list[tuple[str, ...]] = []
        self.relative_moves: list[float] = []
        self.angle = 0.0

    def snapshot(self) -> dict[str, object]:
        return {
            "rtthread": {"amp": "fake-live", "stepper_abi": "live"},
            "motion": {
                "turntable": {"actual": self.angle, "target": self.angle, "moving": False, "fault": False, "unit": "deg"},
                "height": {"actual": 123.0, "target": 123.0, "moving": False, "fault": False, "unit": "mm"},
                "pan": {"actual": 0.0, "target": 0.0, "moving": False, "fault": False, "unit": "deg"},
                "tilt": {"actual": 0.0, "target": 0.0, "moving": False, "fault": False, "unit": "deg"},
            },
        }

    def home_axes(self, axes: tuple[str, ...]) -> dict[str, object]:
        self.homed_axes.append(axes)
        if "turntable" in axes:
            self.angle = 0.0
        return {"ok": True, "results": {axis: {"ok": True, "mode": "software-zero"} for axis in axes}}

    def move_turntable_relative(self, delta_deg: float) -> dict[str, object]:
        self.relative_moves.append(delta_deg)
        self.angle = (self.angle + delta_deg) % 360.0
        return {"ok": True, "delta_deg": delta_deg, "target": self.angle}


class CaptureSessionTests(unittest.TestCase):
    def test_scan_angles_are_fixed_to_four_cardinal_positions(self) -> None:
        self.assertEqual(SCAN_ANGLES, (0.0, 90.0, 180.0, 270.0))

    def test_scan4_soft_zeros_turntable_captures_four_angles_and_moves_three_times(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = FakeMotionBackend()
            captured_angles: list[float] = []

            def fake_capture(*, angle_deg: float, rgb_path: Path, depth_path: Path, depth_raw_path: Path, ply_path: Path) -> dict[str, object]:
                captured_angles.append(angle_deg)
                for path in (rgb_path, depth_path, depth_raw_path, ply_path):
                    path.write_text(f"{angle_deg:g}", encoding="utf-8")
                return {"points": 5}

            merged: list[Path] = []

            def fake_merge(session_dir: Path, output_path: Path) -> dict[str, object]:
                merged.append(session_dir)
                output_path.write_text("merged", encoding="utf-8")
                return {"ok": True, "output": str(output_path)}

            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=fake_merge,
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertTrue(result["ok"])
            self.assertEqual(backend.homed_axes, [("turntable",)])
            self.assertEqual(backend.relative_moves, [90.0, 90.0, 90.0])
            self.assertEqual(captured_angles, [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(len(merged), 1)

            session_path = Path(result["session_dir"])
            session = json.loads((session_path / "session.json").read_text(encoding="utf-8"))
            self.assertEqual([capture["angle_deg"] for capture in session["captures"]], [0.0, 90.0, 180.0, 270.0])
            self.assertEqual(session["motion_limits"]["height_mm"], [0.0, 399.0])
            self.assertEqual(session["motion_limits"]["turntable_scan_angles_deg"], [0.0, 90.0, 180.0, 270.0])

    def test_scan4_rejects_reentry_while_busy(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = FakeMotionBackend()
            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=lambda **_kwargs: {"points": 0},
                sleep_func=lambda _seconds: None,
            )

            service._busy = True

            result = service.scan_four_angles()

            self.assertFalse(result["ok"])
            self.assertIn("already running", result["error"])
            self.assertEqual(backend.homed_axes, [])

    def test_scan4_uses_direct_software_zero_when_backend_has_targets(self) -> None:
        class Targets:
            turntable_deg = 123.0

        class BackendWithTargets(FakeMotionBackend):
            def __init__(self) -> None:
                super().__init__()
                self.targets = Targets()

        with tempfile.TemporaryDirectory() as tmp:
            xtion_dir = Path(tmp)
            backend = BackendWithTargets()

            def fake_capture(*, angle_deg: float, rgb_path: Path, depth_path: Path, depth_raw_path: Path, ply_path: Path) -> dict[str, object]:
                for path in (rgb_path, depth_path, depth_raw_path, ply_path):
                    path.write_text(f"{angle_deg:g}", encoding="utf-8")
                return {"points": 5}

            service = FourAngleCaptureService(
                xtion_dir=xtion_dir,
                motion_backend=backend,
                capture_func=fake_capture,
                merge_func=lambda session_dir, output_path: {"ok": True},
                sleep_func=lambda _seconds: None,
            )

            result = service.scan_four_angles()

            self.assertTrue(result["ok"])
            self.assertEqual(backend.targets.turntable_deg, 0.0)
            self.assertEqual(backend.homed_axes, [])


if __name__ == "__main__":
    unittest.main()
