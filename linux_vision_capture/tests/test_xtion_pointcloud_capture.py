from __future__ import annotations

from pathlib import Path
from contextlib import redirect_stdout
import io
import json
import os
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import xtion_pointcloud_capture
from xtion_pointcloud_capture import (
    capture_rgb_depth_ply,
    depth_to_world_points,
    ensure_primesense_import_path,
    write_ascii_ply,
)


class FakeFrame:
    def __init__(self, kind: str, timestamp_us: int, frame_index: int) -> None:
        self.kind = kind
        self.timestamp = timestamp_us
        self.frameIndex = frame_index
        self.width = 2
        self.height = 2

    def get_buffer_as_uint8(self) -> bytes:
        return np.arange(12, dtype=np.uint8).tobytes()

    def get_buffer_as_uint16(self) -> bytes:
        return np.array([[1000, 1001], [0, 1002]], dtype=np.uint16).tobytes()


class FakeStream:
    def __init__(self, kind: str, *, unreadable: bool = False) -> None:
        self.kind = kind
        self.unreadable = unreadable
        self.read_count = 0

    def set_video_mode(self, _mode: object) -> None:
        pass

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def close(self) -> None:
        pass

    def read_frame(self) -> FakeFrame:
        if self.unreadable:
            raise RuntimeError("depth read failed")
        self.read_count += 1
        offset = 0 if self.kind == "color" else 5_000
        base_index = 100 if self.kind == "color" else 200
        return FakeFrame(self.kind, 1_000_000 + offset, base_index + self.read_count)


class FakeDevice:
    def __init__(self, *, unreadable_depth: bool = False) -> None:
        self.color = FakeStream("color")
        self.depth = FakeStream("depth", unreadable=unreadable_depth)
        self.registration_mode = None
        self.depth_color_sync = False

    def create_color_stream(self) -> FakeStream:
        return self.color

    def create_depth_stream(self) -> FakeStream:
        return self.depth

    def is_image_registration_mode_supported(self, _mode: object) -> bool:
        return True

    def set_image_registration_mode(self, mode: object) -> None:
        self.registration_mode = mode

    def set_depth_color_sync_enabled(self, enabled: bool) -> None:
        self.depth_color_sync = enabled


class FakeOpenNI:
    IMAGE_REGISTRATION_DEPTH_TO_COLOR = 1

    def __init__(self, *, unreadable_depth: bool = False) -> None:
        self.device = FakeDevice(unreadable_depth=unreadable_depth)
        self.open_count = 0
        self.wait_index = 0
        self.Device = SimpleNamespace(open_any=self.open_any)

    def initialize(self, _path: str) -> None:
        pass

    def unload(self) -> None:
        pass

    def open_any(self) -> FakeDevice:
        self.open_count += 1
        return self.device

    def VideoMode(self, **kwargs: object) -> dict[str, object]:
        return dict(kwargs)

    def wait_for_any_stream(self, _streams: list[FakeStream], _timeout_ms: int) -> int:
        index = self.wait_index % 2
        self.wait_index += 1
        return index

    @staticmethod
    def convert_depth_to_world(_stream: object, x: float, y: float, z: float) -> tuple[float, float, float]:
        return x, y, z


def fake_primesense_modules(openni: FakeOpenNI) -> dict[str, object]:
    c_api = SimpleNamespace(
        OniPixelFormat=SimpleNamespace(
            ONI_PIXEL_FORMAT_RGB888=1,
            ONI_PIXEL_FORMAT_DEPTH_1_MM=100,
        )
    )
    package = SimpleNamespace(openni2=openni, _openni2=c_api)
    return {"primesense": package}


class XtionPointCloudCaptureTests(unittest.TestCase):
    def test_exposure_control_uses_primesense_camera_settings_api(self) -> None:
        calls = []

        class CameraSettings:
            def set_auto_exposure(self, enabled: bool) -> None:
                calls.append(("auto", enabled))

            def set_exposure(self, value: int) -> None:
                calls.append(("value", value))

        stream = SimpleNamespace(camera=CameraSettings())

        xtion_pointcloud_capture._apply_color_exposure(stream, 200)
        xtion_pointcloud_capture._apply_color_exposure(stream, "auto")

        self.assertEqual(calls, [("auto", False), ("value", 200), ("auto", True)])

    def test_cli_defaults_use_hardware_verified_stable_dual_stream_modes(self) -> None:
        args = xtion_pointcloud_capture.build_arg_parser().parse_args([])

        self.assertEqual(args.color_width, 640)
        self.assertEqual(args.color_height, 480)
        self.assertEqual(args.color_fps, 15)
        self.assertEqual(args.depth_fps, 30)
        self.assertEqual(args.warmup, 10)
        self.assertEqual(args.max_sync_delta_ms, 50.0)
        self.assertEqual(args.capture_timeout_ms, 15000)

    def test_cli_json_mode_emits_machine_readable_stats(self) -> None:
        stats = {"points": 123, "synchronized": True}
        stdout = io.StringIO()
        with mock.patch.object(xtion_pointcloud_capture, "capture_rgb_depth_ply", return_value=stats):
            with redirect_stdout(stdout):
                result = xtion_pointcloud_capture.main(["--json"])

        self.assertEqual(result, 0)
        self.assertEqual(json.loads(stdout.getvalue()), stats)

    def test_synchronized_pair_accepts_binding_that_returns_stream_object(self) -> None:
        openni = FakeOpenNI()

        def wait_for_stream(streams: list[FakeStream], _timeout_ms: int) -> FakeStream:
            stream = streams[openni.wait_index % 2]
            openni.wait_index += 1
            return stream

        openni.wait_for_any_stream = wait_for_stream
        color, depth, metadata = xtion_pointcloud_capture._acquire_synchronized_pair(
            openni,
            openni.device.color,
            openni.device.depth,
            warmup_pairs=0,
            max_sync_delta_ms=40.0,
            timeout_ms=1000,
        )

        self.assertEqual(color.kind, "color")
        self.assertEqual(depth.kind, "depth")
        self.assertEqual(metadata["sync_delta_ms"], 5.0)

    def test_rgb_depth_capture_uses_one_registered_synchronized_device_session(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            openni = FakeOpenNI()
            with mock.patch("xtion_pointcloud_capture.ensure_primesense_import_path", return_value=True), mock.patch.dict(
                sys.modules, fake_primesense_modules(openni)
            ):
                stats = capture_rgb_depth_ply(
                    rgb_path=root / "rgb.png",
                    depth_path=root / "depth.png",
                    depth_raw_path=root / "depth.tiff",
                    ply_path=root / "capture.ply",
                    color_width=2,
                    color_height=2,
                    depth_width=2,
                    depth_height=2,
                    warmup=1,
                    max_sync_delta_ms=10.0,
                )

            self.assertEqual(openni.open_count, 1)
            self.assertEqual(openni.device.registration_mode, openni.IMAGE_REGISTRATION_DEPTH_TO_COLOR)
            self.assertTrue(openni.device.depth_color_sync)
            self.assertEqual(stats["source"], "formal_synchronized")
            self.assertTrue(stats["synchronized"])
            self.assertEqual(stats["sync_delta_ms"], 5.0)
            self.assertEqual(stats["registration"], "depth_to_color_openni")
            self.assertIn("rgb_hardware_timestamp_us", stats)
            self.assertIn("depth_hardware_timestamp_us", stats)
            self.assertIn("rgb_frame_index", stats)
            self.assertIn("depth_frame_index", stats)

    def test_unreadable_depth_fails_without_claiming_or_writing_formal_pair(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            openni = FakeOpenNI(unreadable_depth=True)
            with mock.patch("xtion_pointcloud_capture.ensure_primesense_import_path", return_value=True), mock.patch.dict(
                sys.modules, fake_primesense_modules(openni)
            ):
                with self.assertRaisesRegex(RuntimeError, "depth stream.*unreadable"):
                    capture_rgb_depth_ply(
                        rgb_path=root / "rgb.png",
                        depth_path=root / "depth.png",
                        depth_raw_path=root / "depth.tiff",
                        ply_path=root / "capture.ply",
                        color_width=2,
                        color_height=2,
                        depth_width=2,
                        depth_height=2,
                        warmup=1,
                    )

            self.assertFalse((root / "rgb.png").exists())
            self.assertFalse((root / "depth.png").exists())
            self.assertFalse((root / "capture.ply").exists())

    def test_ensure_primesense_import_path_uses_configured_user_site(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            site_dir = Path(tmp)
            package = site_dir / "primesense"
            package.mkdir()
            (package / "__init__.py").write_text("", encoding="utf-8")
            old_env = os.environ.get("RTPA_PRIMESENSE_SITE")
            old_path = list(sys.path)
            os.environ["RTPA_PRIMESENSE_SITE"] = str(site_dir)
            sys.path = [path for path in sys.path if path != str(site_dir)]
            try:
                def fake_find_spec(name: str):
                    if name == "primesense" and str(site_dir) in sys.path:
                        return object()
                    return None

                with mock.patch("xtion_pointcloud_capture.importlib.util.find_spec", side_effect=fake_find_spec):
                    self.assertTrue(ensure_primesense_import_path())
                self.assertEqual(sys.path[0], str(site_dir))
            finally:
                if old_env is None:
                    os.environ.pop("RTPA_PRIMESENSE_SITE", None)
                else:
                    os.environ["RTPA_PRIMESENSE_SITE"] = old_env
                sys.path = old_path
                sys.modules.pop("primesense", None)

    def test_depth_to_world_points_skips_zero_depth_and_uses_mm_units(self) -> None:
        depth = np.array(
            [
                [0, 1000, 0],
                [1200, 0, 1500],
            ],
            dtype=np.uint16,
        )

        calls: list[tuple[object, float, float, float]] = []

        def fake_convert(stream: object, x: float, y: float, z: float) -> tuple[float, float, float]:
            calls.append((stream, x, y, z))
            return x + 0.5, y + 0.25, z

        points = depth_to_world_points(depth, fake_convert, depth_stream="stream")

        np.testing.assert_allclose(
            points,
            np.array(
                [
                    [1.5, 0.25, 1000.0],
                    [0.5, 1.25, 1200.0],
                    [2.5, 1.25, 1500.0],
                ],
                dtype=np.float64,
            ),
        )
        self.assertEqual(calls, [("stream", 1.0, 0.0, 1000.0), ("stream", 0.0, 1.0, 1200.0), ("stream", 2.0, 1.0, 1500.0)])

    def test_write_ascii_ply_writes_vertex_count_and_coordinates(self) -> None:
        points = np.array([[1.0, 2.0, 3.0], [4.5, 5.5, 6.5]], dtype=np.float64)

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "capture.ply"
            write_ascii_ply(points, path)

            text = path.read_text(encoding="ascii")

        self.assertIn("element vertex 2\n", text)
        self.assertIn("1.000000 2.000000 3.000000\n", text)
        self.assertIn("4.500000 5.500000 6.500000\n", text)


if __name__ == "__main__":
    unittest.main()
