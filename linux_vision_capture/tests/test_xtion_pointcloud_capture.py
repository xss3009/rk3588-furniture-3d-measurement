from pathlib import Path
import os
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from xtion_pointcloud_capture import depth_to_world_points, ensure_primesense_import_path, write_ascii_ply


class XtionPointCloudCaptureTests(unittest.TestCase):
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
