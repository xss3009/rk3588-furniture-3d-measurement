from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from measure_aabb import main, measure_point_cloud


class MeasureAabbTests(unittest.TestCase):
    def test_measure_point_cloud_uses_turntable_upright_contract(self):
        points = np.array(
            [
                [0.0, 0.0, 0.0],
                [10.0, 20.0, 30.0],
                [2.0, 19.0, 4.0],
                [8.0, 18.0, 25.0],
            ]
        )

        summary = measure_point_cloud(points, points_raw=10, percentile=1.0)

        self.assertEqual(summary["coordinate_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(summary["axis_mapping"], {"length": "X", "width": "Z", "height": "Y"})
        self.assertEqual(summary["units"], "mm")
        self.assertEqual(summary["size_mm_xyz"], [10.0, 20.0, 30.0])
        self.assertEqual(summary["length_mm"], 10.0)
        self.assertEqual(summary["width_mm"], 30.0)
        self.assertEqual(summary["height_mm"], 20.0)
        self.assertEqual(summary["points_raw"], 10)
        self.assertEqual(summary["points_filtered"], 4)
        self.assertIn("warpage", summary)

    def test_measure_point_cloud_rejects_empty_nonfinite_and_zero_size(self):
        invalid_clouds = (
            (np.empty((0, 3)), "empty"),
            (np.array([[0.0, 0.0, 0.0], [1.0, np.inf, 2.0]]), "finite"),
            (np.array([[0.0, 0.0, 0.0], [1.0, 2.0, 0.0]]), "zero"),
        )
        for points, message in invalid_clouds:
            with self.subTest(message=message):
                with self.assertRaisesRegex(ValueError, message):
                    measure_point_cloud(points, points_raw=len(points), percentile=1.0)

    def test_main_emits_and_writes_the_same_json_contract(self):
        points = np.array([[0.0, 0.0, 0.0], [10.0, 20.0, 30.0]])
        filter_evidence = {"points_raw": 3, "points_voxel": 2, "points_filtered": 2}

        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "measurement.json"
            stdout = StringIO()
            with mock.patch(
                "measure_aabb.load_filtered_points",
                return_value=(points, filter_evidence),
            ), redirect_stdout(stdout):
                result = main(["capture.ply", "--percentile", "1", "--summary-json", str(output)])

            emitted = json.loads(stdout.getvalue())
            persisted = json.loads(output.read_text(encoding="utf-8"))

        self.assertEqual(result, 0)
        self.assertEqual(emitted, persisted)
        self.assertEqual(emitted["coordinate_frame"], "turntable_upright_xyz_mm")
        self.assertEqual(emitted["source_ply"], "capture.ply")


if __name__ == "__main__":
    unittest.main()
