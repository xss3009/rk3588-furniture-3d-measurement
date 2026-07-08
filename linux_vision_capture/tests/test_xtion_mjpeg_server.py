from pathlib import Path
import io
import sys
import unittest

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from xtion_mjpeg_server import (
    build_mjpeg_part,
    encode_rgb_to_jpeg,
    render_index_page,
    resolve_bilinear_resample,
)


class XtionMjpegServerTests(unittest.TestCase):
    def test_encode_rgb_to_jpeg_round_trips_image_size(self):
        rgb = np.zeros((2, 3, 3), dtype=np.uint8)
        rgb[0, 0] = [255, 0, 0]
        rgb[1, 2] = [0, 255, 0]

        jpeg = encode_rgb_to_jpeg(rgb, quality=90)

        self.assertTrue(jpeg.startswith(b"\xff\xd8"))
        image = Image.open(io.BytesIO(jpeg))
        self.assertEqual(image.size, (3, 2))

    def test_build_mjpeg_part_contains_boundary_length_and_payload(self):
        payload = b"\xff\xd8abc\xff\xd9"

        part = build_mjpeg_part(payload, boundary="frame")

        self.assertIn(b"--frame\r\n", part)
        self.assertIn(b"Content-Type: image/jpeg\r\n", part)
        self.assertIn(b"Content-Length: 7\r\n", part)
        self.assertTrue(part.endswith(b"\r\n"))

    def test_render_index_page_points_to_stream_endpoint(self):
        html = render_index_page("/stream.mjpg")

        self.assertIn('/stream.mjpg', html)
        self.assertIn('<img id="preview"', html)

    def test_resolve_bilinear_resample_falls_back_without_resampling_namespace(self):
        class LegacyImageModule:
            BILINEAR = 42

        self.assertEqual(resolve_bilinear_resample(LegacyImageModule), 42)


if __name__ == "__main__":
    unittest.main()
