import unittest

import numpy as np

from xtion_depth_view import normalize_depth_to_gray8


class XtionDepthViewTests(unittest.TestCase):
    def test_normalize_depth_to_gray8_maps_valid_depth_to_visible_range(self):
        depth = np.array(
            [
                [0, 500, 1000],
                [1500, 2000, 2500],
            ],
            dtype=np.uint16,
        )

        gray = normalize_depth_to_gray8(depth, min_mm=500, max_mm=2500)

        self.assertEqual(gray.dtype, np.uint8)
        self.assertEqual(gray.shape, depth.shape)
        self.assertEqual(gray[0, 0], 0)
        self.assertGreater(gray[0, 1], 0)
        self.assertGreater(gray[0, 2], gray[0, 1])
        self.assertGreater(gray[1, 2], gray[1, 1])

    def test_normalize_depth_to_gray8_auto_scales_when_range_is_not_given(self):
        depth = np.array(
            [
                [0, 800, 1000],
                [1200, 1400, 0],
            ],
            dtype=np.uint16,
        )

        gray = normalize_depth_to_gray8(depth)

        self.assertEqual(gray[0, 0], 0)
        self.assertEqual(gray[1, 2], 0)
        self.assertGreater(gray.max(), 180)
        self.assertGreater(gray[0, 2], gray[0, 1])


if __name__ == "__main__":
    unittest.main()
