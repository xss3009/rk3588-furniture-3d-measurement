import unittest

import numpy as np

from xtion_color_view import rgb888_buffer_to_image


class XtionColorViewTests(unittest.TestCase):
    def test_rgb888_buffer_to_image_reshapes_raw_frame(self):
        raw = bytes([1, 2, 3, 4, 5, 6])

        image = rgb888_buffer_to_image(raw, width=1, height=2)

        self.assertEqual(image.dtype, np.uint8)
        self.assertEqual(image.shape, (2, 1, 3))
        np.testing.assert_array_equal(image[:, 0, :], np.array([[1, 2, 3], [4, 5, 6]], dtype=np.uint8))

    def test_rgb888_buffer_to_image_rejects_wrong_size(self):
        with self.assertRaises(ValueError):
            rgb888_buffer_to_image(bytes([1, 2, 3]), width=2, height=1)


if __name__ == "__main__":
    unittest.main()
