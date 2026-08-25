import unittest

import numpy as np

from lane_detection.temporal import TemporalBlender


class TemporalBlenderTests(unittest.TestCase):
    def test_requires_positive_window(self):
        with self.assertRaises(ValueError):
            TemporalBlender(0)

    def test_empty_history_returns_original_object(self):
        frame = np.zeros((2, 2, 3), dtype=np.uint8)
        self.assertIs(TemporalBlender().blend(frame), frame)

    def test_lane_mask_changes_red_channel(self):
        frame = np.zeros((2, 2, 3), dtype=np.uint8)
        lane = np.array([[1, 0], [0, 0]], dtype=np.uint8)
        empty = np.zeros((2, 2), dtype=np.uint8)
        blender = TemporalBlender(1)
        blender.update(empty, lane)
        result = blender.blend(frame)
        self.assertGreater(result[0, 0, 2], 0)
        self.assertEqual(result[1, 1].tolist(), [0, 0, 0])


if __name__ == "__main__":
    unittest.main()

