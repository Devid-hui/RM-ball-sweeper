import unittest
from pathlib import Path

import numpy as np

from tasks.ball_detect import ground_position


ROOT = Path(__file__).resolve().parents[1]


class DiameterVisionTest(unittest.TestCase):
    def test_focal_length_and_known_diameter_recover_distance(self):
        camera = ground_position.GroundProjector(ROOT / "configs/hikrobot_DA6415777.yaml")
        camera.image_size = (640, 480)
        camera.matrix = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
        camera.distortion = np.zeros(5)
        box = (311.5, 231.5, 328.5, 248.5)
        point = camera.position_from_diameter(box)
        camera_offset = camera.origin[0]
        self.assertAlmostEqual(point["x_m"], camera_offset + 0.5, places=3)
        self.assertAlmostEqual(point["y_m"], 0.0)
        corrected = camera.position_from_diameter(box, scale=1.10)
        # 球径缩放只作用于镜头到球的距离，光心相对车体的偏移保持原值。
        self.assertAlmostEqual(corrected["x_m"], camera_offset + 1.1 * (point["x_m"] - camera_offset))
        self.assertIsNone(camera.position_from_diameter((0., 0., 17., 17.)))
        self.assertIsNone(camera.position_from_diameter((319., 239., 321., 241.)))
