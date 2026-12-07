import math
import unittest
from pathlib import Path
from unittest.mock import Mock

import cv2
import numpy as np

from tasks.ball_collect.navigation import angle_error
from tasks.ball_collect.wall_tag import TagViewGuard, WallTag
from tasks.ball_detect.ground_position import GroundProjector


class WallTagAxesTest(unittest.TestCase):
    def test_wall_coordinates_do_not_change_when_tag_is_rotated(self):
        config = Path(__file__).resolve().parents[1] / "configs" / "hikrobot_DA6415777.yaml"
        camera = GroundProjector(config)
        tag = WallTag(camera, tag_id=0, size_m=0.10)
        tag.detector = Mock()
        tag_center = np.array([1.20, -0.25, 0.13])
        yaw = math.radians(165)
        normal = np.array([math.cos(yaw), -math.sin(yaw), 0.0])
        up = np.array([0.0, 0.0, 1.0])
        tangent = np.cross(up, normal)
        tag_to_body = np.column_stack([tangent, up, normal])
        translation = camera.rotation.T @ (tag_center - camera.origin)
        expected = (-tag_center @ normal, -tag_center @ tangent, yaw)
        image = np.zeros((1080, 1440, 3), dtype=np.uint8)
        for angle in (0.0, math.pi / 2, math.pi):
            with self.subTest(tag_roll=angle):
                c, s = math.cos(angle), math.sin(angle)
                printed_rotation = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
                rotation = camera.rotation.T @ tag_to_body @ printed_rotation
                corners, _ = cv2.projectPoints(tag.corners, cv2.Rodrigues(rotation)[0], translation,
                                               camera.matrix, camera.distortion)
                tag.detector.detectMarkers.return_value = ([corners.reshape(1, 4, 2)], np.array([[0]]), [])
                pose = tag.pose(image)
                self.assertIsNotNone(pose)
                np.testing.assert_allclose(pose, expected, atol=1e-4)
                bearing = angle_error(math.atan2(-pose[1], -pose[0]), pose[2])
                self.assertAlmostEqual(bearing, math.atan2(tag_center[1], tag_center[0]), places=5)


class TagViewGuardTest(unittest.TestCase):
    def setUp(self):
        config = Path(__file__).resolve().parents[1] / "configs" / "hikrobot_DA6415777.yaml"
        self.camera = GroundProjector(config)
        self.tag = WallTag(self.camera, tag_id=0, size_m=0.10)
        self.tag.detector = Mock()
        self.image = np.zeros((1080, 1440, 3), dtype=np.uint8)

    def observe(self, left):
        camera = self.camera
        tag_to_body = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
        rotation = camera.rotation.T @ tag_to_body
        t = camera.rotation.T @ (np.array([0.75, left, 0.12]) - camera.origin)
        corners, _ = cv2.projectPoints(self.tag.corners, cv2.Rodrigues(rotation)[0], t,
                                       camera.matrix, camera.distortion)
        self.tag.detector.detectMarkers.return_value = ([corners.reshape(1, 4, 2)], np.array([[0]]), [])
        self.assertIsNotNone(self.tag.pose(self.image))

    def test_stops_then_turns_toward_either_edge_and_resumes(self):
        for side in (-1, 1):
            with self.subTest(side=side):
                self.observe(side * 0.42)
                guard = TagViewGuard()
                self.assertFalse(guard.start_if_needed(self.tag, (0., side * 0.08, 0.), 10., 0.5))
                self.assertTrue(guard.start_if_needed(self.tag, (0., -side * 0.08, 0.), 10., 0.5))
                self.assertEqual(guard.turn(None, 10.1)[0], (0., 0., 0.))
                velocity, _ = guard.turn(self.tag, 10.2)
                self.assertEqual(velocity[:2], (0., 0.))
                self.assertGreater(side * velocity[2], 0.0)
                self.observe(0.)
                self.assertIsNone(guard.turn(self.tag, 10.3))
                self.assertIsNone(guard.paused_at)

    def test_turns_even_if_current_margin_is_large_when_resume_is_unsafe(self):
        self.observe(0.34)
        self.assertGreater(self.tag.horizontal_margin, 112.0)
        guard = TagViewGuard()
        self.assertTrue(guard.start_if_needed(self.tag, (0.11, 0.0, 0.0), 10.0, 0.95))
        velocity, reason = guard.turn(self.tag, 10.2)
        self.assertGreater(velocity[2], 0.0)
        self.assertEqual(reason, "turning toward tag to keep it visible")
        self.observe(0.0)
        self.assertIsNone(guard.turn(self.tag, 10.3))

    def test_stops_when_limited_turn_does_not_recover_margin(self):
        self.observe(0.42)
        guard = TagViewGuard()
        self.assertTrue(guard.start_if_needed(self.tag, (0., -0.08, 0.), 10., 0.5))
        guard.turn(self.tag, 10.2)
        self.assertEqual(guard.turn(self.tag, 12.),
                         ((0., 0., 0.), "tag recenter limit reached"))


if __name__ == "__main__":
    unittest.main()
