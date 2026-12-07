"""验证标签前直推停车、丢标恢复和纸张旋转时的地面坐标。"""
import json
import math
import os
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from tasks.ball_collect.navigation import Navigator, STOP, angle_error, field_point
from tasks.ball_collect.wall_tag import WallTag
from tasks.ball_detect.ground_position import GroundProjector


ROOT = Path(__file__).resolve().parents[1]


class TagStopTest(unittest.TestCase):
    def setUp(self):
        config = json.loads((ROOT / "configs/collector.json").read_text())
        self.nav = Navigator(config)

    def test_empty_vehicle_patrols_instead_of_driving_to_visible_tag(self):
        pose = (0.672412, -0.018653, -3.054784)
        velocity, reason = self.nav.step(pose, [])
        self.assertEqual(reason, "return to lane")
        self.assertLess(velocity[0], 0)  # 从日志中的车位退向巡线起点，远离墙面。
        self.assertEqual(velocity[2], 0)
        self.assertEqual(self.nav.step(None, [])[0], STOP)
        self.assertEqual(self.nav.step(pose, [])[0], velocity)

    def test_push_wave_retreats_and_finishes_after_sweeping_both_lanes(self):
        config = json.loads((ROOT / "configs/collector.json").read_text())
        nav = Navigator(config)
        nav.phase = "push"
        # 车头推到距墙 0.10 m 的停车线，车体中心在 0.25 m。
        self.assertEqual(nav.step((0.25, 0.0, math.pi), [])[0], STOP)
        self.assertEqual(nav.phase, "retreat")
        self.assertEqual(nav.deliveries, 1)
        # 退到车体中心距墙约 1.25 m 后重新扫墙。
        self.assertEqual(nav.step((1.25, 0.0, math.pi), [])[0], STOP)
        self.assertEqual(nav.phase, "search")
        # 第一路扫到终点（远端 1.10 走向近端 0.40），切到第二路并累计一次扫描。
        nav.step((0.40, -0.25, math.pi), [])
        self.assertEqual(nav.lanes_swept, 1)
        self.assertEqual(nav.phase, "lane_start")
        # 回到第二路起点，再走到终点，两路都扫完仍无球则结束。
        nav.step((0.40, 0.25, math.pi), [])
        self.assertEqual(nav.phase, "search")
        nav.step((0.40, 0.25, math.pi), [])
        nav.step((1.10, 0.25, math.pi), [])
        self.assertEqual(nav.phase, "finished")

    def test_ball_in_fork_searches_last_tag_side_then_gives_up(self):
        config = json.loads((ROOT / "configs/collector.json").read_text())
        nav = Navigator(config)
        nav.last_tag_pose = (0.50, 0.10, math.pi)  # 最后一次看到标签在左侧。
        nav.phase = "push"
        nav.push_engaged = False                   # 纯视觉接到球，还没拿到标签。
        with patch("tasks.ball_collect.navigation.monotonic") as clock:
            clock.return_value = 100.0
            velocity, reason = nav.step(None, [], wheel_yaw=math.pi)
            self.assertEqual(reason, "turn back to last tag side")
            self.assertGreater(velocity[2], 0)     # 向左转回最后目击侧。
            clock.return_value = 101.0
            velocity, reason = nav.step(None, [], wheel_yaw=math.pi + math.radians(60))
            self.assertEqual(reason, "tag lost, giving up")
            self.assertEqual(nav.phase, "lane_start")
            clock.return_value = 101.5
            self.assertEqual(nav.step(None, [], wheel_yaw=math.pi)[0], STOP)
            self.assertEqual(nav.tag_recover_started, None)
            clock.return_value = 102.5
            reason = nav.step(None, [], wheel_yaw=math.pi)[1]
            self.assertEqual(reason, "tag lost, resuming patrol")

    def test_escape_tag_view_moves_away_from_tag_side(self):
        config = json.loads((ROOT / "configs/collector.json").read_text())
        nav = Navigator(config)
        nav.last_tag_pose = (0.50, 0.10, math.pi)  # 标签在左侧，快要从画面左边滑出。
        velocity, reason = nav.escape_tag_view((0.50, 0.0, math.pi))
        self.assertEqual(reason, "back off to keep tag in view")
        self.assertLess(velocity[1], 0)            # 向右平移，把标签拉回中间。

    def test_empty_vehicle_turns_back_to_last_tag_side(self):
        config = json.loads((ROOT / "configs/collector.json").read_text())
        nav = Navigator(config)
        nav.step((0.90, 0.0, math.pi), [])         # 先看到标签，记下方位。
        self.assertIsNotNone(nav.last_tag_pose)
        velocity, reason = nav.step(None, [], wheel_yaw=math.pi)
        self.assertEqual(reason, "turn back to last tag side")
        self.assertNotEqual(velocity[2], 0)

    def test_blind_push_stops_at_configured_limit(self):
        config = json.loads((ROOT / "configs/collector.json").read_text())
        config["blind_push_max_m"] = 0.05
        nav = Navigator(config)
        nav.phase = "push"
        nav.push_engaged = True
        nav.wall_gap = 0.30
        nav.blind_push_m = 0.06
        velocity, reason = nav.step(None, [])
        self.assertEqual(reason, "blind push limit")
        self.assertEqual(velocity, STOP)

    def test_acquires_aligns_pushes_and_holds_at_ten_centimeters_from_tip(self):
        pose = (0.67, 0.04, math.pi)
        ball = [(0.29, 0.07)]
        for _ in range(2):
            self.assertEqual(self.nav.step(pose, ball)[0], STOP)
        velocity, _ = self.nav.step(pose, ball)
        self.assertAlmostEqual(velocity[0], 0)
        self.assertGreater(velocity[1], 0)
        self.assertEqual(velocity[2], 0)
        self.nav.step((0.60, -0.03, math.pi), [(0.22, 0.0)])
        self.assertEqual(self.nav.phase, "engage")
        self.assertEqual(self.nav.step(None, [])[0], STOP)
        velocity, _ = self.nav.step((0.60, -0.03, math.pi), [])
        self.assertGreater(velocity[0], 0)
        self.assertAlmostEqual(velocity[1], 0)
        self.assertEqual(velocity[2], 0)
        velocity, _ = self.nav.step((0.53, -0.03, math.pi), [])
        self.assertEqual(self.nav.phase, "push")
        self.assertGreater(velocity[0], 0)
        self.assertEqual(velocity[2], 0)
        # 推送途中丢标不再停车，按最后朝向继续盲推。
        velocity, reason = self.nav.step(None, [])
        self.assertEqual(reason, "push without wall tag")
        self.assertGreater(velocity[0], 0)
        self.assertGreater(self.nav.step((0.28, 0.0, math.pi), [])[0][0], 0)
        self.assertEqual(self.nav.step((0.25, 0.0, math.pi), [])[0], STOP)
        self.assertEqual(self.nav.phase, "retreat")
        self.assertEqual(self.nav.step(None, ball)[0], STOP)
        # 退到墙前约 1 m 后重新开始沿墙扫球。
        self.nav.step((1.25, 0.0, math.pi), [])
        self.assertEqual(self.nav.phase, "search")

    def test_angled_tip_at_wall_limit_only_moves_along_wall(self):
        self.load_ball_without_tag()
        yaw = math.pi - 0.3
        pose = (0.10 - 0.15 * math.cos(yaw) + 0.10 * abs(math.sin(yaw)), 0.16, yaw)
        velocity, _ = self.nav.step(pose, [])
        dest_x, dest_y = field_point(pose, velocity[:2])
        self.assertAlmostEqual(dest_x, pose[0])
        self.assertLess(dest_y, pose[1])
        self.assertEqual(velocity[2], 0)

    def test_wall_pose_ignores_rotation_of_printed_tag(self):
        ground = GroundProjector(os.path.relpath(ROOT / "configs/hikrobot_DA6415777.yaml"))
        tag = WallTag(ground, 0, 0.1)
        yaw = -math.pi + 0.2
        # 正向摆放时，标签右、上、外三个轴在场地系中是 Y、Z、X。
        wall_axes = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
        body_to_field = cv2.Rodrigues(np.array([0., 0., yaw]))[0]
        camera_to_field = body_to_field @ ground.rotation
        origin = np.array([0.72, -0.08, 0.])
        translation = camera_to_field.T @ (np.array([0., 0., 0.12]) - origin - body_to_field @ ground.origin)
        image = np.zeros((1080, 1440, 3), np.uint8)
        tag.detector = Mock()
        for paper_angle in (0., math.pi / 2, math.pi):
            spin = cv2.Rodrigues(np.array([0., 0., paper_angle]))[0]
            rotation = camera_to_field.T @ wall_axes @ spin
            pixels, _ = cv2.projectPoints(tag.corners, cv2.Rodrigues(rotation)[0], translation,
                                          ground.matrix, ground.distortion)
            tag.detector.detectMarkers.return_value = ([pixels], np.array([[0]]), [])
            x, y, heading = tag.pose(image)
            self.assertAlmostEqual(x, origin[0], places=5)
            self.assertAlmostEqual(y, origin[1], places=5)
            self.assertAlmostEqual(angle_error(heading, yaw), 0, places=5)

    def test_overshoot_latches_stop_despite_noisy_pose(self):
        self.load_ball_without_tag()
        self.nav.step((0.27, 0.15, math.pi), [])
        for x in (0.241, 0.263):
            self.assertEqual(self.nav.step((x, 0.15, math.pi), [])[0], STOP)
            self.assertEqual(self.nav.phase, "finished")
        self.assertEqual(self.nav.deliveries, 0)

    def test_visible_ball_rolling_out_of_fork_restarts_alignment(self):
        pose = (0.66, 0.0, math.pi)
        for _ in range(3):
            self.nav.step(pose, [(0.22, 0.03)])
        self.assertEqual(self.nav.phase, "engage")
        self.assertEqual(self.nav.step(pose, [(0.22, 0.11)])[0], STOP)
        self.assertEqual(self.nav.phase, "approach")
        velocity, _ = self.nav.step(pose, [(0.22, 0.11)])
        self.assertAlmostEqual(velocity[0], 0.)
        self.assertGreater(velocity[1], 0.)
        self.assertEqual(velocity[2], 0.)

    def load_ball_without_tag(self):
        for _ in range(2):
            self.assertEqual(self.nav.step(None, [(0.15, 0.0)])[0], STOP)
        self.assertEqual(self.nav.phase, "push")

    def test_empty_at_stop_line_can_still_acquire_a_ball(self):
        pose = (0.25, 0.0, math.pi)
        velocity, _ = self.nav.step(pose, [])
        self.assertLess(velocity[0], 0)
        self.assertEqual(self.nav.deliveries, 0)
        for _ in range(2):
            self.nav.step(pose, [(0.12, 0.06)])
        self.assertEqual(self.nav.phase, "approach")
        velocity, _ = self.nav.step(pose, [(0.12, 0.06)])
        self.assertGreater(velocity[1], 0)
        self.assertEqual(velocity[2], 0)

    def test_camera_keeps_pursuing_ball_after_tag_loss_until_contact(self):
        pose = (0.90, 0.0, math.pi)
        self.nav.step(pose, [])
        for _ in range(2):
            self.nav.step(pose, [(0.35, 0.0)])
        velocity, _ = self.nav.step(None, [(0.30, 0.01)])
        self.assertGreater(velocity[0], 0)
        self.assertEqual(velocity[2], 0)
        self.nav.step(None, [(0.22, 0.01)])
        self.nav.step(None, [(0.15, 0.01)])
        self.assertEqual(self.nav.phase, "push")
        self.assertEqual(self.nav.step(None, [(0.45, 0.18)])[0], STOP)
        velocity, reason = self.nav.step((0.60, 0.0, math.pi), [])
        self.assertEqual(reason, "push to tag")
        self.assertGreater(velocity[0], 0)

    def test_empty_search_repeats_lanes_and_can_find_ball_on_next_pass(self):
        self.assertGreater(self.nav.step(None, [])[0][0], 0)
        for x, y in ((1.10, -0.25), (0.40, -0.25), (0.40, 0.25), (1.10, 0.25)):
            self.nav.step((x, y, math.pi), [])
        self.assertEqual((self.nav.phase, self.nav.lane, self.nav.deliveries), ("lane_start", 0, 0))
        for _ in range(2):
            self.nav.step((1.10, 0.25, math.pi), [(0.40, 0.0)])
        self.assertEqual(self.nav.phase, "approach")

    def test_missing_a_close_ball_does_not_start_delivery(self):
        self.nav.step(None, [(0.15, 0.0)])
        self.assertEqual(self.nav.step(None, [])[0], STOP)
        self.nav.step(None, [(0.15, 0.0)])
        self.assertNotEqual(self.nav.phase, "push")
        self.nav.step(None, [(0.15, 0.0)])
        self.assertEqual(self.nav.phase, "push")

    def test_no_tag_pursuit_spends_only_known_wall_clearance(self):
        pose = (0.27, 0.0, math.pi)  # 叉尖离墙 12 cm，只剩 2 cm 可用。
        with patch("tasks.ball_collect.navigation.monotonic") as clock:
            clock.return_value = 100.0
            self.nav.step(pose, [])
            distance = 0.0
            for frame in range(25):
                clock.return_value = 100.0 + frame * 0.1
                velocity, _ = self.nav.step(None, [(0.21, 0.)])
                distance += math.hypot(*velocity[:2]) * 0.1
            self.assertGreater(distance, 0.0)
            self.assertLessEqual(distance, 0.02)
            self.assertEqual(velocity, STOP)
            self.assertNotEqual(self.nav.phase, "push")

    def test_far_target_lost_after_tag_dropout_can_be_replaced(self):
        pose = (0.90, 0.0, math.pi)
        for _ in range(2):
            self.nav.step(pose, [(0.45, 0.0)])
        self.nav.step(None, [(0.42, 0.0)])
        replacement = [(0.37, 0.22)]
        for _ in range(self.nav.tag_loss_frames):
            self.assertEqual(self.nav.step(pose, replacement)[0], STOP)
        self.assertEqual(self.nav.phase, "lane_start")
        for _ in range(2):
            self.nav.step(pose, replacement)
        self.assertEqual(self.nav.phase, "approach")
        self.assertEqual(self.nav.visual_target, replacement[0])

    def test_ball_behind_fork_cannot_start_a_delivery(self):
        self.nav.step(None, [(0.14, 0.0)])
        for _ in range(3):
            self.assertEqual(self.nav.step(None, [(0.049, 0.0)])[0], STOP)
            self.assertNotEqual(self.nav.phase, "push")

    def test_first_tag_does_not_wait_forever_for_an_absent_far_ball(self):
        self.nav.step(None, [(0.6, 0.0)])
        pose = (0.9, 0.0, math.pi)
        for _ in range(self.nav.tag_loss_frames):
            self.nav.step(pose, [])
        self.assertEqual(self.nav.phase, "lane_start")
        self.assertIsNone(self.nav.visual_target)
