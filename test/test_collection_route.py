import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch

from tasks.ball_collect.navigation import Navigator, STOP
from tasks.ball_collect.odometry import WallOdometry


class CollectionRouteTest(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((Path(__file__).resolve().parents[1] / "configs/collector.json").read_text())
        self.config["lane_starts"] = [[1.1, 0.0], [1.1, 0.25]]
        self.config["wall_retreat_m"] = None
        self.config["wall_retreat_pause_s"] = 2.0
        self.nav = Navigator(self.config)
        self.nav.step((1.1, 0.0, math.pi), [])

    def test_encoder_wall_distance_triggers_and_completes_retreat_without_tag(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33)
        nav = Navigator(self.config)
        wall = WallOdometry(self.config)
        yaw = math.pi
        self.assertIsNone(wall.update(None, (0.20, 0.0, 0.0), yaw, 1.0))
        wall.update((0.65, 0.0, yaw), None, yaw, 2.0)
        lateral_distance = wall.update(None, (0.0, 0.05, 0.0), yaw, 2.5)
        self.assertAlmostEqual(lateral_distance, 0.65)
        near = wall.update(None, (0.23, 0.0, 0.0), yaw, 4.0)
        self.assertAlmostEqual(near, 0.42)
        self.assertEqual(nav.step(None, [], wheel_yaw=yaw, estimated_wall_distance=near),
                         (STOP, "wall retreat started"))
        halfway = wall.update(None, (-0.75, 0.0, 0.0), yaw, 14.0, retreating=True)
        self.assertEqual(nav.step(None, [], wheel_yaw=yaw, estimated_wall_distance=halfway),
                         ((-0.075, 0.0, 0.0), "retreating from wall"))
        far = wall.update(None, (-0.75, 0.0, 0.0), yaw, 24.0, retreating=True)
        self.assertAlmostEqual(far, 1.92)
        self.assertEqual(nav.step(None, [], wheel_yaw=yaw, estimated_wall_distance=far),
                         (STOP, "wall retreat complete"))

    def test_encoder_wall_estimate_expires_and_tag_reanchors_it(self):
        self.config["wall_retreat_m"] = 1.5
        wall = WallOdometry(self.config)
        wall.update((1.0, 0.0, 0.0), None, 0.0, 1.0)
        self.assertIsNone(wall.update(None, (0.41, 0.0, 0.0), 0.0, 2.0))
        wall.update((0.80, 0.0, 0.0), None, 0.0, 3.0)
        self.assertAlmostEqual(wall.update(None, (0.10, 0.0, 0.0), 0.0, 4.0), 0.90)
        self.assertIsNone(wall.update(None, (0.0, 0.0, 0.0), 0.0, 8.1))
        self.assertIsNone(wall.update(None, (0.0, 0.0, 0.0), 0.0, 49.0, retreating=True))

    def test_near_wall_retreat_uses_tag_distance_and_restarts_search(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33)
        nav = Navigator(self.config)
        near = (0.32, 0.0, math.pi)
        self.assertEqual(nav.step(near, []), (STOP, "wall retreat started"))
        self.assertEqual(nav.step(None, []), (STOP, "waiting for wall tag during retreat"))
        self.assertEqual(nav.step((0.34, 0.05, 0.0), []), (STOP, "retreat heading points toward wall"))
        for pose in ((0.34, 0.05, -2.98), (0.51, -0.10, -2.63), (1.70, 0.12, math.pi)):
            with self.subTest(pose=pose):
                velocity, reason = nav.step(pose, [])
                self.assertEqual(reason, "retreating from wall")
                self.assertEqual(velocity, (-self.config["wall_retreat_speed_m_s"], 0.0, 0.0))
        far = (near[0] + 1.5, 0.12, near[2])
        with patch("tasks.ball_collect.navigation.monotonic", side_effect=[10.0, 10.9, 11.99, 12.0]):
            self.assertEqual(nav.step(far, []), (STOP, "wall retreat complete"))
            self.assertEqual(nav.phase, "wall_retreat_pause")
            self.assertEqual(nav.step(None, [(0.45, 0.10)]), (STOP, "holding stop after wall retreat"))
            self.assertEqual(nav.step(far, [(0.45, 0.10)]), (STOP, "holding stop after wall retreat"))
            self.assertEqual(nav.step(far, []), (STOP, "wall retreat pause complete"))
        self.assertEqual(nav.phase, "wall_retreat_scan")
        self.assertEqual(nav.deliveries, 0)
        ball = [(0.28, 0.10)]
        self.assertEqual(nav.step(far, ball), (STOP, "ball found during retreat scan"))
        self.assertEqual(nav.step(far, ball)[1], "approach by camera")

    def test_startup_with_only_tag_searches_forward_without_strafing(self):
        self.config["wall_retreat_m"] = 1.0
        nav = Navigator(self.config)
        for pose in ((1.15, 0.23, math.pi), (0.75, -0.20, math.pi)):
            velocity, reason = nav.step(pose, [])
            self.assertEqual(velocity, (self.config["search_speed_m_s"], 0.0, 0.0))
            self.assertEqual(reason, "searching forward with wall tag")
            self.assertEqual(nav.phase, "search")
        near = (0.30, 0.0, math.pi)
        self.assertEqual(nav.step(near, []), (STOP, "wall retreat started"))
        self.assertEqual(nav.step((0.5, 0.0, math.pi), [])[0][1:], (0.0, 0.0))

    def test_retreat_scan_centers_then_sweeps_symmetrically_and_stops(self):
        self.nav.phase = "wall_retreat_scan"
        speed = self.config["search_speed_m_s"]
        yaw = math.pi
        def scan(offset):
            return self.nav.step(None, [], wheel_yaw=yaw, scan_lateral_m=offset)

        # 上一轮追球导致偏离中线，扫之前先回到开机基准。
        velocity, reason = scan(0.12)
        self.assertEqual(reason, "returning to scan center")
        self.assertAlmostEqual(velocity[1], speed)
        self.assertEqual(scan(0.0)[0], STOP)
        velocity, reason = scan(0.0)
        self.assertEqual(reason, "retreat scan left")
        self.assertAlmostEqual(velocity[1], speed)
        self.assertEqual(scan(-0.32)[0], STOP)
        velocity, reason = scan(-0.32)
        self.assertEqual(reason, "returning to scan center")
        self.assertAlmostEqual(velocity[1], -speed)
        self.assertEqual(scan(0.0)[0], STOP)
        velocity, reason = scan(0.0)
        self.assertEqual(reason, "retreat scan right")
        self.assertAlmostEqual(velocity[0], 0.0)
        self.assertAlmostEqual(velocity[1], -speed)
        self.assertEqual(scan(0.32)[0], STOP)
        velocity, reason = scan(0.32)
        self.assertEqual(reason, "returning to scan center")
        self.assertAlmostEqual(velocity[1], speed)
        self.assertEqual(scan(0.0), (STOP, "retreat scan complete without ball"))
        self.assertEqual(self.nav.phase, "finished")

    def test_retreat_scan_interrupts_either_direction_when_it_finds_ball(self):
        ball = [(0.28, -0.10)]
        for leg in (1, 3):
            with self.subTest(leg=leg):
                nav = Navigator(self.config)
                nav.phase = "wall_retreat_scan"
                nav.retreat_scan_leg = leg
                self.assertNotEqual(nav.step(None, [], wheel_yaw=math.pi, scan_lateral_m=0.0)[0][1], 0.0)
                self.assertEqual(nav.step(None, ball), (STOP, "ball found during retreat scan"))
                self.assertEqual(nav.step(None, ball)[1], "approach by camera")

    def test_scan_keeps_first_wall_center_during_straight_retreat_and_tag_loss(self):
        wall = WallOdometry(self.config | {"wall_retreat_m": 1.0})
        yaw = math.pi
        wall.update((0.6, 0.11, yaw), None, yaw, 1.0)
        self.assertEqual(wall.scan_center_y, 0.11)
        wall.update(None, (-1.0, 0.0, 0.0), yaw, 6.0, retreating=True)
        self.assertAlmostEqual(wall.scan_offset_m, 0.0)
        wall.update(None, (0.0, 0.32, 0.0), yaw, 10.0)
        self.assertAlmostEqual(wall.scan_offset_m, -0.32)
        wall.update(None, (0.0, -0.32, 0.0), yaw, 14.0)
        self.assertAlmostEqual(wall.scan_offset_m, 0.0)
        wall.update((1.6, 0.35, yaw), (0.0, 0.0, 0.0), yaw, 14.2)
        self.assertEqual(wall.scan_center_y, 0.11)
        self.assertLessEqual(abs(wall.scan_offset_m), 0.020001)

    def test_scan_waits_on_missing_position_and_stops_on_leg_timeout(self):
        self.nav.phase = "wall_retreat_scan"
        self.nav.retreat_scan_leg = 1
        self.assertEqual(self.nav.step(None, []), (STOP, "waiting for retreat scan position"))
        with patch("tasks.ball_collect.navigation.monotonic", side_effect=[10.0, 18.0]):
            self.nav.step(None, [], wheel_yaw=math.pi, scan_lateral_m=0.0)
            self.assertEqual(self.nav.step(None, [], wheel_yaw=math.pi, scan_lateral_m=0.0),
                             (STOP, "retreat scan waypoint timeout"))
        self.assertEqual(self.nav.phase, "finished")

    def test_ball_loss_near_wall_retreats_instead_of_returning_to_lane(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33,
                           wall_retreat_lost_ball_trigger_m=0.55)
        nav = Navigator(self.config)
        self.assertEqual(nav.step((0.54, 0.03, -2.97), [(0.18, 0.0)])[1], "approach by camera")
        self.assertEqual(nav.step((0.51, 0.03, -2.97), []), (STOP, "wall retreat started"))
        self.assertAlmostEqual(nav.wall_retreat_stop_x, 2.01)

    def test_ball_in_drop_zone_near_wall_retreats_without_turning(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33,
                           wall_retreat_lost_ball_trigger_m=0.55)
        nav = Navigator(self.config)
        self.assertEqual(nav.step(None, [(0.21, 0.0)])[1], "approach by camera")
        pose = (0.43, 0.0, math.pi)
        self.assertEqual(nav.step(pose, [(0.19, 0.0)]), (STOP, "wall retreat started"))
        self.assertEqual(nav.step(pose, [])[0], (-self.config["wall_retreat_speed_m_s"], 0.0, 0.0))

    def test_ball_loss_away_from_wall_resumes_search_instead_of_backtracking(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33,
                           wall_retreat_lost_ball_trigger_m=0.55)
        nav = Navigator(self.config)
        pose = (0.90, 0.0, math.pi)
        self.assertEqual(nav.step(pose, [(0.25, 0.0)])[1], "approach by camera")
        for _ in range(2):
            self.assertEqual(nav.step(pose, []), (STOP, "waiting to reacquire near ball"))
        self.assertEqual(nav.step(pose, []), (STOP, "near ball lost, resuming search"))
        velocity, reason = nav.step(pose, [])
        self.assertEqual(reason, "searching forward with wall tag")
        self.assertGreater(velocity[0], 0.0)
        self.assertEqual(velocity[1:], (0.0, 0.0))

    def test_push_stays_straight_with_tag_to_either_side(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33)
        self.nav = Navigator(self.config)
        self.nav.phase = "push"
        self.nav.heading = math.pi - 0.35
        yaw = math.pi + 0.12
        for left in (0.0, 0.014, -0.014, 0.09, -0.09):
            with self.subTest(tag_left=left):
                # 由已知车体系 Tag 中心反算不同墙标姿态。
                pose = (-0.75 * math.cos(yaw) + left * math.sin(yaw),
                        -0.75 * math.sin(yaw) - left * math.cos(yaw), yaw)
                (vx, vy, wz), reason = self.nav.step(pose, [])
                self.assertEqual(reason, "push ball")
                self.assertGreater(vx, 0.0)
                self.assertEqual(wz, 0.0)
                self.assertEqual(vy, 0.0)

    def test_push_starts_only_after_ball_is_centered_in_fork(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33)
        nav = Navigator(self.config)
        pose = (0.75, 0.0, math.pi)
        nav.phase = "approach"
        nav.target = (0.61, 0.05)
        self.assertEqual(nav.step(pose, [(0.14, -0.05)])[1], "approach ball")
        self.assertEqual(nav.phase, "approach")
        self.assertEqual(nav.step(pose, [(0.14, 0.0)]), (STOP, "fork aligned"))
        self.assertEqual(nav.phase, "push")

    def test_delivery_retreats_before_enforcing_delivery_limit(self):
        self.config.update(wall_retreat_m=1.5, wall_retreat_trigger_m=0.33, max_deliveries=1)
        nav = Navigator(self.config)
        nav.phase = "push"
        stop_x = nav.drop[0] + nav.fork + 0.017
        stop_pose = (stop_x, nav.drop[1], math.pi)
        self.assertEqual(nav.step(stop_pose, []), (STOP, "wall retreat started"))
        self.assertEqual(nav.deliveries, 1)
        self.assertEqual(nav.phase, "wall_retreat")
        far = (stop_x + 1.5, nav.drop[1], math.pi)
        with patch("tasks.ball_collect.navigation.monotonic", side_effect=[10.0, 12.0]):
            self.assertEqual(nav.step(far, []), (STOP, "wall retreat complete"))
            self.assertEqual(nav.step(far, []), (STOP, "wall retreat pause complete"))
        self.assertEqual(nav.phase, "finished")

    def test_patrol_uses_translation_without_changing_heading(self):
        yaw = -2.55
        nav = Navigator(self.config)
        velocity, reason = nav.step((1.3, 0.12, yaw), [])
        self.assertEqual(reason, "return to lane")
        self.assertEqual(velocity[2], 0.0)
        self.assertEqual(nav.step((1.1, 0.0, yaw), []), (STOP, "lane start reached"))
        velocity, reason = nav.step((1.1, 0.0, yaw), [])
        self.assertEqual(reason, "search lane")
        self.assertGreater(velocity[0], 0.0)
        self.assertEqual(velocity[2], 0.0)

    def test_adjacent_lanes_start_at_the_end_just_reached(self):
        self.nav.step((0.4, 0.0, math.pi), [])
        velocity, _ = self.nav.step((0.4, 0.0, math.pi), [])
        self.assertAlmostEqual(velocity[0], 0.0)
        self.assertLess(velocity[1], 0.0)
        self.nav.step((0.4, 0.25, math.pi), [])
        velocity, _ = self.nav.step((0.4, 0.25, math.pi), [])
        self.assertLess(velocity[0], 0.0)
        self.nav.step((1.1, 0.25, math.pi), [])
        self.assertEqual(self.nav.phase, "finished")

    def test_two_deliveries_turn_then_resume_the_interrupted_lane(self):
        for count, intercept_x in enumerate((0.90, 0.65), 1):
            with self.subTest(delivery=count):
                intercept = (intercept_x, 0.0, math.pi)
                for _ in range(2):
                    self.nav.step(intercept, [(0.10, 0.0)])
                self.nav.step(intercept, [(0.10, 0.0)])
                self.assertEqual(self.nav.phase, "push")
                self.assertEqual(self.nav.step(None, [])[0], STOP)
                stop_x = 0.23 + self.config["fork_forward_m"] + 0.017
                self.nav.step((stop_x, 0.0, math.pi), [])
                self.assertEqual(self.nav.phase, "reverse")
                self.assertEqual(self.nav.step(None, [])[0], STOP)
                release = (stop_x + self.config["reverse_m"], 0.0, math.pi)
                self.nav.step(release, [])
                self.assertEqual(self.nav.phase, "turn")
                self.assertEqual(self.nav.step(None, [])[0], STOP)
                velocity, _ = self.nav.step(None, [], wheel_yaw=math.pi)
                self.assertEqual(velocity[:2], (0.0, 0.0))
                self.assertGreater(velocity[2], 0.0)
                self.nav.step(None, [], wheel_yaw=-math.pi / 2)
                self.assertEqual(self.nav.deliveries, count)
                velocity, _ = self.nav.step(None, [], wheel_yaw=-math.pi / 2)
                self.assertEqual(velocity[:2], (0.0, 0.0))
                self.assertLess(velocity[2], 0.0)
                self.assertEqual(self.nav.step(None, [], wheel_yaw=math.pi)[0], STOP)
                self.nav.step(intercept, [])
                self.assertEqual(self.nav.phase, "search")
                self.assertEqual(self.nav.lane, 0)

    def test_new_visual_target_skips_a_ball_already_in_the_fork(self):
        velocity, _ = self.nav.step(None, [(0.02, 0.0), (0.35, -0.1)])
        self.assertGreater(velocity[0], 0.0)
        self.assertLess(velocity[1], 0.0)

    def test_short_loss_of_both_tag_and_ball_can_recover(self):
        pose = (0.90, 0.0, math.pi)
        ball = [(0.14, 0.10)]
        for _ in range(2):
            self.nav.step(pose, ball)
        self.assertEqual(self.nav.phase, "approach")
        self.assertEqual(self.nav.step(None, [])[0], STOP)
        self.assertEqual(self.nav.step(pose, ball)[1], "approach ball")

    def test_persistent_loss_resumes_interrupted_lane_after_three_stops(self):
        pose = (0.90, 0.0, math.pi)
        ball = [(0.14, 0.10)]
        for _ in range(2):
            self.nav.step(pose, ball)
        for _ in range(2):
            self.assertEqual(self.nav.step(pose, [])[0], STOP)
            self.assertEqual(self.nav.phase, "approach")
        self.assertEqual(self.nav.step(pose, ball)[1], "approach ball")
        for _ in range(2):
            self.assertEqual(self.nav.step(pose, [])[0], STOP)
            self.assertEqual(self.nav.phase, "approach")
        self.assertEqual(self.nav.step(pose, [])[0], STOP)
        self.assertEqual(self.nav.phase, "lane_start")
        self.nav.step(pose, [])
        self.assertEqual(self.nav.phase, "search")
        self.assertEqual(self.nav.deliveries, 0)

    def test_loss_in_fork_blind_spot_keeps_car_stopped(self):
        pose = (0.90, 0.0, math.pi)
        for _ in range(2):
            self.nav.step(pose, [(0.14, 0.0)])
        closer = (0.76, 0.0, math.pi)
        for _ in range(4):
            self.assertEqual(self.nav.step(closer, [])[0], STOP)
        self.assertEqual(self.nav.phase, "approach")

    def test_aligns_at_fourteen_centimeters_before_ball_leaves_view(self):
        pose = (0.90, 0.0, math.pi)
        ball = [(0.14, 0.0)]
        for _ in range(2):
            self.nav.step(pose, ball)
        self.assertEqual(self.nav.phase, "approach")
        self.assertEqual(self.nav.step(pose, ball), (STOP, "fork aligned"))
        self.assertEqual(self.nav.phase, "push")

    def test_new_target_uses_calibrated_near_cutoff_but_locked_ball_can_approach(self):
        nav = Navigator(self.config, minimum_candidate_forward_m=0.20)
        nav.step((1.1, 0.0, math.pi), [])
        for _ in range(2):
            nav.step((0.9, 0.0, math.pi), [(0.12, 0.0), (0.25, 0.0)])
        self.assertEqual(nav.visual_target, (0.25, 0.0))
        nav.step((0.83, 0.0, math.pi), [(0.18, 0.0)])
        for _ in range(3):
            nav.step((0.75, 0.0, math.pi), [(0.10, 0.0)])
        self.assertEqual(nav.phase, "push")

    def test_target_replacement_cannot_bypass_near_cutoff(self):
        nav = Navigator(self.config, minimum_candidate_forward_m=0.20)
        pose = (0.9, 0.0, math.pi)
        nav.step(None, [(0.55, 0.0)])
        for _ in range(4):
            nav.step(pose, [(0.11, 0.0)])
        self.assertNotIn(nav.phase, ("approach", "push"))

    def test_turn_timeout_stops_if_encoders_do_not_advance(self):
        with patch("tasks.ball_collect.navigation.monotonic", return_value=1.0):
            self.nav.phase = "reverse"
            self.nav.release = (0.5, 0.0)
            self.nav.step((0.5, 0.0, math.pi), [])
        with patch("tasks.ball_collect.navigation.monotonic", return_value=1.0 + self.config["turn_timeout_s"]):
            with self.assertRaises(TimeoutError):
                self.nav.step(None, [], wheel_yaw=math.pi)
