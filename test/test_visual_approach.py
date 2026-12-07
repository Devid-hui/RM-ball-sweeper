import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch

from tasks.ball_collect.navigation import BALL_LOCK_MAX_FORWARD_M, BallFollower, Navigator, STOP


class VisualApproachTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "configs/collector.json"
        self.config = json.loads(path.read_text())
        # Use a speed that exercises the limit even at the closest test target.
        self.config["visual_approach_speed_m_s"] = 0.05
        self.config["no_tag_search_speed_m_s"] = 0.10
        self.nav = Navigator(self.config)
        self.pose = (0.75, 0.0, math.pi)

    def test_follow_ball_keeps_target_and_stops_at_standoff(self):
        follow = BallFollower(self.config, minimum_candidate_forward_m=0.16)
        self.assertEqual(follow.step([(0.10, 0.0)])[0], STOP)
        self.assertGreater(follow.step([(0.23, 0.08)])[0][0], 0)
        velocity, _ = follow.step([(0.21, 0.07), (0.17, -0.10)])
        self.assertGreater(velocity[0], 0)
        self.assertGreater(velocity[1], 0)
        self.assertAlmostEqual(math.hypot(*velocity[:2]), self.config["visual_approach_speed_m_s"])
        self.assertEqual(follow.step([(0.14, 0.07)]), (STOP, "ball at standoff"))
        self.assertEqual(follow.step([])[0], STOP)
        self.assertGreater(follow.step([(0.34, 0.0)])[0][0], 0)

    def test_follow_ball_coasts_forward_only_during_brief_loss(self):
        follow = BallFollower(self.config, minimum_candidate_forward_m=0.16)
        with patch("tasks.ball_collect.navigation.monotonic", side_effect=[100.0, 100.2, 101.0]):
            velocity, _ = follow.step([(0.34, 0.08)])
            self.assertEqual(follow.step([]), ((velocity[0], 0.0, 0.0), "ball lost, continuing forward"))
            self.assertEqual(follow.step([]), (STOP, "no visible ball"))

    def test_approaches_in_chassis_coordinates_and_drives_straight_on_loss(self):
        velocity, _ = self.nav.step(None, [(0.45, 0.25), (0.28, -0.10)])
        forward, left, turn = velocity
        self.assertGreater(forward, 0)
        self.assertLess(left, 0)
        self.assertEqual(turn, 0)
        self.assertAlmostEqual(math.hypot(forward, left), self.config["visual_approach_speed_m_s"])
        for x in (0.36, 0.42, 0.46):
            self.assertEqual(self.nav.step(None, [(x, -0.10)])[1], "approach by camera")
        loss_velocity, reason = self.nav.step(None, [])
        self.assertEqual((loss_velocity[0], loss_velocity[2]), (0.10, 0.0))
        self.assertEqual(loss_velocity[1], 0.0)
        self.assertEqual(reason, "advancing after ball loss without wall tag")
        self.assertEqual(self.nav.step(None, [(0.60, 0.30)])[0], STOP)

    def test_search_drives_straight_without_tag_until_ball_is_visible(self):
        for phase in ("lane_start", "search"):
            with self.subTest(phase=phase):
                nav = Navigator(self.config, search_speed_m_s=0.12)
                nav.phase = phase
                search_velocity, reason = nav.step(None, [])
                self.assertEqual((search_velocity[0], search_velocity[2]), (0.10, 0.0))
                self.assertEqual(search_velocity[1], 0.0)
                self.assertEqual(reason, "searching forward without wall tag")
                self.assertEqual(nav.phase, phase)
                velocity, reason = nav.step(None, [(0.28, -0.10)])
                self.assertEqual(reason, "approach by camera")
                self.assertGreater(velocity[0], 0.0)
                self.assertLess(velocity[1], 0.0)

    def test_close_miss_holds_stop_and_then_searches(self):
        for pose in (None, (1.2, 0.0, math.pi)):
            with self.subTest(pose=pose):
                nav = Navigator(self.config)
                ball = (0.274, -0.079)
                nav.step(pose, [ball])
                self.assertEqual(nav.step(pose, []), (STOP, "waiting to reacquire near ball"))
                self.assertEqual(nav.step(pose, [(0.5, 0.2)]), (STOP, "waiting to reacquire near ball"))
                self.assertEqual(nav.step(pose, []), (STOP, "near ball lost, resuming search"))
                self.assertEqual(nav.phase, "search")
                self.assertIsNone(nav.visual_target)
                self.assertNotEqual(nav.step(pose, [])[0], STOP)

    def test_reacquiring_close_ball_resets_loss_count(self):
        nav = Navigator(self.config)
        ball = (0.274, -0.079)
        pose = (1.2, 0.0, math.pi)
        for _ in range(2):
            self.assertEqual(nav.step(pose, [ball])[1], "approach by camera")
            self.assertEqual(nav.step(pose, []), (STOP, "waiting to reacquire near ball"))
            self.assertEqual(nav.step(pose, []), (STOP, "waiting to reacquire near ball"))
        self.assertEqual(nav.phase, "visual_approach")

    def test_new_ball_limit_applies_to_all_wall_mission_search_phases(self):
        for phase in ("wall_retreat_scan", "lane_start", "search"):
            for pose in (None, (1.0, 0.0, math.pi)):
                with self.subTest(phase=phase, pose=pose):
                    nav = Navigator(self.config)
                    nav.phase = phase
                    nav.step(pose, [(BALL_LOCK_MAX_FORWARD_M + 0.001, 0.0)])
                    self.assertIsNone(nav.visual_target)
                    self.assertIsNone(nav.target)
                    nav.step(pose, [(BALL_LOCK_MAX_FORWARD_M, 0.08), (BALL_LOCK_MAX_FORWARD_M + 0.01, 0.0)])
                    self.assertEqual(nav.visual_target, (BALL_LOCK_MAX_FORWARD_M, 0.08))

    def test_first_ball_interrupts_search_and_sets_a_direct_motion_vector(self):
        ball = (0.28, -0.10)
        for pose in (None, (1.05, 0.0, math.pi)):
            with self.subTest(pose=pose):
                nav = Navigator(self.config)
                nav.phase = "search"
                nav.step(None, [])
                (forward, left, yaw), reason = nav.step(pose, [ball])
                self.assertEqual(reason, "approach by camera")
                self.assertGreater(forward, 0.0)
                self.assertAlmostEqual(left / forward, ball[1] / ball[0])
                self.assertEqual(yaw, 0.0)

    def test_search_resumes_lane_guidance_when_tag_returns(self):
        self.nav.phase = "search"
        self.nav.step(None, [])
        _, reason = self.nav.step(self.pose, [])
        self.assertEqual(reason, "searching forward with wall tag")

    def test_search_sweep_alternates_and_restarts_after_tag(self):
        self.config["wall_retreat_m"] = None
        self.nav = Navigator(self.config)
        self.nav.phase = "search"
        with patch("tasks.ball_collect.navigation.monotonic", side_effect=[100.0, 101.5, 103.0, 106.0, 107.0]):
            left, _ = self.nav.step(None, [])
            forward, _ = self.nav.step(None, [])
            right, _ = self.nav.step(None, [])
            left_again, _ = self.nav.step(None, [])
            self.nav.step(self.pose, [])
            restart, _ = self.nav.step(None, [])
        peak = 0.10 * 2 * math.pi / 6.0
        self.assertAlmostEqual(left[1], peak)
        self.assertAlmostEqual(forward[1], 0.0)
        self.assertAlmostEqual(right[1], -peak)
        self.assertTrue(all(velocity[2] == 0.0 for velocity in (left, forward, right, left_again, restart)))
        self.assertEqual(left_again, left)
        self.assertEqual(restart, left)

    def test_standoff_survives_missing_ball_distractor_and_flickering_tag(self):
        start = self.config["fork_forward_m"] + self.config["visual_standoff_m"]
        ball = [(start, 0.0)]
        self.assertEqual(self.nav.step(None, ball)[0], STOP)
        self.assertEqual(self.nav.step(None, []), (STOP, "waiting to reacquire near ball"))
        for pose, balls in [(None, ball), (None, [(0.5, 0.1)]),
                            (self.pose, ball), (None, [(start + 0.03, 0.0)]), (self.pose, ball)]:
            self.assertEqual(self.nav.step(pose, balls)[0], STOP)
            self.assertEqual(self.nav.phase, "wait_for_tag")
        self.assertEqual(self.nav.step(self.pose, ball)[0], STOP)
        self.assertEqual(self.nav.phase, "approach")

        # 车向墙前进 5 cm，同一个球在车体系中也应近 5 cm。
        closer = (self.pose[0] - 0.05, 0.0, math.pi)
        self.nav.step(closer, [(start - 0.05, 0.0)])
        self.assertEqual(self.nav.phase, "push")
        self.assertGreater(self.nav.step(closer, [])[0][0], 0)
        self.assertEqual(self.nav.step(None, [(0.40, 0.0)])[0], STOP)
        self.assertEqual(self.nav.phase, "push")

    def test_waits_for_alignment_and_skips_ball_in_drop_zone(self):
        near = [(0.14, 0.0)]
        self.nav.step(None, near)
        angled = (0.75, 0.16, math.pi)
        for _ in range(2):
            self.nav.step(angled, near)
        self.assertNotEqual(self.nav.step(angled, near)[0][2], 0)
        self.assertEqual(self.nav.phase, "approach")
        self.assertEqual(self.nav.step(None, near)[0], STOP)
        # 新的墙标观测把球定位到投放区内。
        self.assertEqual(self.nav.step((0.40, 0.0, math.pi), near), (STOP, "wall retreat started"))
        self.assertEqual(self.nav.phase, "wall_retreat")


if __name__ == "__main__":
    unittest.main()
