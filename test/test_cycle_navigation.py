import io
import json
import math
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from tasks.ball_collect.cycle import CycleNavigator
from tasks.ball_collect.navigation import STOP
from tasks.ball_collect.odometry import RoundFrame
from tasks.ball_collect.run import ROOT, load_config, run


def sight(wall, along=0.0, yaw=math.pi, margin=200.0, center=(720.0, 540.0)):
    return {
        "wall_distance_m": wall,
        "along_m": along,
        "yaw": yaw,
        "distance_m": math.hypot(wall, along),
        "corners_px": None,
        "center_px": center,
        "margin_px": margin,
        "edge_frames": None,
        "width_px": 1440,
        "height_px": 1080,
    }


class RoundFrameTest(unittest.TestCase):
    def test_anchor_puts_the_car_at_the_origin_and_the_tag_at_the_wall(self):
        frame = RoundFrame()
        frame.step(sight(0.40, 0.10))
        self.assertTrue(frame.anchored)
        self.assertEqual(frame.pose, (0.0, 0.0, 0.0))
        self.assertAlmostEqual(frame.tag[0], 0.40)
        self.assertAlmostEqual(frame.tag[1], 0.10)
        self.assertAlmostEqual(frame.normal[0], -1.0)
        self.assertAlmostEqual(frame.normal[1], 0.0)
        self.assertAlmostEqual(frame.wall_distance_m, 0.40)

    def test_odometry_moves_the_car_and_tag_sighting_corrects_it(self):
        frame = RoundFrame()
        frame.step(sight(0.40, 0.10))
        frame.step(None, (0.10, 0.05, 0.0))
        self.assertAlmostEqual(frame.pose[0], 0.10)
        self.assertAlmostEqual(frame.pose[1], 0.05)
        self.assertAlmostEqual(frame.wall_distance_m, 0.30)
        frame.step(sight(0.28, 0.10))
        self.assertAlmostEqual(frame.pose[0], 0.12)
        self.assertAlmostEqual(frame.pose[1], 0.0)
        self.assertAlmostEqual(frame.pose[2], 0.0)
        self.assertEqual(frame.corrections, 1)

    def test_bearing_and_round_conversion_follow_the_car_heading(self):
        frame = RoundFrame()
        frame.step(sight(0.40, 0.0))
        frame.step(None, (0.10, 0.0, 0.0))
        self.assertAlmostEqual(frame.tag_bearing_error(), math.atan2(0.0, 0.30))
        self.assertAlmostEqual(frame.to_round((0.20, 0.10))[0], 0.30)
        self.assertAlmostEqual(frame.to_round((0.20, 0.10))[1], 0.10)
        frame.step(None, (0.0, 0.0, math.pi / 2))
        self.assertAlmostEqual(frame.pose[2], math.pi / 2)
        rotated = frame.to_round((0.20, 0.0))
        self.assertAlmostEqual(rotated[0], 0.10)
        self.assertAlmostEqual(rotated[1], 0.20)


class CycleNavigatorTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "configs/collector.json"
        self.config = json.loads(path.read_text())
        self.nav = CycleNavigator(self.config)
        self.frame = RoundFrame()

    def anchored(self, wall=0.40):
        """已建立本轮坐标系、可直接追球的状态。"""
        frame = RoundFrame()
        frame.step(sight(wall))
        self.nav.phase = "search"
        return frame

    def test_sweeps_for_the_tag_then_anchors_the_round(self):
        velocity, reason = self.nav.step(self.frame, [], None, now=0.0)
        self.assertEqual(reason, "sweeping for wall tag")
        self.assertEqual(velocity[:2], (0.0, 0.0))
        self.assertNotEqual(velocity[2], 0.0)
        self.nav.last_bearing = 0.5
        velocity, reason = self.nav.step(self.frame, [], None, now=0.1)
        self.assertEqual(reason, "turning toward wall tag")
        self.assertGreater(velocity[2], 0.0)
        velocity, reason = self.nav.step(self.frame, [], sight(0.40), now=0.2)
        self.assertEqual((velocity, reason), (STOP, "round frame anchored"))
        self.assertEqual(self.nav.phase, "search")
        self.assertTrue(self.frame.anchored)

    def test_prefers_a_denser_cluster_inside_the_same_distance_band(self):
        self.nav.ball_band = 0.25
        self.nav.neighbor_radius = 0.10
        pairs = [((0.35, 0.0), (0.30, 0.0)),
                 ((0.87, 0.06), (0.52, 0.06)),
                 ((0.88, 0.06), (0.53, 0.06))]
        # 单独的球离车更近，但近距区间内另一处有两颗相邻的球。
        self.assertEqual(self.nav.choose_candidate(pairs)[1], (0.52, 0.06))
        self.assertEqual(self.nav.choose_candidate(pairs[:1])[1], (0.30, 0.0))

    def test_moves_along_the_wall_when_no_ball_is_left_near_it(self):
        frame = self.anchored(0.30)
        velocity, reason = self.nav.step(frame, [], sight(0.30), now=0.0)
        self.assertEqual(reason, "search along wall")
        # 边挤边扫：保留极低速推进，否则球停在正前方时永远扫不到。
        self.assertGreater(velocity[0], 0.0)
        self.assertLess(velocity[0], 0.05)
        self.assertNotEqual(velocity[1], 0.0)

    def test_search_drives_forward_with_a_lateral_sweep_far_from_the_wall(self):
        frame = self.anchored(0.80)
        velocity, reason = self.nav.step(frame, [], sight(0.80), now=0.0)
        self.assertEqual(reason, "search ball")
        self.assertGreater(velocity[0], 0.0)
        self.assertNotEqual(velocity[1], 0.0)

    def test_stops_and_recovers_the_tag_before_pushing(self):
        frame = self.anchored(0.35)
        self.nav.phase = "approach"
        self.nav.target = (0.14, 0.0)
        self.nav.visual_target = (0.14, 0.0)
        velocity, reason = self.nav.step(frame, [(0.14, 0.0)], None, now=0.0)
        self.assertEqual((velocity, reason), (STOP, "waiting for wall tag before push"))
        self.nav.last_bearing = -0.4
        velocity, _ = self.nav.step(frame, [], None, now=0.1)
        self.assertEqual(velocity[:2], (0.0, 0.0))
        self.assertLess(velocity[2], 0.0)

    def test_push_holds_one_second_then_retreats_at_least_one_metre(self):
        frame = self.anchored(0.60)
        self.nav.phase = "push"
        self.nav.heading = 0.0
        # 车体中心距墙 0.25 m，叉尖前伸 0.15 m，正好到 0.10 m 停车线。
        frame.pose = (0.35, 0.0, 0.0)
        velocity, reason = self.nav.step(frame, [], sight(0.25), now=0.0)
        self.assertEqual((velocity, reason), (STOP, "stop line reached"))
        self.assertEqual(self.nav.phase, "dwell")
        self.assertEqual(self.nav.rounds, 1)
        _, reason = self.nav.step(frame, [], sight(0.25), now=0.5)
        self.assertEqual(reason, "holding at stop line")
        self.assertEqual(self.nav.rounds, 1)
        _, reason = self.nav.step(frame, [], sight(0.25), now=1.0)
        self.assertEqual(reason, "starting retreat")
        self.assertEqual(self.nav.phase, "retreat")
        self.assertAlmostEqual(self.nav.retreat_start_wall, 0.25)
        velocity, reason = self.nav.step(frame, [], sight(0.90), now=1.1)
        self.assertEqual(reason, "retreat from wall")
        self.assertLess(velocity[0], 0.0)
        # 墙距增加 1.00 m 以上才算退够。
        frame.pose = (-0.60, 0.0, 0.0)
        self.assertEqual(self.nav.step(frame, [], sight(1.20), now=1.2)[1], "retreat from wall")
        frame.pose = (-0.70, 0.0, 0.0)
        velocity, reason = self.nav.step(frame, [], sight(1.30), now=1.3)
        self.assertEqual((velocity, reason), (STOP, "retreat complete"))
        self.assertEqual(self.nav.phase, "find_tag")
        self.assertIsNone(self.nav.retreat_start_wall)

    def test_retreat_pauses_without_tag_and_finishes_after_the_final_round(self):
        frame = self.anchored(0.60)
        self.nav.phase = "push"
        self.nav.heading = 0.0
        frame.pose = (0.35, 0.0, 0.0)
        self.nav.step(frame, [], sight(0.25), now=0.0)
        self.nav.step(frame, [], sight(0.25), now=1.0)
        self.assertEqual(self.nav.phase, "retreat")
        velocity, reason = self.nav.step(frame, [], None, now=1.1)
        self.assertEqual((velocity, reason), (STOP, "retreat paused without wall tag"))

        frame = self.anchored(0.60)
        self.nav.rounds = self.config["cycle_rounds"] - 1
        self.nav.phase = "push"
        self.nav.heading = 0.0
        frame.pose = (0.35, 0.0, 0.0)
        self.nav.step(frame, [], sight(0.25), now=2.0)
        self.assertEqual(self.nav.rounds, self.config["cycle_rounds"])
        velocity, reason = self.nav.step(frame, [], sight(0.25), now=3.0)
        self.assertEqual((velocity, reason), (STOP, "final round complete"))
        self.assertEqual(self.nav.phase, "finished")

    def test_retreat_turns_toward_the_tag_that_left_the_frame(self):
        frame = self.anchored(0.60)
        self.nav.phase = "push"
        self.nav.heading = 0.0
        frame.pose = (0.35, 0.0, 0.0)
        self.nav.step(frame, [], sight(0.25), now=0.0)
        self.nav.step(frame, [], sight(0.25), now=1.0)
        self.nav.last_bearing = 0.6
        velocity, reason = self.nav.step(frame, [], None, now=1.1)
        self.assertEqual(reason, "retreat paused, turning to wall tag")
        self.assertEqual(velocity[:2], (0.0, 0.0))
        self.assertGreater(velocity[2], 0.0)

    def test_slows_down_when_corners_are_predicted_to_leave_the_frame(self):
        frame = self.anchored(0.80)
        predicted = sight(0.80)
        predicted["edge_frames"] = 1.0
        velocity, _ = self.nav.step(frame, [], predicted, now=0.0)
        centred, _ = self.nav.step(self.anchored(0.80), [], sight(0.80), now=0.0)
        self.assertAlmostEqual(velocity[1], centred[1] * 0.5)

    def test_slows_down_when_the_tag_moves_towards_the_image_edge(self):
        frame = self.anchored(0.80)
        velocity, _ = self.nav.step(frame, [], sight(0.80, margin=10.0, center=(300.0, 540.0)),
                                    now=0.0)
        centred, _ = self.nav.step(self.anchored(0.80), [], sight(0.80), now=0.0)
        self.assertAlmostEqual(velocity[1], centred[1] * 0.5)
        self.assertGreater(velocity[2], 0.0)


class CycleRunTest(unittest.TestCase):
    def test_run_anchors_the_round_and_reports_the_wall_distance(self):
        args = SimpleNamespace(
            calibration=None, vision="hsv-diameter", follow_ball=False, images=None, serial="test",
            port="test", drive=False, protocol="collect1", frames=3, output=None,
            mission_mode="cycle", threads=None,
        )
        config = load_config(ROOT / "configs/collector.json", False)
        image = SimpleNamespace(shape=(1080, 1440, 3))
        camera = Mock()
        camera.read.return_value = (image, None)
        ground = Mock(image_size=(1440, 1080), minimum_candidate_forward_m=0.06)
        ground.position_from_diameter.return_value = {"x_m": 0.25, "y_m": 0.0}
        detector = Mock()
        detector.detect.return_value = ([object()], None)
        tag = Mock()
        tag.sight.side_effect = [sight(0.60), sight(0.60), sight(0.60)]
        with (
            patch.dict("sys.modules", {"ball_camera": SimpleNamespace(HikCamera=Mock(return_value=camera))}),
            patch("tasks.ball_collect.run.GroundProjector", return_value=ground),
            patch("tasks.ball_collect.run.HsvBallDetector", return_value=detector),
            patch("tasks.ball_collect.run.WallTag", return_value=tag),
            redirect_stdout(io.StringIO()) as output,
        ):
            run(args, config)
        rows = [json.loads(line) for line in output.getvalue().splitlines()]
        self.assertEqual(len(rows), 3)
        self.assertEqual(rows[0]["reason"], "round frame anchored")
        self.assertAlmostEqual(rows[0]["cycle"]["pose"][0], 0.0)
        self.assertEqual(rows[1]["reason"], "confirming target")
        self.assertAlmostEqual(rows[1]["cycle"]["wall_distance_m"], 0.60)
        self.assertEqual(rows[2]["phase"], "approach")
        self.assertEqual(rows[2]["releases"], 0)


if __name__ == "__main__":
    unittest.main()
