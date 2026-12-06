import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

from tasks.ball_collect.ros_debug import RosDebug, overlay_lines
from tasks.ball_collect.run import load_config


DEBUG = Path(__file__).resolve().parents[1] / "configs/collector_debug.json"


class RosDebugTest(unittest.TestCase):
    def test_overlay_distinguishes_preview_and_sent_commands(self):
        preview = overlay_lines('{"factory_car_preview":"$Car:0,0,0,0!"}', (0, 0, 0), 10, None)
        self.assertIn("STOP", preview[1])
        self.assertEqual(preview[2], "C26 PREVIEW: $Car:0,0,0,0!")
        sent = overlay_lines('{"c26_command_sent":"$Car:0.1,0.2,0.2,0.1!"}', (0.1, -0.05, 0), 3, 2)
        self.assertIn("FWD + RIGHT", sent[1])
        self.assertEqual(sent[2], "C26 SENT: $Car:0.1,0.2,0.2,0.1!")
        self.assertEqual(sent[3], "YOLO: 3.0 FPS  |  LOOP: 2.0 Hz")

    def test_debug_config_cannot_start_drive(self):
        with self.assertRaisesRegex(ValueError, "c26_watchdog_verified"):
            load_config(DEBUG, live=True, protocol="c26")

    def test_live_parameters_and_compressed_image(self):
        settings = load_config(DEBUG, live=False)["debug_ros2"]
        parameters = {}
        publishers = {}
        node = Mock()
        node.declare_parameter.side_effect = parameters.__setitem__
        node.get_parameter.side_effect = lambda name: SimpleNamespace(value=parameters[name])

        def publisher(_message_type, topic, _qos):
            publish = Mock()
            publish.get_subscription_count.return_value = 1
            publishers[topic] = publish
            return publish

        node.create_publisher.side_effect = publisher
        ros = Mock(create_node=Mock(return_value=node))

        def image_message(**kwargs):
            return SimpleNamespace(header=SimpleNamespace(), **kwargs)

        def twist_message():
            return SimpleNamespace(header=SimpleNamespace(), twist=SimpleNamespace(
                linear=SimpleNamespace(), angular=SimpleNamespace(),
            ))

        message_modules = {
            "rclpy": ros,
            "rclpy.qos": SimpleNamespace(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
            "rclpy.signals": SimpleNamespace(SignalHandlerOptions=Mock()),
            "geometry_msgs.msg": SimpleNamespace(TwistStamped=twist_message),
            "rcl_interfaces.msg": SimpleNamespace(SetParametersResult=SimpleNamespace),
            "sensor_msgs.msg": SimpleNamespace(CompressedImage=image_message),
            "std_msgs.msg": SimpleNamespace(Float64=SimpleNamespace, String=SimpleNamespace),
        }
        yolo = SimpleNamespace(confidence=0.3, iou=0.7)
        with patch.dict("sys.modules", message_modules):
            debug = RosDebug(settings, yolo)
        self.addCleanup(debug.close)
        update = SimpleNamespace(name="yolo_confidence", value=0.45)
        self.assertTrue(debug.validate_parameters([update]).successful)
        self.assertFalse(debug.validate_parameters([SimpleNamespace(name="jpeg_quality", value=101)]).successful)
        parameters[update.name] = update.value
        debug.update_parameters()
        self.assertEqual(yolo.confidence, 0.45)
        ros.spin_once.assert_called_once_with(node, timeout_sec=0)

        image = np.zeros((60, 80, 3), dtype=np.uint8)
        with patch("tasks.ball_collect.ros_debug.monotonic", side_effect=[1.0, 1.1, 1.25]):
            for _ in range(3):
                debug.publish(image, [(5, 20, 25, 45)], [0.9], (0.1, -0.05, 0.0), 12.0, "{}")
        sent_images = publishers["~/image/compressed"].publish
        self.assertEqual(sent_images.call_count, 2)
        message = sent_images.call_args.args[0]
        decoded = cv2.imdecode(np.asarray(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape, image.shape)
        self.assertTrue(decoded.any())
        self.assertFalse(image.any())
        twist = publishers["~/velocity_preview"].publish.call_args.args[0]
        self.assertEqual(twist.twist.linear.x, 0.1)
        self.assertEqual(twist.twist.linear.y, -0.05)
        self.assertEqual(publishers["~/detector_ms"].publish.call_count, 3)
        self.assertEqual(publishers["~/loop_hz"].publish.call_count, 2)
        self.assertAlmostEqual(publishers["~/yolo_fps"].publish.call_args.args[0].data, 1000 / 12)
