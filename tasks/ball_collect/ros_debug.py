"""采球的 ROS 2 画面、指标和参数服务。"""
import json
from array import array
from math import isfinite
from time import monotonic

import cv2


PARAMETERS = {
    "image_hz": (float, 0.5, 15.0, 5.0),
    "jpeg_quality": (int, 25, 95, 70),
    "yolo_confidence": (float, 0.01, 1.0, None),
    "yolo_nms_iou": (float, 0.01, 1.0, None),
}


def check_parameter(name, value):
    kind, lower, upper, _ = PARAMETERS[name]
    if type(value) is not kind or not isfinite(value) or not lower <= value <= upper:
        raise ValueError(f"{name} 须为 {lower} 到 {upper} 之间的 {kind.__name__}")


def debug_settings(settings):
    if not isinstance(settings, dict) or type(settings.get("enable", False)) is not bool:
        raise ValueError("debug_ros2 须为对象，enable 须为布尔值")
    for name, value in settings.items():
        if name == "enable":
            continue
        if name not in PARAMETERS:
            raise ValueError(f"未知的 debug_ros2 参数 {name}")
        check_parameter(name, value)
    return settings


def overlay_lines(status, velocity, yolo_fps, loop_hz):
    record = json.loads(status)
    forward, left, turn = velocity
    axes = zip(velocity, ("FWD", "LEFT", "TURN CCW"), ("REV", "RIGHT", "TURN CW"))
    direction = " + ".join(positive if value > 0 else negative
                           for value, positive, negative in axes if abs(value) >= 0.0001) or "STOP"
    sent, preview = record.get("c26_command_sent"), record.get("factory_car_preview")
    if sent:
        command = f"C26 SENT: {sent}"
    elif preview:
        command = f"C26 PREVIEW: {preview}"
    else:
        command = "C26 CMD: --"
    yolo = "--" if yolo_fps is None else f"{yolo_fps:.1f}"
    loop = "--" if loop_hz is None else f"{loop_hz:.1f}"
    return (
        f"{record.get('phase', '--')} | {record.get('reason', '--')}",
        f"PLAN: {direction}  X {forward:+.3f}  Y {left:+.3f} m/s  W {turn:+.3f} rad/s",
        command,
        f"YOLO: {yolo} FPS  |  LOOP: {loop} Hz",
    )


class RosDebug:
    def __init__(self, settings, yolo):
        try:
            import rclpy
            from geometry_msgs.msg import TwistStamped
            from rcl_interfaces.msg import SetParametersResult
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from sensor_msgs.msg import CompressedImage
            from std_msgs.msg import Float64, String
        except ImportError as error:
            raise RuntimeError("ROS 2 调试需要 source /opt/ros/<发行版>/setup.bash，并使用兼容的 Python") from error

        self.ros = rclpy
        self.result_type = SetParametersResult
        self.yolo = yolo
        self.image_type, self.twist_type, self.float_type, self.string_type = CompressedImage, TwistStamped, Float64, String
        self.last_image = float("-inf")
        self.last_frame = None
        self.node = None
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.node = rclpy.create_node("ball_collect_debug")
            for name in ("image_hz", "jpeg_quality"):
                self.node.declare_parameter(name, settings.get(name, PARAMETERS[name][3]))
            if yolo is not None:
                self.node.declare_parameter("yolo_confidence", settings.get("yolo_confidence", yolo.confidence))
                self.node.declare_parameter("yolo_nms_iou", settings.get("yolo_nms_iou", yolo.iou))
            self.node.add_on_set_parameters_callback(self.validate_parameters)
            images = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.image = self.node.create_publisher(CompressedImage, "~/image/compressed", images)
            self.velocity = self.node.create_publisher(TwistStamped, "~/velocity_preview", 1)
            self.detector_ms = self.node.create_publisher(Float64, "~/detector_ms", 1)
            self.yolo_fps = self.node.create_publisher(Float64, "~/yolo_fps", 1) if yolo is not None else None
            self.loop_hz = self.node.create_publisher(Float64, "~/loop_hz", 1)
            self.status = self.node.create_publisher(String, "~/status", 1)
        except BaseException:
            self.close()
            raise

    def validate_parameters(self, parameters):
        try:
            for parameter in parameters:
                if parameter.name in PARAMETERS:
                    check_parameter(parameter.name, parameter.value)
        except ValueError as error:
            return self.result_type(successful=False, reason=str(error))
        return self.result_type(successful=True)

    def parameter(self, name):
        return self.node.get_parameter(name).value

    def update_parameters(self):
        self.ros.spin_once(self.node, timeout_sec=0)
        if self.yolo is not None:
            self.yolo.confidence = self.parameter("yolo_confidence")
            self.yolo.iou = self.parameter("yolo_nms_iou")

    def publish(self, image, boxes, scores, velocity, detector_ms, status):
        now = monotonic()
        stamp = self.node.get_clock().now().to_msg()
        twist = self.twist_type()
        twist.header.stamp, twist.header.frame_id = stamp, "base_link"
        twist.twist.linear.x, twist.twist.linear.y, twist.twist.angular.z = map(float, velocity)
        self.velocity.publish(twist)
        self.detector_ms.publish(self.float_type(data=detector_ms))
        yolo_fps = None
        if self.yolo_fps is not None and detector_ms > 0:
            yolo_fps = 1000.0 / detector_ms
            self.yolo_fps.publish(self.float_type(data=yolo_fps))
        loop_hz = None
        if self.last_frame is not None and now > self.last_frame:
            loop_hz = 1.0 / (now - self.last_frame)
            self.loop_hz.publish(self.float_type(data=loop_hz))
        self.last_frame = now
        self.status.publish(self.string_type(data=status))
        if now - self.last_image >= 1.0 / self.parameter("image_hz") and self.image.get_subscription_count():
            self.publish_image(image, boxes, scores, stamp, overlay_lines(status, velocity, yolo_fps, loop_hz))
            self.last_image = now

    def publish_image(self, image, boxes, scores, stamp, lines):
        annotated = image.copy()
        for (x0, y0, x1, y1), score in zip(boxes, scores):
            left, top, right, bottom = map(round, (x0, y0, x1, y1))
            cv2.rectangle(annotated, (left, top), (right, bottom), (0, 230, 120), 2)
            cv2.putText(annotated, f"{score:.2f}", (left, max(12, top - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 230, 120), 1, cv2.LINE_AA)
        font = cv2.FONT_HERSHEY_SIMPLEX
        # 细小的回放图也能缩放文字，实际相机画面使用正常字号。
        width = max(cv2.getTextSize(line, font, 1.0, 1)[0][0] for line in lines)
        scale = min(0.65, max(1, annotated.shape[1] - 16) / max(1, width))
        line_height = max(10, round(32 * scale))
        end = (min(annotated.shape[1] - 1, round(width * scale) + 16),
               min(annotated.shape[0] - 1, line_height * len(lines) + 8))
        cv2.rectangle(annotated, (0, 0), end, (20, 20, 20), -1)
        for row, line in enumerate(lines, 1):
            cv2.putText(annotated, line, (8, row * line_height), font, scale,
                        (240, 240, 240), 1, cv2.LINE_AA)
        ok, encoded = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, self.parameter("jpeg_quality")])
        if ok:
            message = self.image_type(format="jpeg", data=array("B", encoded.tobytes()))
            message.header.stamp, message.header.frame_id = stamp, "hikrobot_optical_frame"
            self.image.publish(message)

    def close(self):
        try:
            if self.node is not None:
                self.node.destroy_node()
        finally:
            self.ros.try_shutdown()
