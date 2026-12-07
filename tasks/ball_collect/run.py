"""采球主入口。图片回放和相机预演输出轮速，实车模式通过 UART 下发。"""
import argparse
import json
import signal
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from functools import partial
from math import atan2, isfinite, tau
from pathlib import Path

import cv2

from tasks.ball_collect.navigation import STOP, BallFollower, Navigator, angle_error, fast_follow_velocity
from tasks.ball_collect.openrf1 import (
    C26, ENCODER_SIGN_ABCD, LEGACY_CHANNEL_ORDER, WHEEL_ORDER, OpenRF1, WheelHeading, c26_command,
)
from tasks.ball_collect.ros_debug import RosDebug, debug_settings
from tasks.ball_collect.odometry import WallOdometry
from tasks.ball_collect.wall_tag import TagViewGuard, WallTag
from tasks.ball_detect.detect_cpu import BallDetector, image_frames
from tasks.ball_detect.ground_position import BALL_RADIUS_M, GroundProjector
from tasks.ball_detect.hsv import HsvBallDetector


ROOT = Path(__file__).resolve().parents[2]
MAX_TAG_YAW_JUMP_RAD = 0.35
PUSH_WHEEL_RAD_S = 3.667
RETREAT_WHEEL_RAD_S = 2.50
BALL_LOSS_REASONS = ("visual target lost", "no visible ball", "ball lost, continuing forward")
C26_MISSION_DEFAULTS = {
    "c26_mission_search_speed_m_s": 0.575,
    "c26_mission_approach_speed_m_s": 0.30,
    "c26_mission_collect_speed_m_s": 0.20,
    "c26_mission_slow_distance_m": 0.30,
}


def load_config(path, live, protocol="collect1"):
    config = json.loads((ROOT / "configs/collector.json").read_text())
    settings = json.loads(path.read_text())
    config.update(settings)
    debug_settings(config.get("debug_ros2", {}))
    for key in ("wheel_radius_m", "wheelbase_m", "track_m", "fork_forward_m", "fork_width_m",
                "tag_size_m", "search_speed_m_s", "approach_speed_m_s", "push_speed_m_s",
                "visual_approach_speed_m_s", "visual_standoff_m", "push_entry_gap_m", "reverse_m",
                "max_wheel_rad_s", "max_frame_age_s", "camera_startup_timeout_s",
                "run_limit_s", "turn_timeout_s", "diameter_scale", "c26_command_scale"):
        if not isfinite(config[key]) or config[key] <= 0:
            raise ValueError(f"{key} 须为正数")
    for key in ("no_tag_search_speed_m_s", "no_tag_sweep_amplitude_m", "no_tag_sweep_period_s"):
        value = config.get(key, 1.0)
        if type(value) not in (int, float) or not isfinite(value) or value <= 0:
            raise ValueError(f"{key} 须为正数")
    retreat = config.get("wall_retreat_m")
    if retreat is not None:
        for key in ("wall_retreat_m", "wall_retreat_trigger_m", "wall_retreat_lost_ball_trigger_m",
                    "wall_retreat_pause_s", "wall_retreat_speed_m_s", "wall_odometry_max_age_s",
                    "wall_odometry_max_travel_m", "wall_odometry_margin_m"):
            value = config.get(key)
            if type(value) not in (int, float) or not isfinite(value) or value <= 0:
                raise ValueError(f"{key} 须为正数")
    speed = config.get("c26_drive_speed_m_s")
    if speed is not None and (not isfinite(speed) or speed <= 0):
        raise ValueError("c26_drive_speed_m_s 须为正数")
    for key, default in C26_MISSION_DEFAULTS.items():
        value = config.setdefault(key, default)
        if not isinstance(value, (float, int)) or isinstance(value, bool) or not isfinite(value) or value <= 0:
            raise ValueError(f"{key} 须为正数")
    if not (config["c26_mission_collect_speed_m_s"] <= config["c26_mission_approach_speed_m_s"]
            <= config["c26_mission_search_speed_m_s"]):
        raise ValueError("C26 完整任务速度须满足 收集速度 ≤ 接近速度 ≤ 巡线速度")
    midpoint_speed = config.get("c26_loss_mid_speed_m_s", 0.20)
    if not isfinite(midpoint_speed) or midpoint_speed <= 0:
        raise ValueError("c26_loss_mid_speed_m_s 须为正数")
    midpoint_s = config.get("c26_loss_mid_s", 2.0)
    stop_s = config.get("c26_loss_stop_s", 5.0)
    if not isfinite(midpoint_s) or not isfinite(stop_s) or not 0 < midpoint_s < stop_s:
        raise ValueError("时长须满足 0 < c26_loss_mid_s < c26_loss_stop_s")
    if config["fork_width_m"] <= 2 * BALL_RADIUS_M:
        raise ValueError("前叉内宽必须大于球径")
    if config["visual_standoff_m"] <= BALL_RADIUS_M:
        raise ValueError("无墙标时，球心与前叉前缘的预留距离须大于球半径")
    xmin, ymin, xmax, ymax = config["drop_zone"]
    if (not all(map(isfinite, (xmin, ymin, xmax, ymax))) or xmin <= 0
            or min(xmax - xmin, ymax - ymin) <= 2 * BALL_RADIUS_M):
        raise ValueError("drop_zone 须为有效的 [xmin, ymin, xmax, ymax]")
    end = config["lane_end_x_m"]
    if not isfinite(end) or end <= config["fork_forward_m"]:
        raise ValueError("lane_end_x_m 须大于前叉前伸长度")
    if not config["lane_starts"] or any(
        not isfinite(x) or not isfinite(y) or x <= end for x, y in config["lane_starts"]
    ):
        raise ValueError("lane_starts 须填写位于巡线终点后方的起点")
    if type(config["tag_id"]) is not int or not 0 <= config["tag_id"] < 587:
        raise ValueError("tag_id 超出 AprilTag 36h11 范围")
    if type(config["max_deliveries"]) is not int or config["max_deliveries"] < 1:
        raise ValueError("max_deliveries 须为正整数")
    if type(config["turn_direction"]) is not int or abs(config["turn_direction"]) != 1:
        raise ValueError("turn_direction 须为 1（左转）或 -1（右转）")
    if live:
        if protocol == "c26" and config["c26_watchdog_verified"] is not True:
            raise ValueError("C26 实车需要烧录超时停车固件并架空验收，再设置 c26_watchdog_verified 为 true")
        # 旧的实车配置已经要求用户显式填写这两项；预演的示例值不能驱动车轮。
        counts, signs = settings.get("encoder_counts_per_rev"), settings.get("drive_sign_abcd")
        if settings.get("drive_calibrated", counts is not None and signs is not None) is not True:
            raise ValueError("实测每圈计数和轮向后，在实车配置中设置 drive_calibrated 为 true")
        if type(counts) is not int or counts <= 0:
            raise ValueError("实车模式需要填写每轮完整一圈的 encoder_counts_per_rev")
        if signs is None:
            raise ValueError("实车模式需要填写 A、B、C、D 的 drive_sign_abcd")
        if protocol == "collect1" and config["max_wheel_rad_s"] * counts * 20 / tau > 1000000:
            raise ValueError("轮速上限和编码器分辨率超过固件指令范围")
        # 老的实测文件没有轮序字段，按当时使用的接线解释。
        if protocol == "collect1":
            config["wheel_order_abcd"] = settings.get("wheel_order_abcd", list(LEGACY_CHANNEL_ORDER))
    for key in ("drive_sign_abcd", "c26_encoder_sign_abcd"):
        signs = config[key]
        if not isinstance(signs, list) or len(signs) != 4 or any(
            type(sign) is not int or abs(sign) != 1 for sign in signs
        ):
            raise ValueError(f"{key} 须按 A/B/C/D 填写四项，每项为 -1 或 1")
    order = config["wheel_order_abcd"]
    if not isinstance(order, list) or len(order) != 4 or any(order.count(wheel) != 1 for wheel in WHEEL_ORDER):
        raise ValueError("wheel_order_abcd 须按 A/B/C/D 顺序填入 fl、fr、rl、rr 各一次")
    return config


def frame_age_ms(received_ns, limit_s):
    if received_ns is None:
        return None
    age = (time.monotonic_ns() - received_ns) / 1e9
    if not 0 <= age <= limit_s:
        raise TimeoutError("相机帧已过期，停车")
    return age * 1000


def loss_speed(elapsed, start_speed, midpoint_speed, midpoint_s, stop_s):
    midpoint_speed = min(start_speed, midpoint_speed)
    if elapsed < midpoint_s:
        return start_speed + (midpoint_speed - start_speed) * (elapsed / midpoint_s)
    return midpoint_speed * max(0.0, stop_s - elapsed) / (stop_s - midpoint_s)


def detect_frame(detector, image):
    start = time.perf_counter()
    boxes, scores = detector.detect(image)
    return boxes, scores, (time.perf_counter() - start) * 1000


def collection_frames(args, config):
    if args.images:
        yield from image_frames(args.images, raw_orientation=True)
        return

    from ball_camera import HikCamera

    camera = HikCamera(args.serial, exposure_ms=config.get("camera_exposure_ms", 8.0),
                       gain=config.get("camera_gain", 8.0))
    start = last_frame = time.monotonic()
    timeout = config["camera_startup_timeout_s"]
    while time.monotonic() - start < config["run_limit_s"]:
        sample = camera.read()
        if sample is not None:
            last_frame = time.monotonic()
            timeout = config["max_frame_age_s"]
            yield sample
        elif time.monotonic() - last_frame > timeout:
            raise TimeoutError("等待相机帧超时，停车")
        else:
            yield None, None


def open_chassis(args, config, mecanum, stack):
    if not args.drive:
        return None, None
    c26 = args.protocol == "c26"
    counts = config["encoder_counts_per_rev"]
    order = config["wheel_order_abcd"]
    port = args.port or ("ch340" if c26 else "/dev/ttyS4")
    if c26:
        chassis = C26(port, config)
    else:
        chassis = OpenRF1(port, counts, config["drive_sign_abcd"], order)
    stack.callback(chassis.close)
    if not c26 and args.follow_ball:
        return chassis, None
    signs = config["c26_encoder_sign_abcd"] if c26 else ENCODER_SIGN_ABCD
    heading = WheelHeading(
        mecanum, counts, config["max_wheel_rad_s"], order, c26=c26, encoder_sign_abcd=signs,
    )
    return chassis, heading


def run(args, config):
    from ball_chassis import Mecanum

    c26_speed = config.get("c26_drive_speed_m_s") if args.protocol == "c26" else None
    mission_search_speed = collect_speed = slow_distance = None
    if args.protocol == "c26" and not args.follow_ball:
        mission_search_speed = config["c26_mission_search_speed_m_s"]
        collect_speed = config["c26_mission_collect_speed_m_s"]
        slow_distance = config["c26_mission_slow_distance_m"]
        config = dict(config, approach_speed_m_s=config["c26_mission_approach_speed_m_s"])
    elif c26_speed is not None:
        # 只把巡线和对准提速到实车速度。视觉接近和推送保持配置文件里的低速，
        # 否则 8 cm 停车间隙和叉口推送会在高速下一帧冲过去。
        config = dict(config, search_speed_m_s=c26_speed, approach_speed_m_s=c26_speed)
    cv2.setNumThreads(1)
    ground = GroundProjector(args.calibration)
    vision = args.vision or config["vision"]
    if vision == "hsv-diameter":
        detector = HsvBallDetector(config)
        locate = partial(ground.position_from_diameter, scale=config["diameter_scale"])
    elif vision == "onnx-ground":
        detector = BallDetector(threads=args.threads)
        locate = ground.position
    else:
        raise ValueError(f"未知的 vision 配置 {vision!r}")
    follower = navigator = tag = None
    if args.follow_ball:
        follower = BallFollower(config, ground.minimum_candidate_forward_m)
    else:
        navigator = Navigator(config, ground.minimum_candidate_forward_m,
                              search_speed_m_s=mission_search_speed,
                              collect_speed_m_s=collect_speed, slow_distance_m=slow_distance)
        tag = WallTag(ground, config["tag_id"], config["tag_size_m"])
    wall_odometry = WallOdometry(config) if navigator is not None and config.get("wall_retreat_m") is not None else None
    tag_guard = TagViewGuard() if wall_odometry is not None else None
    mecanum = Mecanum(config["wheel_radius_m"], config["wheelbase_m"], config["track_m"])

    with ExitStack() as stack:
        output = stack.enter_context(args.output.open("x")) if args.output else sys.stdout
        debug = None
        debug_config = config.get("debug_ros2", {})
        if debug_config.get("enable"):
            debug = RosDebug(debug_config, detector if vision == "onnx-ground" else None)
            stack.callback(debug.close)
        frames = collection_frames(args, config)
        stack.callback(frames.close)
        chassis, heading = open_chassis(args, config, mecanum, stack)
        use_c26 = chassis is not None and args.protocol == "c26"
        number = 0
        loss_started = None
        loss_start_speed = last_follow_speed = 0.0
        midpoint_speed = config.get("c26_loss_mid_speed_m_s", 0.20)
        midpoint_s = config.get("c26_loss_mid_s", 2.0)
        stop_s = config.get("c26_loss_stop_s", 5.0)
        detection_pool = pending_detection = None
        for image, received_ns in frames:
            if image is None:
                if loss_started is not None and time.monotonic() - loss_started >= stop_s:
                    if chassis is not None:
                        chassis.send(mecanum.inverse(STOP, config["max_wheel_rad_s"]))
                    loss_started = None
                continue
            number += 1
            frame_age_ms(received_ns, config["max_frame_age_s"])
            if (image.shape[1], image.shape[0]) != ground.image_size:
                raise ValueError(f"图像是 {image.shape[1]}×{image.shape[0]}，与标定 {ground.image_size} 不符")
            counts, sampled_at = chassis.read_feedback() if heading is not None else (None, None)
            detection_image = image
            if loss_started is not None or pending_detection is not None:
                boxes, scores, detector_ms = [], [], 0.0
                if pending_detection is not None:
                    job, job_image, job_timestamp = pending_detection
                    if job.done():
                        pending_detection = None
                        result = job.result()
                        if job_timestamp is None or 0 <= time.monotonic_ns() - job_timestamp <= config["max_frame_age_s"] * 1e9:
                            boxes, scores, detector_ms = result
                            detection_image = job_image
                if loss_started is not None and pending_detection is None:
                    if detection_pool is None:
                        detection_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="ball-loss")
                        stack.callback(detection_pool.shutdown, wait=False, cancel_futures=True)
                    if debug is not None:
                        debug.update_parameters()
                    job = detection_pool.submit(detect_frame, detector, image)
                    pending_detection = job, image, received_ns
            else:
                if debug is not None:
                    debug.update_parameters()
                boxes, scores, detector_ms = detect_frame(detector, image)
            positions = [locate(box) for box in boxes]
            balls = [(point["x_m"], point["y_m"]) for point in positions if point is not None]
            pose = tag.pose(image) if tag is not None else None
            wheel_delta = wheel_yaw = estimated_wall_distance = None
            tag_yaw_rejected = False
            if heading is not None:
                wheel_delta, wheel_yaw = heading.advance(counts, None, sampled_at)
                if pose is not None:
                    tag_yaw_rejected = (wheel_yaw is not None and
                                        abs(angle_error(pose[2], wheel_yaw)) > MAX_TAG_YAW_JUMP_RAD)
                    if tag_yaw_rejected:
                        pose = None
                    else:
                        heading.yaw = wheel_yaw = pose[2]
            if wall_odometry is not None:
                estimated_wall_distance = wall_odometry.update(
                    pose, wheel_delta, wheel_yaw, time.monotonic(), retreating=navigator.phase == "wall_retreat",
                )
            loss_elapsed = None
            if follower is not None:
                phase, releases = "follow_ball", 0
                velocity, reason = follower.step(balls)
                if c26_speed is not None:
                    now = time.monotonic()
                    if loss_started is None and last_follow_speed > 0 and reason in BALL_LOSS_REASONS:
                        loss_started, loss_start_speed = now, last_follow_speed
                        follower = BallFollower(config, ground.minimum_candidate_forward_m)
                    if loss_started is not None:
                        loss_elapsed = now - loss_started
                        if loss_elapsed >= stop_s:
                            loss_started = None
                            velocity, reason = STOP, "ball-loss advance complete"
                        elif reason in ("following ball", "ball at standoff"):
                            loss_started = None
                        else:
                            speed = loss_speed(loss_elapsed, loss_start_speed, midpoint_speed, midpoint_s, stop_s)
                            velocity, reason = (speed, 0.0, 0.0), "advancing after ball loss"
                    if reason == "following ball":
                        velocity = fast_follow_velocity(follower.target, follower.stop_forward, c26_speed)
                    elif reason in BALL_LOSS_REASONS:
                        velocity = STOP
            else:
                guarded = None
                if tag_guard is not None and tag_guard.paused_at is not None:
                    paused_at = tag_guard.paused_at
                    now = time.monotonic()
                    guarded = tag_guard.turn(tag if pose is not None else None, now)
                    if guarded is None and navigator.retreat_scan_started_at is not None:
                        # 回正用时不计入当前横移阶段。
                        navigator.retreat_scan_started_at += now - paused_at
                if guarded is not None:
                    velocity, reason = guarded
                else:
                    velocity, reason = navigator.step(
                        pose, balls, wheel_yaw=wheel_yaw, estimated_wall_distance=estimated_wall_distance,
                        scan_lateral_m=wall_odometry.scan_offset_m if wall_odometry is not None else None,
                    )
                    # 完成退离后，即使 Tag 暂时不可见也允许执行限时扫球。
                    if (wall_odometry is not None and pose is None and estimated_wall_distance is None
                            and any(velocity[:2]) and navigator.phase != "wall_retreat_scan"):
                        velocity, reason = STOP, "wall distance unavailable"
                phase, releases = navigator.phase, navigator.deliveries
            wheel_limit = config["max_wheel_rad_s"]
            if args.protocol == "c26" and wall_odometry is not None and phase == "push" and velocity[0] > 0.0:
                # 直推时固定四轮目标转速，停车仍走原有零速路径。
                wheels = (min(PUSH_WHEEL_RAD_S, wheel_limit),) * 4
            elif args.protocol == "c26" and phase == "wall_retreat" and velocity[0] < 0.0:
                wheels = (-min(RETREAT_WHEEL_RAD_S, wheel_limit),) * 4
            else:
                wheels = mecanum.inverse(velocity, wheel_limit)
            last_follow_speed = max(0.0, mecanum.forward(wheels)[0]) if reason == "following ball" else 0.0
            age_ms = frame_age_ms(received_ns, config["max_frame_age_s"])
            if (tag_guard is not None and pose is not None and any(velocity[:2])
                    and tag_guard.start_if_needed(tag, mecanum.forward(wheels), time.monotonic(),
                                                  (age_ms or 0.0) / 1000.0 + 0.35)):
                velocity, reason = STOP, "stopping before tag leaves view"
                wheels = mecanum.inverse(STOP, wheel_limit)
            if chassis is not None:
                reply_counts = chassis.send(wheels)
                if reply_counts is not None:
                    counts = reply_counts
            status = json.dumps(dict(frame=number, vision=vision, detections=len(boxes), balls_m=balls, tag_pose=pose,
                                     phase=phase, reason=reason, velocity=velocity, wheels=wheels,
                                     tag_yaw_rejected=tag_yaw_rejected,
                                     tag_bearing_rad=angle_error(atan2(-pose[1], -pose[0]), pose[2])
                                     if pose is not None else None,
                                     wall_distance_m=pose[0] if pose is not None else estimated_wall_distance,
                                     scan_lateral_m=wall_odometry.scan_offset_m if wall_odometry is not None else None,
                                     wall_distance_source="tag" if pose is not None else (
                                         "encoder" if estimated_wall_distance is not None else None),
                                     loss_elapsed_s=loss_elapsed,
                                     factory_car_preview=c26_command(wheels, config) if chassis is None else None,
                                     c26_command_sent=c26_command(wheels, config) if use_c26 else None,
                                     encoder_abcd=counts, encoder_sample=sampled_at if use_c26 else None,
                                     heading_rad=wheel_yaw, releases=releases, frame_age_ms=age_ms))
            print(status, file=output, flush=True)
            if debug is not None:
                debug.publish(detection_image, boxes, scores, velocity, detector_ms, status)
            if phase == "finished" or number == args.frames:
                break
        if number == 0:
            raise RuntimeError("没有处理到图像")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--images", nargs="+", type=Path)
    source.add_argument("--serial", metavar="CAMERA_ID")
    parser.add_argument("--drive", action="store_true", help="启用实车轮速和编码器反馈")
    parser.add_argument("--ros-debug", action="store_true", help="启用 ROS 2 调试发布，可与实车驱动同时使用")
    parser.add_argument("--protocol", choices=["c26", "collect1"], default="c26",
                        help="默认 C26，collect1 供候选固件联调")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--mission", action="store_true", help="兼容原有命令，默认使用完整任务逻辑")
    mode.add_argument("--follow-ball", action="store_true", help="仅用相机跟随球，到前叉预留距离即停车")
    parser.add_argument("--port", help="串口设备或 ch340（默认 C26: ch340，COLLECT1: /dev/ttyS4）")
    parser.add_argument("--config", type=Path, default=ROOT / "configs/collector.json")
    parser.add_argument("--calibration", type=Path, default=ROOT / "configs/hikrobot_DA6415777.yaml")
    parser.add_argument("--threads", type=int)
    parser.add_argument("--exposure-ms", type=float, help="海康相机手动曝光时间，单位 ms，默认 8")
    parser.add_argument("--gain", type=float, help="海康相机手动增益，默认 8")
    parser.add_argument("--vision", choices=["hsv-diameter", "onnx-ground"], help="覆盖配置中的识球和测距方案")
    parser.add_argument("--frames", type=int)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.drive and args.images:
        parser.error("图片回放不能驱动车轮")
    if args.frames is not None and args.frames < 1:
        parser.error("--frames 须为正整数")
    try:
        config = load_config(args.config, args.drive, args.protocol)
        if args.ros_debug:
            defaults = json.loads((ROOT / "configs/collector_debug.json").read_text())["debug_ros2"]
            config["debug_ros2"] = debug_settings({**defaults, **config.get("debug_ros2", {}), "enable": True})
    except ValueError as error:
        parser.error(str(error))
    if args.exposure_ms is not None:
        if not isfinite(args.exposure_ms) or args.exposure_ms <= 0:
            parser.error("--exposure-ms 须为正数")
        config["camera_exposure_ms"] = args.exposure_ms
    if args.gain is not None:
        if not isfinite(args.gain) or args.gain < 0:
            parser.error("--gain 须为非负数")
        config["camera_gain"] = args.gain
    run(args, config)


def stop_on_signal(_signum, _frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, stop_on_signal)
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (ValueError, OSError, RuntimeError, ImportError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(1)
