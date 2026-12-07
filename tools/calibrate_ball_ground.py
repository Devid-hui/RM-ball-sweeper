"""用已知位置的球核对地面定位，给出外参调整方向。

先把球摆在量好的位置，再运行本脚本。脚本抓若干帧，输出观测值与卷尺值的偏差。
不带 --distance 时只打印检测结果，用于确认球能被看到。
"""
import argparse
import json
from pathlib import Path

from ball_camera import HikCamera

from tasks.ball_detect.ground_position import GroundProjector
from tasks.ball_detect.hsv import HsvBallDetector


def measure(camera, detector, ground, frames):
    samples = []
    for _ in range(frames):
        frame = camera.read()
        if frame is None:
            continue
        boxes, _ = detector.detect(frame[0])
        for box in boxes:
            point = ground.position_from_diameter(box)
            if point is not None:
                samples.append((point["x_m"], point["y_m"]))
    return samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", default="DA6415777")
    parser.add_argument("--config", type=Path, default=Path("configs/collector.json"))
    parser.add_argument("--calibration", type=Path,
                        default=Path("configs/hikrobot_DA6415777.yaml"))
    parser.add_argument("--distance", type=float, default=None,
                        help="球到车体中心的实际前向距离，米；省略时只打印检测结果")
    parser.add_argument("--lateral", type=float, default=0.0,
                        help="球在车体左侧的实际距离，米")
    parser.add_argument("--exposure-ms", type=float, default=30.0)
    parser.add_argument("--gain", type=float, default=16.0)
    parser.add_argument("--frames", type=int, default=15)
    parser.add_argument("--tolerance", type=float, default=0.02,
                        help="允许的前向偏差，米")
    args = parser.parse_args()

    config = json.loads(args.config.read_text())
    detector = HsvBallDetector(config)
    ground = GroundProjector(args.calibration)
    camera = HikCamera(args.serial, exposure_ms=args.exposure_ms, gain=args.gain)

    samples = measure(camera, detector, ground, args.frames)
    if not samples:
        print("没有检测到球。按顺序检查：曝光是否够亮、球是否在画面内、hsv_lower/hsv_upper 是否匹配")
        return 1

    forward = sum(point[0] for point in samples) / len(samples)
    lateral = sum(point[1] for point in samples) / len(samples)
    spread = max(point[0] for point in samples) - min(point[0] for point in samples)
    print(f"观测 {len(samples)} 次：前向 {forward:.3f} m，左向 {lateral:.3f} m，前向抖动 {spread:.3f} m")

    if args.distance is None:
        print("未给 --distance，仅打印观测值。加 --distance 0.50 可核对偏差。")
        return 0

    print(f"卷尺读数：前向 {args.distance:.3f} m，左向 {args.lateral:.3f} m")
    forward_error = forward - args.distance
    lateral_error = lateral - args.lateral
    print(f"偏差：前向 {forward_error:+.3f} m，左向 {lateral_error:+.3f} m")

    if abs(forward_error) <= args.tolerance:
        print("前向合格。")
    else:
        hint = "增大" if forward_error > 0 else "减小"
        print(f"前向超出 ±{args.tolerance:.3f} m：{hint} camera_to_chassis 的 pitch_down_deg")
    if abs(lateral_error) <= args.tolerance:
        print("左向合格。")
    else:
        hint = "减小" if lateral_error > 0 else "增大"
        print(f"左向超出 ±{args.tolerance:.3f} m：{hint} camera_to_chassis 的 y_m 或 yaw_deg")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
