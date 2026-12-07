"""用墙标和麦轮编码器估计墙距及相对开机中线的横向位移。"""
from math import cos, hypot, sin


class WallOdometry:
    def __init__(self, config):
        self.max_age_s = config["wall_odometry_max_age_s"]
        self.max_travel_m = config["wall_odometry_max_travel_m"]
        self.retreat_max_age_s = self.max_age_s + 2 * config["wall_retreat_m"] / config["wall_retreat_speed_m_s"]
        self.distance_m = None
        self.last_tag_at = None
        self.travel_m = 0.0
        self.scan_center_y = None
        self.scan_offset_m = None

    def update(self, tag_pose, wheel_delta, yaw, now, *, retreating=False):
        """返回可用的估计墙距。实际墙标位姿仍由调用方单独使用。"""
        if self.scan_offset_m is not None and wheel_delta is not None and yaw is not None:
            forward, left, turn = wheel_delta
            middle_yaw = yaw - turn / 2
            self.scan_offset_m += sin(middle_yaw) * forward + cos(middle_yaw) * left
        if tag_pose is not None:
            if self.scan_center_y is None:
                self.scan_center_y = tag_pose[1]
                self.scan_offset_m = 0.0
            else:
                observed = tag_pose[1] - self.scan_center_y
                if wheel_delta is None:
                    self.scan_offset_m = observed
                else:
                    # 限制单帧回调量，避免墙标解算跳动使扫球提前掉头。
                    correction = (observed - self.scan_offset_m) * 0.20
                    self.scan_offset_m += max(-0.02, min(0.02, correction))
            self.distance_m = tag_pose[0]
            self.last_tag_at = now
            self.travel_m = 0.0
            return None
        if self.last_tag_at is None or wheel_delta is None or yaw is None:
            return None

        forward, left, turn = wheel_delta
        # 麦轮位移在车体系中。用区间中间的航向投影到墙面坐标的 X 轴。
        middle_yaw = yaw - turn / 2
        self.distance_m += cos(middle_yaw) * forward - sin(middle_yaw) * left
        self.travel_m += hypot(forward, left)
        age = now - self.last_tag_at
        if retreating:
            return self.distance_m if age <= self.retreat_max_age_s else None
        if age > self.max_age_s or self.travel_m > self.max_travel_m:
            return None
        return self.distance_m
