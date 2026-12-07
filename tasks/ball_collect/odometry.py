"""本轮坐标系：以首次可靠看到墙标时的车体中心为原点，用四轮编码器维护车位。

墙面坐标来自墙标位姿，定义为：x 由墙指向场内，y 沿墙指向标签右侧，原点在标签中心。
本轮坐标系把同一个平面绕原点旋转 -yaw0，使起步时车头方向为 0，方便调试。
"""
from math import atan2, cos, hypot, remainder, sin, tau

from tasks.ball_collect.navigation import angle_error


class RoundFrame:
    """维护车位、墙距和墙标方位；看到墙标时用位姿直接校正。"""

    def __init__(self):
        self.origin = None          # 锚定时的墙面坐标 (墙距, 沿墙, 航向)
        self.tag = (0.0, 0.0)       # 墙标中心在本轮坐标里的位置
        self.normal = (1.0, 0.0)    # 由墙指向场内的单位法向（本轮坐标）
        self.pose = (0.0, 0.0, 0.0)  # 车体中心 (x, y, yaw)
        self.anchored = False
        self.corrections = 0
        self.odometry_frames = 0

    def reset(self):
        self.origin = None
        self.tag = (0.0, 0.0)
        self.normal = (1.0, 0.0)
        self.pose = (0.0, 0.0, 0.0)
        self.anchored = False

    def anchor(self, sight):
        """把当前这个墙标观测定为本轮坐标系的原点。"""
        x0, y0, yaw0 = sight["wall_distance_m"], sight["along_m"], sight["yaw"]
        self.origin = (x0, y0, yaw0)
        c, s = cos(-yaw0), sin(-yaw0)
        # 原点在车体中心，墙面原点在标签中心，两者相减后再旋转。
        self.tag = (-c * x0 + s * y0, -s * x0 - c * y0)
        self.normal = (c, s)
        self.pose = (0.0, 0.0, 0.0)
        self.anchored = True
        self.corrections = 0
        self.odometry_frames = 0

    def correct(self, sight):
        """用墙标位姿直接给出车位，消除里程计累积误差。"""
        x0, y0, yaw0 = self.origin
        c, s = cos(-yaw0), sin(-yaw0)
        px, py = sight["wall_distance_m"] - x0, sight["along_m"] - y0
        self.pose = (c * px - s * py, s * px + c * py, remainder(sight["yaw"] - yaw0, tau))
        self.corrections += 1

    def integrate(self, delta):
        """按当时的航向把车体位移累加到本轮坐标系。"""
        dx, dy, dyaw = delta
        x, y, yaw = self.pose
        mid = yaw + dyaw / 2
        self.pose = (x + cos(mid) * dx - sin(mid) * dy,
                     y + sin(mid) * dx + cos(mid) * dy,
                     remainder(yaw + dyaw, tau))
        self.odometry_frames += 1

    def step(self, sight, delta=None):
        """先按编码器推进，再用墙标校正。delta 为 (dx, dy, dyaw)。"""
        if not self.anchored:
            if sight is None:
                return
            self.anchor(sight)
            return
        if delta is not None:
            self.integrate(delta)
        if sight is not None:
            self.correct(sight)

    def wall_distance_at(self, point):
        """点到墙面的垂直距离，向量由墙指向场内。"""
        (nx, ny), (tx, ty) = self.normal, self.tag
        return nx * (point[0] - tx) + ny * (point[1] - ty)

    @property
    def wall_distance_m(self):
        return self.wall_distance_at(self.pose[:2])

    def to_round(self, ball):
        """车体坐标 (前, 左) 换到本轮坐标。"""
        x, y, yaw = self.pose
        forward, left = ball
        return (x + cos(yaw) * forward - sin(yaw) * left,
                y + sin(yaw) * forward + cos(yaw) * left)

    def distance_to_tag(self):
        x, y, _ = self.pose
        return hypot(self.tag[0] - x, self.tag[1] - y)

    def tag_bearing_error(self):
        """车头方向到墙标方向的角差，正为向左。"""
        x, y, yaw = self.pose
        return angle_error(atan2(self.tag[1] - y, self.tag[0] - x), yaw)
