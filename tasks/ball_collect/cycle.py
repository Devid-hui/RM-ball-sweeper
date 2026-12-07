"""五轮采球循环：摆头找墙标、择优追球、墙前减速推送、到线停留与倒车。

车位由 RoundFrame 提供：首次可靠看到墙标时以车体中心为原点，之后用四轮编码器
推进，重新看到墙标时直接校正。速度与位移都使用车体坐标，前进、左移、逆时针为正。
"""
from math import atan2, cos, hypot, pi, sin
from time import monotonic

from tasks.ball_collect.navigation import (
    MATCH_DISTANCE_M, POSITION_TOLERANCE_M, STOP, TURN_TOLERANCE_RAD,
    angle_error, drive_to, turn_rate,
)
from tasks.ball_detect.ground_position import BALL_RADIUS_M


CYCLE_DEFAULTS = {
    "cycle_fork_tip_forward_m": 0.15,
    "cycle_fork_tip_wall_distance_m": 0.10,
    "cycle_tag_return_distance_m": 0.40,
    "cycle_dwell_s": 1.0,
    "cycle_retreat_wall_gain_m": 1.00,
    "cycle_retreat_speed_m_s": 0.20,
    "cycle_head_sweep_rate_rad_s": 0.35,
    "cycle_head_sweep_period_s": 3.0,
    "cycle_blind_search_timeout_s": 4.0,
    "cycle_blind_search_min_wall_m": 0.60,
    "cycle_blind_search_amplitude_m": 0.10,
    "cycle_ball_band_m": 0.10,
    "cycle_neighbor_radius_m": 0.15,
    "cycle_tag_margin_px": 60,
    "cycle_tag_edge_frames": 2.0,
    "cycle_wall_search_speed_m_s": 0.10,
    "cycle_yaw_hold_rate_rad_s": 0.25,
    "cycle_yaw_realign_rad": 0.15,
    "cycle_wall_advance_speed_m_s": 0.03,
    "cycle_slow_distance_m": 0.50,
}
ALIGN_TOLERANCE_RAD = 0.10
APPROACH_MISSES_BEFORE_RETRY = 3


class CycleNavigator:
    """按墙标坐标系完成多轮"找球-推送-到线-倒车"的循环。"""

    def __init__(self, config, minimum_candidate_forward_m=0.0, *, search_speed_m_s=None,
                 collect_speed_m_s=None):
        option = lambda key: config.get(key, CYCLE_DEFAULTS[key])
        self.config = config
        self.tip_forward = option("cycle_fork_tip_forward_m")
        self.tip_stop_wall = option("cycle_fork_tip_wall_distance_m")
        self.tag_return_wall = option("cycle_tag_return_distance_m")
        self.dwell_s = option("cycle_dwell_s")
        self.retreat_gain = option("cycle_retreat_wall_gain_m")
        self.round_limit = config.get("cycle_rounds", 5)
        self.retreat_speed = option("cycle_retreat_speed_m_s")
        self.sweep_rate = option("cycle_head_sweep_rate_rad_s")
        self.sweep_period = option("cycle_head_sweep_period_s")
        self.blind_timeout = option("cycle_blind_search_timeout_s")
        self.blind_min_wall = option("cycle_blind_search_min_wall_m")
        self.blind_amplitude = option("cycle_blind_search_amplitude_m")
        self.ball_band = option("cycle_ball_band_m")
        self.neighbor_radius = option("cycle_neighbor_radius_m")
        self.tag_margin_px = option("cycle_tag_margin_px")
        self.edge_frames_limit = option("cycle_tag_edge_frames")
        self.wall_search_speed = option("cycle_wall_search_speed_m_s")

        self.search_speed = config["search_speed_m_s"] if search_speed_m_s is None else search_speed_m_s
        self.approach_speed = config["approach_speed_m_s"]
        self.collect_speed = config["push_speed_m_s"] if collect_speed_m_s is None else collect_speed_m_s
        self.fork = config["fork_forward_m"]
        self.half_width = config["fork_width_m"] / 2
        self.half_mouth = self.half_width - BALL_RADIUS_M
        self.entry_gap = config["push_entry_gap_m"]
        self.minimum_forward = max(self.fork, minimum_candidate_forward_m)
        self.drop_wall = self.tip_stop_wall + BALL_RADIUS_M

        self.phase = "find_tag"
        self.rounds = 0
        self.target = None          # 锁定球的墙面坐标
        self.visual_target = None   # 锁定球的车体坐标（前、左）
        self.heading = None         # 进入推送时的航向
        self.approach_misses = 0
        self.dwell_started = None
        self.retreat_start_wall = None
        self.find_started = None
        self.blind_started = None
        self.sweep_started = None
        self.sweep_sign = 1
        self.wall_sign = 1
        self.last_bearing = None        # 墙标相对车头的方位（最近一次观测）
        self.last_wall_distance = None  # 最近一次已知的垂直墙距

    # ---- 球选择：先按距离，同一近距区间内优先附近球更多的候选 ----
    def choose_candidate(self, pairs):
        nearest = min(hypot(*ball) for _, ball in pairs)
        band = [pair for pair in pairs if hypot(*pair[1]) <= nearest + self.ball_band]
        return max(band, key=lambda pair: (self.neighbor_count(pair[1], band), -hypot(*pair[1])))

    def neighbor_count(self, ball, pairs):
        return sum(
            1 for _, other in pairs
            if other is not ball
            and hypot(other[0] - ball[0], other[1] - ball[1]) <= self.neighbor_radius
        )

    def field_candidates(self, frame, balls):
        pairs = []
        for ball in balls:
            if ball[0] < self.minimum_forward:
                continue
            point = frame.to_round(ball)
            if frame.wall_distance_at(point) <= self.drop_wall:
                continue  # 已经在墙边，不再重复追
            pairs.append((point, ball))
        return pairs

    def match_target(self, pairs):
        if self.target is None or not pairs:
            return None
        nearest = min(pairs, key=lambda pair: hypot(pair[0][0] - self.target[0],
                                                    pair[0][1] - self.target[1]))
        return nearest if hypot(nearest[0][0] - self.target[0],
                                nearest[0][1] - self.target[1]) <= MATCH_DISTANCE_M else None

    # ---- 墙距 ----
    def fork_tip_wall_distances(self, frame):
        """按当前朝向算两侧叉尖的垂直墙距，停车判据取较小值。"""
        x, y, yaw = frame.pose
        distances = []
        for side in (1, -1):
            offset = side * self.half_width
            point = (x + cos(yaw) * self.tip_forward - sin(yaw) * offset,
                     y + sin(yaw) * self.tip_forward + cos(yaw) * offset)
            distances.append(frame.wall_distance_at(point))
        return distances

    # ---- 找墙标 ----
    def sweep(self, now):
        if self.find_started is None:
            self.find_started = now
        if self.last_bearing is not None and abs(self.last_bearing) > TURN_TOLERANCE_RAD:
            return (0.0, 0.0, turn_rate(self.last_bearing))
        if self.sweep_started is None or now - self.sweep_started >= self.sweep_period:
            if self.sweep_started is not None:
                self.sweep_sign = -self.sweep_sign
            self.sweep_started = now
        return (0.0, 0.0, self.sweep_sign * self.sweep_rate)

    def blind_search(self, now):
        if self.blind_started is None:
            self.blind_started = now
        elapsed = (now - self.blind_started) % self.sweep_period
        lateral = (self.blind_amplitude * 2 * pi / self.sweep_period) * cos(
            2 * pi * elapsed / self.sweep_period)
        return self.search_speed, lateral, 0.0

    def find_tag(self, frame, sight, now):
        if sight is not None:
            frame.reset()
            frame.anchor(sight)
            self.phase = "search"
            self.target = self.visual_target = None
            self.find_started = self.blind_started = None
            self.sweep_started = None
            return STOP, "round frame anchored"
        velocity = self.sweep(now)
        enough_wall = self.last_wall_distance is None or self.last_wall_distance >= self.blind_min_wall
        if self.find_started is not None and now - self.find_started >= self.blind_timeout and enough_wall:
            return self.blind_search(now), "searching forward without wall tag"
        if self.last_bearing is not None and abs(self.last_bearing) > TURN_TOLERANCE_RAD:
            return velocity, "turning toward wall tag"
        return velocity, "sweeping for wall tag"

    # ---- 找球与追球 ----
    def lateral_sweep(self, now):
        if self.sweep_started is None:
            self.sweep_started = now
        elapsed = now - self.sweep_started
        return (self.blind_amplitude * 2 * pi / self.sweep_period) * cos(
            2 * pi * elapsed / self.sweep_period)

    def search_forward(self, frame, sight, now):
        self.phase = "search"
        if frame.wall_distance_m <= self.tag_return_wall:
            return self.along_wall(frame, now)
        # 接近回找距离时按剩余行程降速，避免高速冲到墙前才急停。
        gap = frame.wall_distance_m - self.tag_return_wall
        slow = self.config.get("cycle_slow_distance_m", 0.50)
        speed = min(self.search_speed, max(self.wall_search_speed, gap / slow * self.search_speed))
        return (speed, self.lateral_sweep(now),
                self.yaw_damping(frame)), "search ball"

    def yaw_damping(self, frame):
        """搜索时把车头拉回墙法线，抑制横移打滑累积的偏转。"""
        yaw = frame.pose[2]
        rate = self.config.get("cycle_yaw_hold_rate_rad_s", 0.25)
        return max(-rate, min(rate, -yaw * 1.5))

    def along_wall(self, frame, now):
        """靠墙且无有效球时，保持墙距沿墙左右搜索。"""
        yaw = frame.pose[2]
        limit = self.config.get("cycle_yaw_realign_rad", 0.15)
        if abs(yaw) > limit:
            # 先停横移，把车头转回墙法线；转正后再沿墙走，避免平移和转向互相干扰。
            rate = self.config["cycle_yaw_hold_rate_rad_s"]
            return (0.0, 0.0, max(-rate, min(rate, -yaw * 1.5))), "realign to wall"
        if self.sweep_started is None or now - self.sweep_started >= self.sweep_period:
            if self.sweep_started is not None:
                self.wall_sign = -self.wall_sign
            self.sweep_started = now
        # 边横移边以极低速推进，否则球停在正前方时永远扫不到。
        stop_line = (self.config["cycle_fork_tip_wall_distance_m"]
                     + self.config["cycle_fork_tip_forward_m"] + 0.02)
        advance = (self.config.get("cycle_wall_advance_speed_m_s", 0.03)
                   if frame.wall_distance_m > stop_line else 0.0)
        return (advance,
                self.wall_sign * self.wall_search_speed,
                0.0), "search along wall"

    def push_heading(self, frame):
        """推送方向：从球指向墙标。"""
        return atan2(frame.tag[1] - self.target[1], frame.tag[0] - self.target[0])

    def staging_point(self, pose, heading):
        dx, dy = pose[0] - self.target[0], pose[1] - self.target[1]
        ux, uy = cos(heading), sin(heading)
        ahead, side = dx * ux + dy * uy, -dx * uy + dy * ux
        behind, offset = self.fork + 0.9 * self.entry_gap, 0.0
        clearance = self.config["track_m"] / 2 + self.half_mouth + 0.06
        if ahead > -behind / 2:
            offset = clearance if side >= 0 else -clearance
            behind = behind + 0.12 if abs(side) >= clearance - POSITION_TOLERANCE_M else -ahead
        return (self.target[0] - behind * ux - offset * uy,
                self.target[1] - behind * uy + offset * ux)

    def approach(self, frame, sight, now):
        self.phase = "approach"
        pose = frame.pose
        forward, lateral = self.visual_target
        heading = self.push_heading(frame)
        if (sight is not None and forward <= self.fork + self.entry_gap
                and abs(lateral) <= self.half_mouth
                and abs(angle_error(heading, pose[2])) <= ALIGN_TOLERANCE_RAD):
            self.heading, self.phase = heading, "push"
            return STOP, "fork aligned"
        if sight is None and frame.wall_distance_m <= self.tag_return_wall:
            # 墙前丢标：先减速停住，按里程计预测的方向找回墙标再推送。
            if self.last_bearing is not None and abs(self.last_bearing) > TURN_TOLERANCE_RAD:
                return (0.0, 0.0, turn_rate(self.last_bearing)), "slowing to recover wall tag"
            return STOP, "waiting for wall tag before push"
        near_wall = frame.wall_distance_m <= self.tag_return_wall
        speed = self.collect_speed if (near_wall or sight is None) else self.approach_speed
        return drive_to(pose, self.staging_point(pose, heading), heading, speed), "approach ball"

    def on_miss(self, frame, sight, now):
        self.approach_misses += 1
        if self.approach_misses >= APPROACH_MISSES_BEFORE_RETRY:
            self.approach_misses = 0
            self.target = self.visual_target = None
            self.phase = "find_tag" if sight is None else "search"
            return STOP, "target lost, resuming search"
        if sight is None and self.last_bearing is not None and abs(self.last_bearing) > TURN_TOLERANCE_RAD:
            return (0.0, 0.0, turn_rate(self.last_bearing)), "turning back to wall tag"
        return STOP, "target lost during approach"

    def track(self, frame, sight, balls, now):
        pairs = self.field_candidates(frame, balls)
        match = self.match_target(pairs)
        if match is not None:
            self.approach_misses = 0
            self.target, self.visual_target = match
            return self.approach(frame, sight, now)
        if self.target is not None:
            return self.on_miss(frame, sight, now)
        if pairs:
            point, ball = self.choose_candidate(pairs)
            self.target, self.visual_target = point, ball
            self.phase = "search"
            return STOP, "confirming target"
        return self.search_forward(frame, sight, now)

    # ---- 推送与到线 ----
    def enter_dwell(self, now):
        self.rounds += 1
        self.phase = "dwell"
        self.dwell_started = now
        self.target = self.visual_target = None
        return STOP, "stop line reached"

    def push(self, frame, sight, now):
        if min(self.fork_tip_wall_distances(frame)) <= self.tip_stop_wall:
            return self.enter_dwell(now)
        if sight is None:
            self.phase = "approach"
            if self.last_bearing is not None and abs(self.last_bearing) > TURN_TOLERANCE_RAD:
                return (0.0, 0.0, turn_rate(self.last_bearing)), "push paused, turning to wall tag"
            return STOP, "push paused without wall tag"
        error = angle_error(self.heading, frame.pose[2])
        if abs(error) > 0.12:
            return (0.0, 0.0, turn_rate(error)), "align before push"
        offset = self.tip_forward + self.tip_stop_wall
        target = (frame.tag[0] + frame.normal[0] * offset, frame.tag[1] + frame.normal[1] * offset)
        return drive_to(frame.pose, target, self.heading, self.collect_speed), "push ball to wall tag"

    def hold(self, frame, now):
        if self.dwell_started is None:
            self.dwell_started = now
        if now - self.dwell_started < self.dwell_s:
            return STOP, "holding at stop line"
        self.dwell_started = None
        if self.rounds >= self.round_limit:
            self.phase = "finished"
            return STOP, "final round complete"
        # 以本轮停车位置为基准倒车，按垂直墙距判断是否退够。
        self.retreat_start_wall = frame.wall_distance_m
        self.phase = "retreat"
        return STOP, "starting retreat"

    # ---- 倒车 ----
    def retreat(self, frame, sight, now):
        if sight is None:
            if self.last_bearing is not None and abs(self.last_bearing) > TURN_TOLERANCE_RAD:
                return (0.0, 0.0, turn_rate(self.last_bearing)), "retreat paused, turning to wall tag"
            return STOP, "retreat paused without wall tag"
        target = self.retreat_start_wall + self.retreat_gain
        if frame.wall_distance_m >= target:
            self.retreat_start_wall = None
            self.phase = "find_tag"
            self.sweep_started = None
            return STOP, "retreat complete"
        yaw = frame.pose[2]
        normal = frame.normal
        # 沿墙面法向远离墙体：车头朝墙时该方向的前向分量为负，即为倒车。
        forward = normal[0] * cos(yaw) + normal[1] * sin(yaw)
        left = -normal[0] * sin(yaw) + normal[1] * cos(yaw)
        speed = min(self.retreat_speed, max(0.03, target - frame.wall_distance_m))
        return (forward * speed, left * speed, 0.0), "retreat from wall"

    # ---- 出画风险 ----
    def mitigate_edges(self, velocity, sight):
        """墙标接近画面边缘或按角点速度预测很快出画时，减小横移并小幅转回。"""
        if sight is None:
            return velocity
        edge_frames = sight.get("edge_frames")
        predicted = edge_frames is not None and edge_frames <= self.edge_frames_limit
        if sight["margin_px"] >= self.tag_margin_px and not predicted:
            return velocity
        width = sight["width_px"]
        offset = (width / 2 - sight["center_px"][0]) / width
        turn = max(-0.15, min(0.15, velocity[2] + 0.30 * offset))
        return (velocity[0], velocity[1] * 0.5, turn)

    def step(self, frame, balls, sight=None, now=None):
        now = monotonic() if now is None else now
        if sight is not None:
            self.last_bearing = angle_error(
                atan2(-sight["along_m"], -sight["wall_distance_m"]), sight["yaw"])
            self.last_wall_distance = sight["wall_distance_m"]
        if self.phase == "finished":
            return STOP, "finished"
        if self.phase == "dwell":
            return self.hold(frame, now)
        if self.phase == "retreat":
            return self.retreat(frame, sight, now)
        if self.phase == "find_tag" or not frame.anchored:
            return self.find_tag(frame, sight, now)
        self.last_wall_distance = frame.wall_distance_m
        if self.phase == "push":
            return self.push(frame, sight, now)
        velocity, reason = self.track(frame, sight, balls, now)
        return self.mitigate_edges(velocity, sight), reason
