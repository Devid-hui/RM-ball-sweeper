"""根据墙标与球的位置计算车体速度，管理直推停车和巡线采球流程。"""
from math import atan2, cos, dist, hypot, pi, sin
from time import monotonic

from tasks.ball_detect.ground_position import BALL_RADIUS_M


STOP = (0.0, 0.0, 0.0)
MATCH_DISTANCE_M = 0.10
POSITION_TOLERANCE_M = 0.035
TURN_TOLERANCE_RAD = 0.05
TAG_STOP_TOLERANCE_M = 0.005


def angle_error(target, current):
    return (target - current + pi) % (2 * pi) - pi


def turn_rate(error):
    return max(-0.40, min(0.40, error))


def drive_to(pose, point, heading, speed, *, response_s=1.0):
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    turn = turn_rate(angle_error(heading, yaw))
    scale = min(1.0 / response_s, speed / max(hypot(dx, dy), 1e-6))
    return (scale * (cos(yaw) * dx + sin(yaw) * dy),
            scale * (-sin(yaw) * dx + cos(yaw) * dy), turn)


def fast_follow_velocity(ball, stop_forward, speed):
    forward, left = ball
    gap = forward - stop_forward
    if gap <= 0.01:
        return STOP
    # At high speed, slow down before reaching the fork's standoff.
    magnitude = min(speed, gap / 0.30)
    scale = magnitude / hypot(gap, left)
    return scale * gap, scale * left, 0.0


def field_point(pose, ball):
    x, y, yaw = pose
    forward, left = ball
    return (x + cos(yaw) * forward - sin(yaw) * left,
            y + sin(yaw) * forward + cos(yaw) * left)


def inside_zone(point, zone, margin=0.0):
    x, y = point
    xmin, ymin, xmax, ymax = zone
    return xmin + margin <= x <= xmax - margin and ymin + margin <= y <= ymax - margin


class BallFollower:
    """单帧发现球后跟随，短暂漏检时最多继续向前一秒。"""

    def __init__(self, config, minimum_candidate_forward_m):
        self.stop_forward = config["fork_forward_m"] + config["visual_standoff_m"]
        self.minimum_forward = max(config["fork_forward_m"], minimum_candidate_forward_m)
        self.speed = config["visual_approach_speed_m_s"]
        self.target = None
        self.last_seen = None
        self.forward_speed = 0.0

    def step(self, balls):
        now = monotonic()
        candidates = [ball for ball in balls if ball[0] >= self.minimum_forward]
        if self.target is not None:
            nearest = min(balls, key=lambda ball: dist(ball, self.target), default=None)
            if nearest is not None and dist(nearest, self.target) <= MATCH_DISTANCE_M:
                candidates = [nearest]
        if not candidates:
            if self.last_seen is not None and now - self.last_seen < 1.0 and self.forward_speed > 0:
                return (self.forward_speed, 0.0, 0.0), "ball lost, continuing forward"
            self.target = None
            self.last_seen = None
            self.forward_speed = 0.0
            return STOP, "no visible ball"

        self.target = min(candidates, key=lambda ball: hypot(*ball))
        self.last_seen = now
        forward, left = self.target
        gap = forward - self.stop_forward
        if gap <= 0.01:
            self.forward_speed = 0.0
            return STOP, "ball at standoff"
        velocity = drive_to(STOP, (gap, left), 0, self.speed)
        self.forward_speed = velocity[0]
        return velocity, "following ball"


class Navigator:
    def __init__(self, config, minimum_candidate_forward_m=0.0, *, search_speed_m_s=None,
                 collect_speed_m_s=None, slow_distance_m=None, ball_first=False):
        self.config = config
        self.search_speed_m_s = config["search_speed_m_s"] if search_speed_m_s is None else search_speed_m_s
        self.no_tag_search_speed_m_s = config.get("no_tag_search_speed_m_s", self.search_speed_m_s)
        self.no_tag_sweep_amplitude = config.get("no_tag_sweep_amplitude_m", 0.10)
        self.no_tag_sweep_period = config.get("no_tag_sweep_period_s", 6.0)
        self.no_tag_sweep_started = None
        self.collect_speed_m_s = config["push_speed_m_s"] if collect_speed_m_s is None else collect_speed_m_s
        self.slow_distance_m = slow_distance_m
        self.ball_first = ball_first
        self.phase = "lane_start"
        self.lane = 0
        self.deliveries = 0
        self.resume_point = None
        self.target = None
        self.visual_target = None  # 上一次观测到的球心，车体坐标（前、左）。
        self.approach_misses = 0
        self.tag_match_distance = config.get("tag_match_distance_m", MATCH_DISTANCE_M)
        self.tag_loss_frames = config.get("tag_loss_frames", 3)
        self.tag_clearance = config.get("tag_stop_clearance_m")
        xmin, ymin, xmax, ymax = config["drop_zone"]
        self.drop = ((xmin + xmax) / 2, (ymin + ymax) / 2)
        self.fork = config["fork_forward_m"]
        self.minimum_forward = max(self.fork, minimum_candidate_forward_m)
        self.half_mouth = config["fork_width_m"] / 2 - BALL_RADIUS_M
        self.heading = pi
        self.release = None
        self.staging = False
        self.turn_heading = None
        self.turn_deadline = None
        self.tag_wave_retreat_m = config.get("tag_wave_retreat_m", 1.0)
        self.tag_wave_retreat_speed_m_s = config.get("tag_wave_retreat_speed_m_s",
                                                     self.collect_speed_m_s)
        self.lanes_swept = 0

    def lane_endpoints(self):
        far_x, y = self.config["lane_starts"][self.lane]
        near = (self.config["lane_end_x_m"], y)
        far = (far_x, y)
        return (far, near) if self.lane % 2 == 0 else (near, far)

    def sweep_without_tag(self):
        now = monotonic()
        if self.no_tag_sweep_started is None:
            self.no_tag_sweep_started = now
        elapsed = (now - self.no_tag_sweep_started) % self.no_tag_sweep_period
        phase = 2 * pi * (elapsed / self.no_tag_sweep_period)
        # Differentiate the sinusoidal lateral displacement to set sideways speed.
        lateral_speed = (self.no_tag_sweep_amplitude * 2 * pi / self.no_tag_sweep_period) * cos(phase)
        return self.no_tag_search_speed_m_s, lateral_speed, 0.0

    def approach_by_camera(self, balls):
        """无墙标时按车体系接近可见球。"""
        if self.phase in ("visual_approach", "wait_for_tag"):
            self.target = None  # 墙标中断，两次场地坐标确认需重新开始。
        if self.visual_target is None:
            balls = [ball for ball in balls if ball[0] >= self.minimum_forward]
        if not balls:
            if self.phase in ("lane_start", "search"):
                return self.sweep_without_tag(), "searching forward without wall tag"
            if self.phase in ("visual_approach", "wait_for_tag"):
                return self.sweep_without_tag(), "advancing after ball loss without wall tag"
            return STOP, "no visible ball"

        self.no_tag_sweep_started = None
        reference = self.visual_target or (0.0, 0.0)
        ball = min(balls, key=lambda point: dist(point, reference))
        if self.visual_target is not None and dist(ball, reference) > MATCH_DISTANCE_M:
            if self.phase not in ("wait_for_tag", "approach"):
                self.visual_target = self.target = None
            return STOP, "visual target lost"
        self.visual_target = ball

        self.target = None
        gap = ball[0] - self.fork - self.config["visual_standoff_m"]
        if self.phase == "wait_for_tag" or gap <= 0.01:
            self.phase = "wait_for_tag"
            return STOP, "waiting for wall tag"
        self.phase = "visual_approach"
        velocity = drive_to((0, 0, 0), (gap, ball[1]), 0, self.config["visual_approach_speed_m_s"])
        return velocity, "approach by camera"

    def reacquire_with_tag(self, pose, balls):
        """墙标恢复后，将正在视觉跟随的球交接到场地坐标系。"""
        if self.visual_target is None:
            self.phase = "lane_start"
            return self.patrol_with_tag(pose, balls)
        if self.target is None:
            # 第一次交接只有车体系观测。原球已不可见时，旧距离无法排除叉前盲区。
            ball = min(balls, key=lambda b: dist(b, self.visual_target), default=None)
            if ball is None or dist(ball, self.visual_target) > MATCH_DISTANCE_M:
                return STOP, "waiting for visual target with wall tag"
            point = field_point(pose, ball)
        else:
            points = {field_point(pose, ball): ball for ball in balls}
            point = self.match_target(points)
            if point is None:
                return self.on_approach_miss(pose)
            ball = points[point]
        self.visual_target = ball
        confirmed = self.target is not None and self.approach_misses == 0
        self.approach_misses = 0
        if ball[0] < self.fork:
            self.target = None
            return STOP, "ball inside fork"
        if self.ball_at_destination(point):
            self.target = self.visual_target = None
            self.phase = "lane_start"
            return STOP, "ball already in drop zone"
        self.target = point
        if not confirmed:
            return STOP, "confirming target with wall tag"
        self.phase, self.staging = "approach", True
        return STOP, "target confirmed"

    def patrol_with_tag(self, pose, balls):
        """有墙标时驶向起点或沿当前路段巡线，途中发现候选球就停车确认。"""
        start, end = self.lane_endpoints()
        if self.phase == "search":
            low, high = sorted((start[0], end[0]))
            self.resume_point = (max(low, min(high, pose[0])), start[1])
        selection = self.select_ball(pose, balls)
        if selection is not None:
            return selection
        if self.phase == "lane_start":
            return self.return_to_lane(pose)
        if dist(pose[:2], end) > POSITION_TOLERANCE_M:
            return drive_to(pose, end, pi, self.search_speed_m_s), "search lane"
        self.lane += 1
        self.resume_point = None
        self.phase = "finished" if self.lane == len(self.config["lane_starts"]) else "lane_start"
        return STOP, "lane searched"

    def return_to_lane(self, pose):
        """保持车头朝墙，回到中断点或本段起点。"""
        point = self.resume_point or self.lane_endpoints()[0]
        if dist(pose[:2], point) <= POSITION_TOLERANCE_M and abs(angle_error(pi, pose[2])) <= 0.12:
            self.phase = "search"
            return STOP, "lane start reached"
        return drive_to(pose, point, pi, self.config["search_speed_m_s"]), "return to lane"

    def field_candidates(self, pose, balls, minimum_forward):
        candidates = {}
        for ball in balls:
            point = field_point(pose, ball)
            if ball[0] >= minimum_forward and not self.ball_at_destination(point):
                candidates[point] = ball
        return candidates

    def ball_at_destination(self, point):
        """直推时跳过停车线靠墙一侧的球；巡线模式沿用投放区。"""
        if self.tag_clearance is not None:
            return point[0] <= self.tag_clearance
        return inside_zone(point, self.config["drop_zone"])

    def select_ball(self, pose, balls):
        """连续两帧匹配同一个场地球位，交给对准阶段。"""
        candidates = self.field_candidates(pose, balls, self.minimum_forward)
        match = self.match_target(candidates)
        if match is not None:
            self.target, self.visual_target = match, candidates[match]
            self.phase, self.staging = "approach", True
            return STOP, "target confirmed"
        if candidates:
            distances = {point: dist(point, pose[:2]) for point in candidates}
            nearest = min(distances, key=distances.get)
            if self.ball_first:
                tie_limit = distances[nearest] + self.config["c26_mission_ball_tie_m"]
                radius = self.config["c26_mission_cluster_radius_m"]
                near = [point for point in candidates if distances[point] <= tie_limit]
                nearest = min(near, key=lambda point: (
                    -sum(dist(point, other) <= radius for other in candidates), distances[point],
                ))
            self.target = nearest
            self.visual_target = candidates[self.target]
            return STOP, "confirming target"
        self.target = self.visual_target = None
        return None

    def match_target(self, candidates):
        if self.target is None or not candidates:
            return None
        nearest = min(candidates, key=lambda point: dist(point, self.target))
        return nearest if dist(nearest, self.target) <= self.tag_match_distance else None

    def approach(self, pose, balls):
        candidates = self.field_candidates(pose, balls, self.fork)
        match = self.match_target(candidates)
        if match is None:
            return self.on_approach_miss(pose)
        self.approach_misses = 0
        self.target, self.visual_target = match, candidates[match]
        heading = atan2(self.drop[1] - match[1], self.drop[0] - match[0])
        forward, lateral = self.visual_target
        entry_gap = self.config["push_entry_gap_m"]
        if (forward <= self.fork + entry_gap and abs(lateral) <= self.half_mouth
                and abs(angle_error(heading, pose[2])) <= 0.10):
            self.heading, self.phase = heading, "push"
            return STOP, "fork aligned"
        dx, dy = pose[0] - match[0], pose[1] - match[1]
        ux, uy = cos(heading), sin(heading)
        ahead, side = dx * ux + dy * uy, -dx * uy + dy * ux
        # 在进入推送的距离略内侧瞄准，避免逼到镜头下方才要求对准。
        behind, offset = self.fork + 0.9 * entry_gap, 0.0
        # 车身与球并排或越过球时，先侧移让出导杆，再到球后方。
        if self.staging and ahead > -behind / 2:
            clearance = self.config["track_m"] / 2 + self.half_mouth + 0.06
            offset = clearance if side >= 0 else -clearance
            behind = behind + 0.12 if abs(side) >= clearance - POSITION_TOLERANCE_M else -ahead
        else:
            self.staging = False
        point = (match[0] - behind * ux - offset * uy, match[1] - behind * uy + offset * ux)
        return drive_to(pose, point, heading, self.approach_speed()), "approach ball"

    def approach_speed(self):
        speed = self.config["approach_speed_m_s"]
        if self.slow_distance_m is not None:
            forward, lateral = self.visual_target
            proximity = (hypot(forward, lateral) - self.slow_distance_m) / self.slow_distance_m
            fraction = max(0.0, min(1.0, proximity))
            speed = self.collect_speed_m_s + (speed - self.collect_speed_m_s) * fraction
        return speed

    def on_approach_miss(self, pose):
        """漏检时停车，排除叉前盲区后才放弃原目标。"""
        self.approach_misses += 1
        front = self.config["front_tip_forward_m"] if self.tag_clearance is not None else self.fork
        clearance = front + self.config["visual_standoff_m"] + BALL_RADIUS_M
        too_close = self.target is None or dist(pose[:2], self.target) <= clearance
        if too_close or self.approach_misses < self.tag_loss_frames:
            return STOP, "target lost during approach"
        self.target = self.visual_target = None
        self.approach_misses = 0
        self.phase = "lane_start"
        return STOP, "target lost, resuming lane"

    def push(self, pose):
        ux, uy = cos(self.heading), sin(self.heading)
        offset = self.fork + 2 * BALL_RADIUS_M
        stop = (self.drop[0] - offset * ux, self.drop[1] - offset * uy)
        ball = field_point(pose, (offset, 0.0))
        if dist(pose[:2], stop) <= 0.025 and inside_zone(ball, self.config["drop_zone"], BALL_RADIUS_M):
            self.release = (pose[0] - self.config["reverse_m"] * ux, pose[1] - self.config["reverse_m"] * uy)
            self.phase = "reverse"
            return STOP, "drop-off reached"
        return drive_to(pose, stop, self.heading, self.collect_speed_m_s), "push ball"

    def turn(self, yaw):
        if monotonic() >= self.turn_deadline:
            raise TimeoutError("未在限定时间内完成 90° 转向，停车")
        if yaw is None:
            return STOP, "turn feedback unavailable"
        error = angle_error(self.turn_heading, yaw)
        if abs(error) > TURN_TOLERANCE_RAD:
            return (0.0, 0.0, turn_rate(error)), "quarter turn"
        self.deliveries += 1
        self.target = self.visual_target = None
        self.phase = "finished" if self.deliveries >= self.config["max_deliveries"] else "return_to_lane"
        self.turn_deadline = monotonic() + self.config["turn_timeout_s"]
        return STOP, "quarter turn complete"

    def step(self, pose, balls, *, wheel_yaw=None):
        if pose is not None:
            self.no_tag_sweep_started = None
        if self.phase == "finished":
            return STOP, "finished"
        if self.tag_clearance is not None:
            return self.direct_to_tag(pose, balls)
        if self.phase == "turn":
            return self.turn(pose[2] if pose is not None else wheel_yaw)
        if self.phase == "return_to_lane" and pose is None:
            # 侧向转完可能看不到墙标。恢复墙标前，只允许原地转回。
            if wheel_yaw is None or monotonic() >= self.turn_deadline:
                return STOP, "waiting for wall tag"
            error = angle_error(pi, wheel_yaw)
            if abs(error) <= TURN_TOLERANCE_RAD:
                return STOP, "waiting for wall tag"
            return (0.0, 0.0, turn_rate(error)), "face wall tag"
        if pose is None:
            self.approach_misses = 0
            if self.phase not in ("lane_start", "search", "approach", "visual_approach", "wait_for_tag"):
                return STOP, "wall tag unavailable"
            if self.phase in ("lane_start", "search"):
                self.target = None
                if self.ball_first:
                    self.visual_target = None
            if self.ball_first:
                return STOP, "wall tag unavailable"
            return self.approach_by_camera(balls)
        if self.phase in ("visual_approach", "wait_for_tag"):
            return self.reacquire_with_tag(pose, balls)
        if self.phase in ("lane_start", "search"):
            return self.patrol_with_tag(pose, balls)
        if self.phase == "return_to_lane":
            if self.ball_first:
                selection = self.select_ball(pose, balls)
                if selection is not None:
                    return selection
            return self.return_to_lane(pose)
        if self.phase == "approach":
            return self.approach(pose, balls)
        if self.phase == "push":
            return self.push(pose)
        if dist(pose[:2], self.release) > POSITION_TOLERANCE_M:
            return drive_to(pose, self.release, self.heading, self.config["push_speed_m_s"]), "reverse clear"
        self.turn_heading = pose[2] + self.config["turn_direction"] * pi / 2
        self.turn_deadline = monotonic() + self.config["turn_timeout_s"]
        self.phase = "turn"
        return STOP, "fork cleared"

    def next_wall_search_direction(self):
        self.lane = (self.lane + 1) % len(self.config["lane_starts"])
        self.lanes_swept += 1

    def search_across_wall(self, pose, balls):
        selection = self.select_ball(pose, balls)
        if selection is not None:
            self.lanes_swept = 0
            return selection
        self.phase = "search"
        _, lateral = self.config["lane_starts"][self.lane]
        if abs(pose[1] - lateral) <= POSITION_TOLERANCE_M:
            self.next_wall_search_direction()
            if self.lanes_swept >= len(self.config["lane_starts"]):
                self.phase = "finished"
                return STOP, "wall swept"
            return STOP, "lateral search edge"
        return drive_to(pose, (pose[0], lateral), pose[2], self.search_speed_m_s,
                        response_s=0.40), "search across wall"

    def retreat_for_next_wave(self, pose):
        """推完一波后退到墙前约 1 m，重新沿墙扫球。"""
        goal_x = (self.tag_clearance + self.config["front_tip_forward_m"]
                  + self.tag_wave_retreat_m)
        if pose[0] >= goal_x - POSITION_TOLERANCE_M:
            self.target = self.visual_target = None
            self.lanes_swept = 0
            self.phase = "search"
            return STOP, "retreat complete"
        return drive_to(pose, (goal_x, pose[1]), pose[2],
                        self.tag_wave_retreat_speed_m_s), "retreat for next wave"

    def direct_to_tag(self, pose, balls):
        """沿墙找球，锁球后对准前叉，推球到停车线。"""
        if pose is None:
            if self.phase not in ("approach", "engage", "push", "retreat"):
                self.target = self.visual_target = None  # 两帧确认不能跨过丢标帧。
            self.approach_misses = 0
            return STOP, "wall tag unavailable"
        if self.phase == "retreat":
            return self.retreat_for_next_wave(pose)
        tip = self.config["front_tip_forward_m"]
        tip_x, tip_y = field_point(pose, (tip, 0.0))
        # 斜对墙时两侧叉尖到墙距离不同，以较近一侧作为停车基准。
        gap = tip_x - abs(sin(pose[2])) * self.config["fork_width_m"] / 2 - self.tag_clearance
        if gap < -TAG_STOP_TOLERANCE_M:
            self.phase = "finished"  # 越过停车线后锁存停车，避免定位抖动导致重新起步。
            return STOP, "front inside tag clearance"
        if self.phase not in ("approach", "engage", "push"):
            return self.search_across_wall(pose, balls)
        # 已越线时不再向墙移动。保留沿墙横移，直到车头对齐 Tag 中心。
        wall_dx = -max(0.0, gap)
        goal = (pose[0] + wall_dx, pose[1] - tip_y)
        if gap <= TAG_STOP_TOLERANCE_M and abs(tip_y) <= POSITION_TOLERANCE_M:
            if self.phase != "push":
                return STOP, "front at tag stop before push"
            self.deliveries += 1
            if self.deliveries >= self.config["max_deliveries"]:
                self.phase = "finished"
                return STOP, "front at tag stop"
            self.phase = "retreat"
            self.lanes_swept = 0
            return STOP, "wave delivered, retreating"
        if self.phase == "approach":
            candidates = self.field_candidates(pose, balls, self.fork)
            match = self.match_target(candidates)
            if match is None:
                return self.on_approach_miss(pose)
            self.approach_misses = 0
            self.target, self.visual_target = match, candidates[match]
            forward, left = self.visual_target
            aligned = abs(left) <= min(self.half_mouth, POSITION_TOLERANCE_M)
            if aligned and forward <= tip + self.config["push_entry_gap_m"]:
                self.phase = "engage"
                return STOP, "fork aligned"
            # 先横移使球落在叉口内，再前进。所有平移目标都限制在停车线外。
            advance = max(0.0, forward - tip) if aligned else 0.0
            x, y = field_point(pose, (advance, left))
            goal = (max(goal[0], x), y)
            reason = "align ball for straight push"
        elif self.phase == "engage":
            # 能看到原球时更新接球位置；进入盲区后才沿最后确认的方向接球。
            candidates = self.field_candidates(pose, balls, self.fork)
            match = self.match_target(candidates)
            if match is not None:
                self.target, self.visual_target = match, candidates[match]
                if abs(self.visual_target[1]) > min(self.half_mouth, POSITION_TOLERANCE_M):
                    self.phase = "approach"
                    return STOP, "realign visible ball"
            dx, dy = self.target[0] - pose[0], self.target[1] - pose[1]
            remaining = dx * cos(pose[2]) + dy * sin(pose[2]) - tip
            if remaining > TAG_STOP_TOLERANCE_M and gap > TAG_STOP_TOLERANCE_M:
                x, y = field_point(pose, (remaining, 0.0))
                goal = (max(goal[0], x), y)
                reason = "engage ball"
            else:
                self.phase = "push"
                reason = "push to tag"
        else:
            reason = "push to tag"
        if self.ball_first:
            speed = self.collect_speed_m_s if self.phase in ("engage", "push") else self.approach_speed()
        else:
            speed = self.config["push_speed_m_s"] if self.phase in ("engage", "push") else self.config["search_speed_m_s"]
        return drive_to(pose, goal, pose[2], speed), reason
