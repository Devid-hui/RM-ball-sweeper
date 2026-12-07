"""按墙标坐标管理巡线、对准、推送和退回。速度使用车体坐标。"""
from math import atan2, cos, dist, hypot, pi, sin
from time import monotonic

from tasks.ball_detect.ground_position import BALL_RADIUS_M


STOP = (0.0, 0.0, 0.0)
MATCH_DISTANCE_M = 0.10
POSITION_TOLERANCE_M = 0.035
VISUAL_LOSS_HOLD_DISTANCE_M = 0.30
PUSH_BALL_CENTER_TOLERANCE_M = 0.02
RETREAT_SCAN_SIDE_S = 4.0
RETREAT_SCAN_POSITION_TOLERANCE_M = 0.02
RETREAT_SCAN_LEG_TIMEOUT_S = 8.0
BALL_LOCK_MAX_FORWARD_M = 0.60  # 从四轮中心计，叉尖相对中心前伸 15 cm。
TURN_TOLERANCE_RAD = 0.05
APPROACH_MISSES_BEFORE_RETRY = 3


def angle_error(target, current):
    return (target - current + pi) % (2 * pi) - pi


def turn_rate(error):
    return max(-0.40, min(0.40, error))


def drive_to(pose, point, heading, speed):
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    turn = turn_rate(angle_error(heading, yaw))
    scale = min(1.0, speed / max(hypot(dx, dy), 1e-6))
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
                 collect_speed_m_s=None, slow_distance_m=None):
        self.config = config
        self.search_speed_m_s = config["search_speed_m_s"] if search_speed_m_s is None else search_speed_m_s
        self.no_tag_search_speed_m_s = config.get("no_tag_search_speed_m_s", self.search_speed_m_s)
        self.no_tag_sweep_amplitude = config.get("no_tag_sweep_amplitude_m", 0.10)
        self.no_tag_sweep_period = config.get("no_tag_sweep_period_s", 6.0)
        self.no_tag_sweep_started = None
        self.collect_speed_m_s = config["push_speed_m_s"] if collect_speed_m_s is None else collect_speed_m_s
        self.slow_distance_m = slow_distance_m
        self.phase = "lane_start"
        self.lane = 0
        self.deliveries = 0
        self.resume_point = None
        self.target = None
        self.visual_target = None  # 上一次观测到的球心，车体坐标（前、左）。
        self.approach_misses = 0
        xmin, ymin, xmax, ymax = config["drop_zone"]
        self.drop = ((xmin + xmax) / 2, (ymin + ymax) / 2)
        self.fork = config["fork_forward_m"]
        self.minimum_forward = max(self.fork, minimum_candidate_forward_m)
        self.half_mouth = config["fork_width_m"] / 2 - BALL_RADIUS_M
        self.heading = pi
        self.release = None
        self.wall_retreat_m = config.get("wall_retreat_m")
        self.maximum_candidate_forward = BALL_LOCK_MAX_FORWARD_M if self.wall_retreat_m is not None else float("inf")
        self.wall_retreat_trigger_m = config.get("wall_retreat_trigger_m")
        self.wall_retreat_lost_ball_trigger_m = config.get(
            "wall_retreat_lost_ball_trigger_m", self.wall_retreat_trigger_m,
        )
        self.wall_retreat_stop_x = None
        self.wall_retreat_resume_at = None
        self.retreat_scan_started_at = None
        self.retreat_scan_leg = 0
        self.staging = False
        self.turn_heading = None
        self.turn_deadline = None

    def lane_endpoints(self):
        far_x, y = self.config["lane_starts"][self.lane]
        near = (self.config["lane_end_x_m"], y)
        far = (far_x, y)
        return (far, near) if self.lane % 2 == 0 else (near, far)

    def sweep_without_tag(self):
        if self.wall_retreat_m is not None:
            return self.no_tag_search_speed_m_s, 0.0, 0.0
        now = monotonic()
        if self.no_tag_sweep_started is None:
            self.no_tag_sweep_started = now
        elapsed = (now - self.no_tag_sweep_started) % self.no_tag_sweep_period
        phase = 2 * pi * (elapsed / self.no_tag_sweep_period)
        # Differentiate the sinusoidal lateral displacement to set sideways speed.
        lateral_speed = (self.no_tag_sweep_amplitude * 2 * pi / self.no_tag_sweep_period) * cos(phase)
        return self.no_tag_search_speed_m_s, lateral_speed, 0.0

    def approach_by_camera(self, pose, balls):
        if self.phase in ("visual_approach", "wait_for_tag") and (pose is None or not balls):
            self.target = None  # 墙标或球丢失，重新确认场地坐标。
        if self.visual_target is None:
            balls = self.new_ball_candidates(balls)
        reference = self.visual_target or (0.0, 0.0)
        ball = min(balls, key=lambda point: dist(point, reference), default=None)
        lost = ball is None or dist(ball, reference) > MATCH_DISTANCE_M
        # 近距离丢球时先停车确认，避免立即横移到巡线目标。
        if (self.phase in ("visual_approach", "wait_for_tag") and self.visual_target is not None
                and reference[0] <= VISUAL_LOSS_HOLD_DISTANCE_M and lost):
            self.target = None
            if pose is not None and self.near_wall(pose, leaving_ball=True):
                self.approach_misses = 0
                return self.start_wall_retreat(pose)
            self.approach_misses += 1
            if self.approach_misses < APPROACH_MISSES_BEFORE_RETRY:
                return STOP, "waiting to reacquire near ball"
            self.approach_misses = 0
            self.visual_target = None
            self.phase = "search"
            return STOP, "near ball lost, resuming search"
        if ball is None:
            if pose is None and self.phase in ("lane_start", "search"):
                return self.sweep_without_tag(), "searching forward without wall tag"
            if pose is None and self.phase in ("visual_approach", "wait_for_tag"):
                return self.sweep_without_tag(), "advancing after ball loss without wall tag"
            if self.phase == "visual_approach":
                if self.near_wall(pose, leaving_ball=True):
                    return self.start_wall_retreat(pose)
                self.visual_target = None
                self.phase = "search"
            return STOP, "no visible ball"

        self.no_tag_sweep_started = None
        if self.visual_target is not None and lost:
            # 新目标从下一帧重新过近距筛选。无墙标时保留叉前已锁定的球。
            if pose is not None or self.phase not in ("wait_for_tag", "approach"):
                self.visual_target = self.target = None
            return STOP, "visual target lost"
        self.approach_misses = 0
        self.visual_target = ball
        gap = ball[0] - self.fork - self.config["visual_standoff_m"]

        if pose is not None:
            if ball[0] < self.fork:
                return STOP, "ball inside fork"
            point = field_point(pose, ball)
            if inside_zone(point, self.config["drop_zone"]):
                if self.near_wall(pose, leaving_ball=True):
                    return self.start_wall_retreat(pose)
                self.target = self.visual_target = None
                self.phase = "search"
                return STOP, "ball already in drop zone"
            if gap > 0.01 and self.phase != "wait_for_tag":
                return self.drive_straight_to_ball(ball, gap)
            # 靠近后连续两帧确认球的场地位置，再交给推送对准。
            confirmed = self.target is not None and dist(point, self.target) <= MATCH_DISTANCE_M
            self.target = point
            if not confirmed:
                return STOP, "confirming target with wall tag"
            self.staging = True
            self.phase = "approach"
            return STOP, "target confirmed"

        self.target = None
        if self.phase == "wait_for_tag" or gap <= 0.01:
            self.phase = "wait_for_tag"
            return STOP, "waiting for wall tag"
        return self.drive_straight_to_ball(ball, gap)

    def drive_straight_to_ball(self, ball, gap):
        self.target = None
        self.phase = "visual_approach"
        # 按相同比例缩放前向和横向位移，保留朝向球心的方向。
        forward, left = ball
        travel = (gap, left * (gap / forward))
        velocity = drive_to(STOP, travel, 0.0, self.config["visual_approach_speed_m_s"])
        return velocity, "approach by camera"

    def search(self, pose, balls):
        start, end = self.lane_endpoints()
        low, high = sorted((start[0], end[0]))
        self.resume_point = (max(low, min(high, pose[0])), start[1])
        candidates = self.field_candidates(pose, self.new_ball_candidates(balls), self.minimum_forward)
        selected = self.match_target(candidates)
        if selected is None and candidates:
            selected = min(candidates, key=lambda point: dist(point, pose[:2]))
        if selected is not None:
            return self.approach_by_camera(pose, [candidates[selected]])
        self.target = self.visual_target = None
        if dist(pose[:2], end) > POSITION_TOLERANCE_M:
            return drive_to(pose, end, pose[2], self.search_speed_m_s), "search lane"
        self.lane += 1
        self.resume_point = None
        self.phase = "finished" if self.lane == len(self.config["lane_starts"]) else "lane_start"
        return STOP, "lane searched"

    def new_ball_candidates(self, balls):
        """首次锁球时只接收叉尖前方指定范围内的球。"""
        return [ball for ball in balls if self.minimum_forward <= ball[0] <= self.maximum_candidate_forward]

    def field_candidates(self, pose, balls, minimum_forward):
        candidates = {}
        for ball in balls:
            point = field_point(pose, ball)
            if ball[0] >= minimum_forward and not inside_zone(point, self.config["drop_zone"]):
                candidates[point] = ball
        return candidates

    def match_target(self, candidates):
        if self.target is None or not candidates:
            return None
        nearest = min(candidates, key=lambda point: dist(point, self.target))
        return nearest if dist(nearest, self.target) <= MATCH_DISTANCE_M else None

    def approach(self, pose, balls):
        candidates = self.field_candidates(pose, balls, self.fork)
        match = self.match_target(candidates)
        if match is None:
            return self.on_approach_miss(pose)
        self.approach_misses = 0
        self.target, self.visual_target = match, candidates[match]
        # 直推模式在接球前对齐球和 Tag 中心，推送后车头不再转向。
        drop = (0.0, 0.0) if self.wall_retreat_m is not None else self.drop
        heading = atan2(drop[1] - match[1], drop[0] - match[0])
        forward, lateral = self.visual_target
        entry_gap = self.config["push_entry_gap_m"]
        center_limit, angle_limit = self.half_mouth, 0.10
        if self.wall_retreat_m is not None:
            center_limit = min(center_limit, PUSH_BALL_CENTER_TOLERANCE_M)
            angle_limit = TURN_TOLERANCE_RAD
        if (forward <= self.fork + entry_gap and abs(lateral) <= center_limit
                and abs(angle_error(heading, pose[2])) <= angle_limit):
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
        speed = self.config["approach_speed_m_s"]
        if self.slow_distance_m is not None:
            proximity = (hypot(forward, lateral) - self.slow_distance_m) / self.slow_distance_m
            fraction = max(0.0, min(1.0, proximity))
            speed = self.collect_speed_m_s + (speed - self.collect_speed_m_s) * fraction
        return drive_to(pose, point, heading, speed), "approach ball"

    def on_approach_miss(self, pose):
        self.approach_misses += 1
        # 结合最后一次球的场地坐标和当前车位，判断球是否可能已进入车头盲区。
        clearance = self.fork + self.config["visual_standoff_m"] + BALL_RADIUS_M
        too_close = self.target is None or dist(pose[:2], self.target) <= clearance
        if too_close or self.approach_misses < APPROACH_MISSES_BEFORE_RETRY:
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
            if self.wall_retreat_m is not None:
                self.deliveries += 1
                return self.start_wall_retreat(pose)
            self.release = (pose[0] - self.config["reverse_m"] * ux, pose[1] - self.config["reverse_m"] * uy)
            self.phase = "reverse"
            return STOP, "drop-off reached"
        if self.near_wall(pose):
            if inside_zone(ball, self.config["drop_zone"], BALL_RADIUS_M):
                self.deliveries += 1
            return self.start_wall_retreat(pose)
        if self.wall_retreat_m is not None:
            x, y, yaw = pose
            # 球已在叉口，斜移会把球带出中线。Tag 只用于确认在前方并判断到墙距离。
            forward = -x * cos(yaw) - y * sin(yaw) - offset
            if forward <= 0.0 or cos(yaw) >= 0.0:
                return STOP, "tag is not ahead of fork"
            return (self.collect_speed_m_s, 0.0, 0.0), "push ball"
        return drive_to(pose, stop, self.heading, self.collect_speed_m_s), "push ball"

    def near_wall(self, pose, *, leaving_ball=False):
        if self.wall_retreat_m is None:
            return False
        limit = self.wall_retreat_lost_ball_trigger_m if leaving_ball else self.wall_retreat_trigger_m
        return pose[0] <= limit

    def start_wall_retreat(self, pose):
        # 只用墙面法向距离判断倒退终点，避免为修正 Y 而斜着后退。
        self.wall_retreat_stop_x = pose[0] + self.wall_retreat_m
        self.target = self.visual_target = None
        self.phase = "wall_retreat"
        return STOP, "wall retreat started"

    def retreat_from_wall(self, pose):
        if pose is None:
            return STOP, "waiting for wall tag during retreat"
        remaining = self.wall_retreat_stop_x - pose[0]
        if remaining > POSITION_TOLERANCE_M:
            # 倒退时直接沿车体纵轴走，Tag 航向只用于防止退向墙。
            if cos(pose[2]) >= 0.0:
                return STOP, "retreat heading points toward wall"
            speed = min(self.config["wall_retreat_speed_m_s"], remaining)
            return (-speed, 0.0, 0.0), "retreating from wall"
        self.approach_misses = 0
        self.lane = 0
        self.resume_point = self.wall_retreat_stop_x = None
        self.wall_retreat_resume_at = monotonic() + self.config["wall_retreat_pause_s"]
        self.phase = "wall_retreat_pause"
        return STOP, "wall retreat complete"

    def pause_after_retreat(self):
        if monotonic() < self.wall_retreat_resume_at:
            return STOP, "holding stop after wall retreat"
        self.wall_retreat_resume_at = None
        self.phase = "finished" if self.deliveries >= self.config["max_deliveries"] else "wall_retreat_scan"
        self.retreat_scan_leg = 0
        self.retreat_scan_started_at = None
        return STOP, "wall retreat pause complete"

    def scan_for_ball(self, pose, balls, lateral_m, yaw):
        """退车后以开机中线为基准对称扫球，找到球即交回视觉追球。"""
        if pose is None:
            candidates = self.new_ball_candidates(balls)
        else:
            candidates = self.field_candidates(pose, self.new_ball_candidates(balls), self.minimum_forward).values()
        ball = min(candidates, key=lambda point: hypot(*point), default=None)
        if ball is not None:
            self.retreat_scan_started_at = None
            self.visual_target = ball
            self.phase = "visual_approach"
            return STOP, "ball found during retreat scan"

        if lateral_m is None or yaw is None:
            return STOP, "waiting for retreat scan position"
        now = monotonic()
        speed = self.config["search_speed_m_s"]
        span = speed * RETREAT_SCAN_SIDE_S
        goals = ((0.0, "returning to scan center"), (-span, "retreat scan left"),
                 (0.0, "returning to scan center"), (span, "retreat scan right"),
                 (0.0, "returning to scan center"))
        goal, reason = goals[self.retreat_scan_leg]
        error = goal - lateral_m
        if abs(error) <= RETREAT_SCAN_POSITION_TOLERANCE_M:
            self.retreat_scan_leg += 1
            self.retreat_scan_started_at = None
            if self.retreat_scan_leg == len(goals):
                self.phase = "finished"
                return STOP, "retreat scan complete without ball"
            return STOP, "retreat scan waypoint reached"
        if self.retreat_scan_started_at is None:
            self.retreat_scan_started_at = now
        elif now - self.retreat_scan_started_at >= RETREAT_SCAN_LEG_TIMEOUT_S:
            self.phase = "finished"
            return STOP, "retreat scan waypoint timeout"
        # 沿墙移动，用当前航向把场地横向速度换成车体系速度。
        lateral = speed if error > 0.0 else -speed
        return (sin(yaw) * lateral, cos(yaw) * lateral, 0.0), reason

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

    def step(self, pose, balls, *, wheel_yaw=None, estimated_wall_distance=None, scan_lateral_m=None):
        wall_pose = pose
        if pose is None and estimated_wall_distance is not None and wheel_yaw is not None:
            wall_pose = (estimated_wall_distance, 0.0, wheel_yaw)
        if pose is not None:
            self.no_tag_sweep_started = None
        if self.phase == "finished":
            return STOP, "finished"
        if self.phase == "wall_retreat":
            return self.retreat_from_wall(wall_pose)
        if self.phase == "wall_retreat_pause":
            return self.pause_after_retreat()
        if self.phase == "wall_retreat_scan":
            yaw = pose[2] if pose is not None else wheel_yaw
            return self.scan_for_ball(pose, balls, scan_lateral_m, yaw)
        if self.phase == "turn":
            return self.turn(pose[2] if pose is not None else wheel_yaw)
        if self.wall_retreat_m is not None and wall_pose is not None:
            margin = self.config["wall_odometry_margin_m"] if pose is None else 0.0
            approaching = self.phase in (
                "lane_start", "search", "visual_approach", "wait_for_tag", "approach", "push",
            )
            # 有墙标时由 push() 先判断本次推球是否已经完成。
            if approaching and (pose is None or self.phase != "push"):
                if wall_pose[0] <= self.wall_retreat_trigger_m + margin:
                    return self.start_wall_retreat(wall_pose)
        if self.wall_retreat_m is not None and pose is not None and self.phase in ("lane_start", "search"):
            candidates = self.field_candidates(pose, self.new_ball_candidates(balls), self.minimum_forward)
            if candidates:
                return self.approach_by_camera(pose, list(candidates.values()))
            self.target = self.visual_target = None
            self.phase = "search"
            return (self.config["search_speed_m_s"], 0.0, 0.0), "searching forward with wall tag"
        if self.phase == "return_to_lane" and pose is None:
            # 侧向转完可能看不到墙标。恢复墙标前，只允许原地转回。
            if wheel_yaw is None or monotonic() >= self.turn_deadline:
                return STOP, "waiting for wall tag"
            error = angle_error(pi, wheel_yaw)
            if abs(error) <= TURN_TOLERANCE_RAD:
                return STOP, "waiting for wall tag"
            return (0.0, 0.0, turn_rate(error)), "face wall tag"
        if self.phase in ("visual_approach", "wait_for_tag"):
            return self.approach_by_camera(pose, balls)
        if pose is None:
            self.approach_misses = 0
            if self.phase not in ("lane_start", "search", "approach"):
                return STOP, "wall tag unavailable"
            if self.phase == "search":
                self.target = None
            return self.approach_by_camera(None, balls)
        if self.phase == "lane_start":
            candidates = self.field_candidates(pose, self.new_ball_candidates(balls), self.minimum_forward)
            if candidates:
                return self.approach_by_camera(pose, list(candidates.values()))
        if self.phase in ("lane_start", "return_to_lane"):
            point = self.resume_point or self.lane_endpoints()[0]
            if dist(pose[:2], point) <= POSITION_TOLERANCE_M:
                self.phase = "search"
                return STOP, "lane start reached"
            return drive_to(pose, point, pose[2], self.config["search_speed_m_s"]), "return to lane"
        if self.phase == "search":
            return self.search(pose, balls)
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
