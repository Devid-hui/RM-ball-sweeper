"""用墙标建立地面坐标系。X 从墙指向场内，面向墙时右侧为 Y 正。"""
from math import atan2, cos, sin

import cv2
import numpy as np


TAG_EDGE_MARGIN_PX = 64.0
TAG_RESUME_MARGIN_PX = 112.0
TAG_RECENTER_RATE_RAD_S = 0.18
TAG_RECENTER_LIMIT_S = 1.5


class WallTag:
    def __init__(self, camera, tag_id, size_m):
        self.camera = camera
        self.tag_id = tag_id
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
            cv2.aruco.DetectorParameters(),
        )
        half = size_m / 2
        self.corners = np.array([[-half, half, 0], [half, half, 0],
                                 [half, -half, 0], [-half, -half, 0]])
        self.chassis_corners = None
        self.horizontal_margin = None
        self.bearing = None

    def pose(self, image):
        self.chassis_corners = self.horizontal_margin = self.bearing = None
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return None
        matches = [quad for quad, tag_id in zip(corners, ids.flat) if tag_id == self.tag_id]
        if len(matches) != 1:
            return None
        pixels = matches[0].reshape(4, 2)
        if np.any(pixels < 2) or np.any(pixels >= np.array(self.camera.image_size) - 2):
            return None
        camera = self.camera
        ok, rvec, translation = cv2.solvePnP(
            self.corners, pixels, camera.matrix, camera.distortion, flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok or not np.isfinite(rvec).all() or not np.isfinite(translation).all():
            return None
        tag_to_camera = cv2.Rodrigues(rvec)[0]
        camera_corners = self.corners @ tag_to_camera.T + translation.ravel()
        if np.any(camera_corners[:, 2] <= 0):
            return None
        projected = cv2.projectPoints(
            self.corners, rvec, translation, camera.matrix, camera.distortion,
        )[0].reshape(4, 2)
        if np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))) > 2.5:
            return None
        # 用墙的法向和车体竖直轴定义场地左右，避免标签倒贴时翻转 Y 轴。
        wall_normal = (camera.rotation @ tag_to_camera[:, 2])[:2]
        normal_length = np.linalg.norm(wall_normal)
        if normal_length < 0.8:
            return None
        wall_normal /= normal_length
        wall_tangent = np.array([-wall_normal[1], wall_normal[0]])
        tag_in_body = camera.origin + camera.rotation @ translation.ravel()
        tag_to_chassis = -tag_in_body[:2]
        wall_distance = float(tag_to_chassis @ wall_normal)
        if wall_distance <= 0:
            return None
        along_wall = float(tag_to_chassis @ wall_tangent)
        yaw = atan2(wall_tangent[0], wall_normal[0])
        self.chassis_corners = camera_corners @ camera.rotation.T + camera.origin
        self.horizontal_margin = self.edge_margin(pixels)
        self.bearing = atan2(tag_in_body[1], tag_in_body[0])
        return wall_distance, along_wall, yaw

    def edge_margin(self, pixels):
        """墙标四角在图像左右边缘的最小余量。"""
        columns = pixels[:, 0]
        return float(np.minimum(columns, self.camera.image_size[0] - 1 - columns).min())

    def projected_margin(self, velocity, seconds):
        """按车体速度预测墙标横向视野，复用麦轮平移与转向的位姿变换。"""
        vx, vy, yaw_rate = velocity
        yaw = yaw_rate * seconds
        c, s = cos(yaw), sin(yaw)
        if abs(yaw) < 1e-6:
            dx, dy = vx * seconds, vy * seconds
        else:
            dx = (vx * s - vy * (1 - c)) / yaw_rate
            dy = (vx * (1 - c) + vy * s) / yaw_rate
        shifted = self.chassis_corners - (dx, dy, 0.0)
        future = np.column_stack((c * shifted[:, 0] + s * shifted[:, 1],
                                  -s * shifted[:, 0] + c * shifted[:, 1], shifted[:, 2]))
        camera = self.camera
        points = (future - camera.origin) @ camera.rotation
        if np.any(points[:, 2] <= 0):
            return -np.inf
        zeros = np.zeros(3)
        pixels, _ = cv2.projectPoints(points, zeros, zeros, camera.matrix, camera.distortion)
        margin = self.edge_margin(pixels.reshape(4, 2))
        return margin if np.isfinite(margin) else -np.inf


class TagViewGuard:
    """先发零速，再原地小幅回转，墙标回到画面内侧后恢复原动作。"""

    def __init__(self):
        self.paused_at = None
        self.turn_deadline = None
        self.resume_motion = None

    def start_if_needed(self, tag, velocity, now, horizon):
        if tag.horizontal_margin is None:
            return False
        predicted = min(tag.projected_margin(velocity, horizon / 2), tag.projected_margin(velocity, horizon))
        if predicted >= TAG_EDGE_MARGIN_PX or predicted >= tag.horizontal_margin:
            return False
        self.paused_at = now
        self.turn_deadline = None
        self.resume_motion = (velocity, horizon)
        return True

    def turn(self, tag, now):
        """仅发送原地转向；标签不可用或转向无效时保持停车。"""
        stop = (0.0, 0.0, 0.0)
        if tag is None or tag.horizontal_margin is None:
            return stop, "waiting for tag during recenter"
        if tag.horizontal_margin >= TAG_RESUME_MARGIN_PX:
            velocity, horizon = self.resume_motion
            predicted = min(tag.projected_margin(velocity, horizon / 2), tag.projected_margin(velocity, horizon))
            if predicted >= TAG_EDGE_MARGIN_PX:
                self.paused_at = self.turn_deadline = self.resume_motion = None
                return None
        if self.turn_deadline is None:
            self.turn_deadline = now + TAG_RECENTER_LIMIT_S
        if now >= self.turn_deadline:
            return stop, "tag recenter limit reached"
        turn = max(-TAG_RECENTER_RATE_RAD_S, min(TAG_RECENTER_RATE_RAD_S, tag.bearing))
        candidate = (0.0, 0.0, turn)
        if tag.projected_margin(candidate, 0.20) <= tag.horizontal_margin:
            return stop, "tag recenter cannot improve view"
        return candidate, "turning toward tag to keep it visible"
