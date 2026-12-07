"""用墙标建立地面坐标系。墙面 x 由墙指向场内，y 沿墙指向标签右侧。"""
from math import atan2

import cv2
import numpy as np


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
        self.previous_pixels = None

    def pose(self, image):
        sight = self.sight(image)
        return None if sight is None else (
            sight["wall_distance_m"], sight["along_m"], sight["yaw"])

    def sight(self, image):
        """返回墙标相对车体中心的位姿和画面边界信息；不可靠时返回 None。"""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            self.previous_pixels = None
            return None
        matches = [quad for quad, tag_id in zip(corners, ids.flat) if tag_id == self.tag_id]
        if len(matches) != 1:
            self.previous_pixels = None
            return None
        pixels = matches[0].reshape(4, 2)
        width, height = self.camera.image_size
        if np.any(pixels < 2) or np.any(pixels >= np.array((width, height)) - 2):
            self.previous_pixels = None
            return None
        camera = self.camera
        ok, rvec, translation = cv2.solvePnP(
            self.corners, pixels, camera.matrix, camera.distortion, flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok or not np.isfinite(rvec).all() or not np.isfinite(translation).all():
            self.previous_pixels = None
            return None
        tag_to_camera = cv2.Rodrigues(rvec)[0]
        if np.any((self.corners @ tag_to_camera.T + translation.ravel())[:, 2] <= 0):
            self.previous_pixels = None
            return None
        projected = cv2.projectPoints(
            self.corners, rvec, translation, camera.matrix, camera.distortion,
        )[0].reshape(4, 2)
        if np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))) > 2.5:
            self.previous_pixels = None
            return None
        chassis_to_tag = tag_to_camera.T @ camera.rotation.T
        origin = -tag_to_camera.T @ translation.ravel() - chassis_to_tag @ camera.origin
        forward = chassis_to_tag[:, 0]
        if origin[2] <= 0 or np.hypot(forward[0], forward[2]) < 0.8:
            self.previous_pixels = None
            return None

        wall_distance = float(origin[2])
        along = float(origin[0])
        margin = float(min(pixels[:, 0].min(), pixels[:, 1].min(),
                           width - 1 - pixels[:, 0].max(), height - 1 - pixels[:, 1].max()))
        # 四角在画面里的移动速度用于估计出画时间，单位是像素/帧。
        edge_frames = None
        if self.previous_pixels is not None:
            speed = float(np.linalg.norm(pixels - self.previous_pixels, axis=1).max())
            if speed > 0.5:
                edge_frames = margin / speed
        self.previous_pixels = pixels
        center = pixels.mean(axis=0)
        return {
            "wall_distance_m": wall_distance,
            "along_m": along,
            "yaw": atan2(forward[0], forward[2]),
            "distance_m": float(np.hypot(wall_distance, along)),
            "corners_px": pixels,
            "center_px": (float(center[0]), float(center[1])),
            "margin_px": margin,
            "edge_frames": edge_frames,
            "width_px": width,
            "height_px": height,
        }
