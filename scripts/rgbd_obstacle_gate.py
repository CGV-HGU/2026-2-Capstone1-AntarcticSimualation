"""Small, map-free front-obstacle detector for an Isaac RGB-D frame."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class RgbdObstacleGateConfig:
    near_clip_m: float
    stop_distance_m: float
    roi_column_fraction: float
    roi_row_start_fraction: float
    roi_row_end_fraction: float
    min_pixel_fraction: float
    confirm_frames: int
    ground_plane_residual_m: float = 0.35
    ground_ransac_residual_m: float = 0.18
    ground_ransac_iterations: int = 48
    ground_sample_stride: int = 8


class RgbdObstacleGate:
    """Detect a coherent close object in the central forward RGB-D view.

    The lower image is deliberately excluded because it is normally filled by
    nearby snow.  This is a conservative collision-avoidance gate, not an
    object classifier: a container, rock, or other tall close object produces
    the same stop signal.
    """

    def __init__(self, config: RgbdObstacleGateConfig) -> None:
        if not 0 < config.near_clip_m < config.stop_distance_m:
            raise ValueError("depth limits must satisfy 0 < near < stop")
        if not 0 < config.roi_column_fraction <= 1.0:
            raise ValueError("ROI column fraction must be in (0, 1]")
        if not 0 <= config.roi_row_start_fraction < config.roi_row_end_fraction <= 1.0:
            raise ValueError("ROI row fractions must satisfy 0 <= start < end <= 1")
        if not 0 < config.min_pixel_fraction <= 1.0 or config.confirm_frames <= 0:
            raise ValueError("invalid RGB-D obstacle confirmation settings")
        if config.ground_plane_residual_m <= 0 or config.ground_ransac_residual_m <= 0:
            raise ValueError("ground-plane residuals must be positive")
        if config.ground_ransac_iterations <= 0 or config.ground_sample_stride <= 0:
            raise ValueError("ground-plane fitting settings must be positive")
        self.config = config
        self._consecutive = 0
        self.detected = False
        self.nearest_distance_m: float | None = None
        self.close_pixels = 0
        self.ground_plane_available = False

    @staticmethod
    def _points_from_depth(depth: np.ndarray, intrinsics: np.ndarray, rows, columns):
        z = depth[rows, columns]
        x = (columns - intrinsics[0, 2]) * z / intrinsics[0, 0]
        y = (rows - intrinsics[1, 2]) * z / intrinsics[1, 1]
        return np.column_stack((x, y, z))

    def _fit_ground_plane(self, depth: np.ndarray, intrinsics: np.ndarray):
        """Fit the dominant local snow plane from the lower image by RANSAC."""
        height, width = depth.shape
        stride = self.config.ground_sample_stride
        rows, columns = np.mgrid[
            int(height * 0.45):height:stride,
            0:width:stride,
        ]
        rows = rows.ravel()
        columns = columns.ravel()
        values = depth[rows, columns]
        valid = np.isfinite(values) & (values >= self.config.near_clip_m)
        rows, columns = rows[valid], columns[valid]
        if rows.size < 32:
            return None
        points = self._points_from_depth(depth, intrinsics, rows, columns)
        generator = np.random.default_rng(0)
        best_normal = None
        best_offset = 0.0
        best_count = 0
        for _ in range(self.config.ground_ransac_iterations):
            selected = points[generator.choice(points.shape[0], size=3, replace=False)]
            normal = np.cross(selected[1] - selected[0], selected[2] - selected[0])
            magnitude = float(np.linalg.norm(normal))
            if magnitude < 1e-6:
                continue
            normal /= magnitude
            offset = -float(np.dot(normal, selected[0]))
            inliers = np.abs(points @ normal + offset) <= self.config.ground_ransac_residual_m
            count = int(np.count_nonzero(inliers))
            if count > best_count:
                best_normal, best_offset, best_count = normal, offset, count
        if best_normal is None or best_count < 32:
            return None
        inliers = np.abs(points @ best_normal + best_offset) <= self.config.ground_ransac_residual_m
        # Least-squares refinement keeps a hill/slope plane stable between
        # consecutive RGB-D frames.
        centroid = np.mean(points[inliers], axis=0)
        _, _, vh = np.linalg.svd(points[inliers] - centroid, full_matrices=False)
        normal = vh[-1]
        return normal / np.linalg.norm(normal), -float(np.dot(normal, centroid))

    def update(self, depth_frame, camera_intrinsics) -> bool:
        """Consume depth plus camera intrinsics and return a raised-object gate."""
        depth = np.asarray(depth_frame, dtype=float)
        intrinsics = np.asarray(camera_intrinsics, dtype=float)
        if depth.ndim == 3 and depth.shape[-1] == 1:
            depth = depth[..., 0]
        if (
            depth.ndim != 2
            or min(depth.shape) < 4
            or intrinsics.shape != (3, 3)
            or intrinsics[0, 0] <= 0
            or intrinsics[1, 1] <= 0
        ):
            self._consecutive = 0
            self.detected = False
            self.nearest_distance_m = None
            self.close_pixels = 0
            self.ground_plane_available = False
            return False

        plane = self._fit_ground_plane(depth, intrinsics)
        self.ground_plane_available = plane is not None
        if plane is None:
            self._consecutive = 0
            self.detected = False
            self.nearest_distance_m = None
            self.close_pixels = 0
            return False
        normal, offset = plane

        height, width = depth.shape
        half_columns = max(1, int(round(width * self.config.roi_column_fraction / 2.0)))
        centre = width // 2
        column_start = max(0, centre - half_columns)
        column_end = min(width, centre + half_columns)
        row_start = int(height * self.config.roi_row_start_fraction)
        row_end = max(row_start + 1, int(height * self.config.roi_row_end_fraction))
        roi = depth[row_start:row_end, column_start:column_end]
        finite = np.isfinite(roi)
        roi_rows, roi_columns = np.mgrid[row_start:row_end, column_start:column_end]
        residual = np.full(roi.shape, np.inf, dtype=float)
        if np.any(finite):
            points = self._points_from_depth(
                depth,
                intrinsics,
                roi_rows[finite],
                roi_columns[finite],
            )
            residual[finite] = np.abs(points @ normal + offset)
        close = (
            finite
            & (roi >= self.config.near_clip_m)
            & (roi <= self.config.stop_distance_m)
            & (residual >= self.config.ground_plane_residual_m)
        )
        self.close_pixels = int(np.count_nonzero(close))
        required_pixels = max(16, int(math.ceil(roi.size * self.config.min_pixel_fraction)))
        if self.close_pixels >= required_pixels:
            self._consecutive += 1
            self.nearest_distance_m = float(np.min(roi[close]))
        else:
            self._consecutive = 0
            self.nearest_distance_m = None
        self.detected = self._consecutive >= self.config.confirm_frames
        return self.detected
