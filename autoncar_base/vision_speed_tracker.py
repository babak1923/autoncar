"""Sparse KLT ground-plane optical flow -> forward speed, no depth/ROS deps."""
from autoncar_base.ground_projection import pixel_to_ground

import cv2
import numpy as np


class VisionSpeedTracker:
    """
    Tracks ground-plane features frame-to-frame for a forward/lateral speed
    estimate.

    update() returns (v_vis, vy_vis, sigma_vis, n_points). n_points == 0
    means no usable estimate this frame (first frame, or tracking collapsed)
    -- callers should treat that as a hard-reject (matches the complementary
    filter's N_hard_min gate, no special-casing needed downstream).
    """

    def __init__(
        self,
        roi_row_min_frac=0.4,
        roi_row_max_frac=0.9,
        max_corners=150,
        quality_level=0.01,
        min_distance=7,
        block_size=7,
        win_size=(15, 15),
        max_level=2,
        redetect_frac=0.3,
    ):
        self.roi_row_min_frac = roi_row_min_frac
        self.roi_row_max_frac = roi_row_max_frac
        self.max_corners = max_corners
        self.quality_level = quality_level
        self.min_distance = min_distance
        self.block_size = block_size
        self.win_size = win_size
        self.max_level = max_level
        self.redetect_frac = redetect_frac
        self._lk_criteria = (
            cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03,
        )

        self._prev_gray = None
        self._prev_pts = None

    def _roi_mask(self, h, w):
        mask = np.zeros((h, w), dtype=np.uint8)
        roi_top = int(self.roi_row_min_frac * h)
        roi_bot = int(self.roi_row_max_frac * h)
        mask[roi_top:roi_bot, :] = 255
        return mask

    def _detect(self, gray_frame):
        h, w = gray_frame.shape
        mask = self._roi_mask(h, w)
        return cv2.goodFeaturesToTrack(
            gray_frame,
            mask=mask,
            maxCorners=self.max_corners,
            qualityLevel=self.quality_level,
            minDistance=self.min_distance,
            blockSize=self.block_size,
        )

    def reset(self):
        self._prev_gray = None
        self._prev_pts = None

    def update(self, gray_frame, dt, fx, fy, cx, cy, height, tilt_rad):
        if self._prev_gray is None or self._prev_pts is None or len(self._prev_pts) == 0:
            self._prev_gray = gray_frame
            self._prev_pts = self._detect(gray_frame)
            return 0.0, 0.0, float('inf'), 0

        next_pts, status, _err = cv2.calcOpticalFlowPyrLK(
            self._prev_gray,
            gray_frame,
            self._prev_pts,
            None,
            winSize=self.win_size,
            maxLevel=self.max_level,
            criteria=self._lk_criteria,
        )

        if next_pts is None or status is None:
            self._prev_gray = gray_frame
            self._prev_pts = self._detect(gray_frame)
            return 0.0, 0.0, float('inf'), 0

        good = status.flatten() == 1
        prev_good = self._prev_pts[good].reshape(-1, 2)
        next_good = next_pts[good].reshape(-1, 2)

        velocities = []
        lateral_velocities = []
        for (u0, v0), (u1, v1) in zip(prev_good, next_good):
            g0 = pixel_to_ground(float(u0), float(v0), fx, fy, cx, cy, height, tilt_rad)
            g1 = pixel_to_ground(float(u1), float(v1), fx, fy, cx, cy, height, tilt_rad)
            if g0 is None or g1 is None:
                continue
            x0, y0 = g0
            x1, y1 = g1
            velocities.append(-(x1 - x0) / dt)
            lateral_velocities.append(-(y1 - y0) / dt)

        if len(next_good) < self.redetect_frac * self.max_corners:
            self._prev_pts = self._detect(gray_frame)
        else:
            self._prev_pts = next_good.reshape(-1, 1, 2).astype(np.float32)
        self._prev_gray = gray_frame

        if not velocities:
            return 0.0, 0.0, float('inf'), 0

        v_arr = np.array(velocities)
        v_median = float(np.median(v_arr))
        mad = float(np.median(np.abs(v_arr - v_median)))
        sigma = 1.4826 * mad

        vy_median = float(np.median(np.array(lateral_velocities)))
        return v_median, vy_median, sigma, len(velocities)
