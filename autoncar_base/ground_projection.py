"""
Flat-ground inverse-perspective-mapping geometry for a tilted camera.

Frame convention (REP-103 base_link): X=forward, Y=left, Z=up.
tilt_rad is the camera's tilt angle measured from nadir (straight down),
positive tilt = forward lean. The camera is assumed to sit at height `height`
(meters) above a flat ground plane, aimed along the vehicle's forward centerline.
"""
import math


def rotation_matrix_cam_to_base(tilt_rad):
    """
    3x3 rotation from the camera optical frame into base_link.

    Camera optical frame: Xc=right, Yc=down, Zc=forward-out-of-lens.
    base_link (REP-103): X=forward, Y=left, Z=up. Derived by pitching a
    horizontal-forward mount down by (90deg - tilt_rad) about the lateral
    axis. Shared by pixel_to_ground (ray rotation) and by rotating raw
    accelerometer samples into the vehicle frame.
    """
    sin_t, cos_t = math.sin(tilt_rad), math.cos(tilt_rad)
    return (
        (0.0, -1.0, 0.0),
        (-cos_t, 0.0, -sin_t),
        (sin_t, 0.0, -cos_t),
    )


def pixel_to_ground(u, v, fx, fy, cx, cy, height, tilt_rad):
    """
    Project pixel (u, v) onto the flat ground plane.

    Returns (x_forward, y_lateral) in meters in the base_link frame, or None
    if the ray points above the horizon (denom <= 0), which should not happen
    for pixels inside the calibrated ROI band.
    """
    a = (u - cx) / fx
    b = (v - cy) / fy
    sin_t, cos_t = math.sin(tilt_rad), math.cos(tilt_rad)
    denom = cos_t + b * sin_t
    if denom <= 1e-6:
        return None
    x_forward = height * (sin_t - b * cos_t) / denom
    y_lateral = -height * a / denom
    return x_forward, y_lateral
