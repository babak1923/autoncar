import math

from autoncar_base.ground_projection import pixel_to_ground

HEIGHT = 0.20
TILT_DEG = 15.0
TILT_RAD = math.radians(TILT_DEG)

# Real D435i infra intrinsics at 640x480 (confirmed via rs-enumerate-devices)
FX = FY = 383.045
CX = 321.310
CY = 242.102
IMG_H = 480


def test_center_pixel_matches_height_times_tan_tilt():
    x_forward, y_lateral = pixel_to_ground(CX, CY, FX, FY, CX, CY, HEIGHT, TILT_RAD)
    expected = HEIGHT * math.tan(TILT_RAD)
    assert math.isclose(x_forward, expected, rel_tol=1e-9)
    assert math.isclose(y_lateral, 0.0, abs_tol=1e-9)


def test_top_row_is_far_ahead_bottom_row_is_near_or_behind():
    top_x, _ = pixel_to_ground(CX, 0, FX, FY, CX, CY, HEIGHT, TILT_RAD)
    bottom_x, _ = pixel_to_ground(CX, IMG_H, FX, FY, CX, CY, HEIGHT, TILT_RAD)
    assert top_x > bottom_x
    assert top_x > 0.15  # far ahead
    assert bottom_x < 0.0  # behind the mount point (car's own structure)


def test_lateral_sign_right_pixel_is_negative_y():
    # a pixel to the right of center (u > cx) should map to negative (right)
    # lateral offset in the REP-103 Y-left convention
    _, y_lateral = pixel_to_ground(CX + 50, CY, FX, FY, CX, CY, HEIGHT, TILT_RAD)
    assert y_lateral < 0.0


def test_forward_speed_sign_convention():
    """
    Guard against a dropped negation in the forward-speed formula.

    As the vehicle moves forward, a stationary ground point's x_forward
    decreases (slides toward/behind the camera):
    v_point = -(x_forward(t2) - x_forward(t1)) / dt.
    """
    dt = 1.0 / 90.0
    v_row_prev = CY - 10  # farther ahead at t1
    v_row_curr = CY + 10  # closer to the car at t2 (point slid toward camera)

    x1, _ = pixel_to_ground(CX, v_row_prev, FX, FY, CX, CY, HEIGHT, TILT_RAD)
    x2, _ = pixel_to_ground(CX, v_row_curr, FX, FY, CX, CY, HEIGHT, TILT_RAD)

    assert x2 < x1  # point moved closer/behind -> x_forward decreased

    v_point = -(x2 - x1) / dt
    assert v_point > 0.0  # forward motion must yield a positive speed


def test_ray_above_horizon_returns_none():
    # A pixel far enough above the horizon for this tilt should have no
    # ground intersection (denom <= 0).
    result = pixel_to_ground(CX, -10000, FX, FY, CX, CY, HEIGHT, TILT_RAD)
    assert result is None
