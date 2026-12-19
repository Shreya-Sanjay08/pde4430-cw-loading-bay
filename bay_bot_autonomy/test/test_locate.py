"""Tests for the LiDAR position correction. They use a scan simulated from the known map."""

import math
import time

from bay_bot_autonomy import locate
import numpy as np


def walls():
    """Return every wall segment of the map."""
    x0, x1 = locate.ARENA_X
    y0, y1 = locate.ARENA_Y
    return list(locate.BAY) + [(x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1),
                               (x1, y0, x1, y1)]


def simulate_scan(pose, extra_circles=()):
    """Cast 360 rays from the LiDAR at the pose and return the ranges."""
    x, y, yaw = pose
    ox = x + locate.LIDAR_X * math.cos(yaw)
    oy = y + locate.LIDAR_X * math.sin(yaw)
    angles = -math.pi + 2 * math.pi * np.arange(360) / 360
    dx, dy = np.cos(angles + yaw), np.sin(angles + yaw)
    best = np.full(360, 8.0)
    for x1, y1, x2, y2 in walls():
        ex, ey = x2 - x1, y2 - y1
        det = dx * (-ey) - dy * (-ex)
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((x1 - ox) * (-ey) - (y1 - oy) * (-ex)) / det
            u = (dx * (y1 - oy) - dy * (x1 - ox)) / det
        hit = (np.abs(det) > 1e-9) & (t > 0.12) & (u >= 0) & (u <= 1)
        best = np.where(hit & (t < best), t, best)
    for cx, cy, radius in list(locate.OBSTACLES) + list(extra_circles):
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - radius * radius)
        with np.errstate(invalid='ignore'):
            t = -b - np.sqrt(disc)
        hit = (disc >= 0) & (t > 0.12)
        best = np.where(hit & (t < best), t, best)
    return best


def locate_from(true_pose, guess, extra_circles=()):
    """Run the correction on a simulated scan and return its answer."""
    ranges = simulate_scan(true_pose, extra_circles)
    return locate.Locator().fix(guess, ranges, -math.pi, 2 * math.pi / 360)


def test_recovers_a_drifted_pose():
    true = (2.6, -1.0, 0.7)
    result = locate_from(true, (2.9, -1.25, 0.85))
    assert result is not None
    assert math.hypot(result[0] - true[0], result[1] - true[1]) < 0.04
    assert abs(result[2] - true[2]) < math.radians(1.5)


def test_recovers_another_pose_near_the_bay():
    true = (3.6, 0.1, 0.1)
    result = locate_from(true, (3.3, 0.35, -0.05))
    assert result is not None
    assert math.hypot(result[0] - true[0], result[1] - true[1]) < 0.04
    assert abs(result[2] - true[2]) < math.radians(1.5)


def test_exact_pose_stays_put():
    result = locate_from((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert result is not None
    assert math.hypot(result[0], result[1]) < 0.03


def test_an_object_in_front_does_not_confuse_it():
    true = (2.0, -0.5, 1.2)
    ball = (2.0 + 0.55 * math.cos(1.2), -0.5 + 0.55 * math.sin(1.2), 0.3)
    result = locate_from(true, (2.25, -0.3, 1.1), [ball])
    assert result is not None
    assert math.hypot(result[0] - true[0], result[1] - true[1]) < 0.05
    assert abs(result[2] - true[2]) < math.radians(2.0)


def test_nonsense_scan_is_rejected():
    ranges = np.full(360, 1.0)
    assert locate.Locator().fix((2.0, 0.0, 0.0), ranges, -math.pi, 2 * math.pi / 360) is None


def test_a_fix_is_fast_enough():
    locator = locate.Locator()
    ranges = simulate_scan((2.0, 0.0, 0.3))
    start = time.time()
    locator.fix((2.1, 0.1, 0.3), ranges, -math.pi, 2 * math.pi / 360)
    assert time.time() - start < 1.0
