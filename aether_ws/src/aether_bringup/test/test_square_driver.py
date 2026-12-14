"""Simulate the driver's steering law on an ideal robot."""

import math

from aether_bringup.square_driver import square_corners, steer
import pytest


def test_square_returns_to_its_start():
    corners = square_corners(1.0, 2.0, math.pi / 2, 2.0)
    expected = [(1, 4), (-1, 4), (-1, 2), (1, 2)]
    for corner, point in zip(corners, expected):
        assert corner == pytest.approx(point)


def test_robot_turns_the_short_way():
    _, angular = steer(0, 0, math.radians(170), (-1, -0.2), 0.5, 0.8)
    assert angular > 0


def test_ideal_robot_visits_every_corner_and_stays_near_the_square():
    x = y = yaw = 0.0
    side, dt = 1.2, 1 / 30
    for target in square_corners(x, y, yaw, side):
        for _ in range(int(20 / dt)):
            if math.hypot(target[0] - x, target[1] - y) < 0.05:
                break
            linear, angular = steer(x, y, yaw, target, 0.5, 0.8)
            assert abs(linear) <= 0.5 and abs(angular) <= 0.8
            x += linear * math.cos(yaw) * dt
            y += linear * math.sin(yaw) * dt
            yaw += angular * dt
            assert -0.15 < x < side + 0.15 and -0.15 < y < side + 0.15
        else:
            pytest.fail(f'corner {target} not reached; stopped at ({x:.2f}, {y:.2f})')
