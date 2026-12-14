import math

from aether_core.geometry import Rect
import pytest


def test_corners_follow_rotation():
    corners = Rect(1.0, 2.0, math.pi / 2, 4.0, 2.0).corners()
    assert corners[0] == pytest.approx((0.0, 4.0))


def test_touching_rectangles_do_not_overlap():
    assert not Rect(0, 0, 0, 2, 2).overlaps(Rect(2, 0, 0, 2, 2))
    assert Rect(0, 0, 0, 2, 2).overlaps(Rect(1.99, 0, 0, 2, 2))


def test_rotation_decides_overlap():
    # The bounding boxes intersect in both cases; only the true shapes differ.
    square = Rect(0, 0, 0, 2, 2)
    assert not square.overlaps(Rect(1.8, 1.8, math.pi / 4, 2, 2))
    assert square.overlaps(Rect(1.8, 1.8, 0, 2, 2))


def test_containment_is_overlap():
    assert Rect(0, 0, 0, 10, 10).overlaps(Rect(1, 1, 0.3, 0.1, 0.1))
