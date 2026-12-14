"""Planar geometry shared by scenario validation and, later, planning."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Rect:
    """An oriented rectangle: centre (x, y), rotated by yaw, length along its own x axis."""

    x: float
    y: float
    yaw: float
    length: float
    width: float

    def corners(self) -> list[tuple[float, float]]:
        """Return the four corners in counter-clockwise order."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        half_l, half_w = self.length / 2, self.width / 2
        local = [(half_l, half_w), (-half_l, half_w), (-half_l, -half_w), (half_l, -half_w)]
        return [(self.x + c * a - s * b, self.y + s * a + c * b) for a, b in local]

    def inflated(self, margin: float) -> Rect:
        """Return this rectangle grown by margin on every side."""
        return Rect(self.x, self.y, self.yaw, self.length + 2 * margin, self.width + 2 * margin)

    def overlaps(self, other: Rect) -> bool:
        """Return True if the interiors intersect (separating axis theorem)."""
        mine, theirs = self.corners(), other.corners()
        for yaw in (self.yaw, self.yaw + math.pi / 2, other.yaw, other.yaw + math.pi / 2):
            ax, ay = math.cos(yaw), math.sin(yaw)
            a = [ax * px + ay * py for px, py in mine]
            b = [ax * px + ay * py for px, py in theirs]
            if max(a) <= min(b) + 1e-9 or max(b) <= min(a) + 1e-9:
                return False
        return True
