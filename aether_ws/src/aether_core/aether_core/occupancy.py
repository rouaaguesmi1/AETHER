"""Occupancy grids of a scenario, for localisation and planning."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

from aether_core.geometry import Rect
from aether_core.scenario import Scenario
import numpy as np


@dataclass(frozen=True)
class OccupancyGrid:
    """A grid of square cells; occupied[row, column] with row 0 at the smallest y."""

    occupied: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float

    def centers(self) -> tuple[np.ndarray, np.ndarray]:
        """Return the x and y coordinates of every cell centre, as two arrays."""
        rows, columns = self.occupied.shape
        x = self.origin_x + (np.arange(columns) + 0.5) * self.resolution
        y = self.origin_y + (np.arange(rows) + 0.5) * self.resolution
        return np.meshgrid(x, y)


def rasterize(
    scenario: Scenario, resolution: float = 0.05, block_restricted: bool = False,
) -> OccupancyGrid:
    """Draw walls, shelves and obstacles on a grid.

    With block_restricted, restricted zones are drawn as occupied too. That
    grid is for planning. It must not be used for localisation, because a LiDAR
    cannot see floor markings.
    """
    border = max(scenario.wall_thickness, resolution)
    columns = math.ceil((scenario.size_x + 2 * border) / resolution - 1e-6)
    rows = math.ceil((scenario.size_y + 2 * border) / resolution - 1e-6)
    grid = OccupancyGrid(
        occupied=np.zeros((rows, columns), dtype=bool),
        resolution=resolution,
        origin_x=-columns * resolution / 2,
        origin_y=-rows * resolution / 2,
    )
    x, y = grid.centers()
    grid.occupied[(abs(x) > scenario.size_x / 2) | (abs(y) > scenario.size_y / 2)] = True
    footprints = [solid.footprint for solid in scenario.solids]
    if block_restricted:
        footprints += [zone.footprint for zone in scenario.restricted_zones]
    for footprint in footprints:
        grid.occupied[_inside(footprint, x, y)] = True
    return grid


def surface(grid: OccupancyGrid) -> np.ndarray:
    """Return which cells are occupied and touch a free cell: what a LiDAR can hit."""
    padded = np.pad(grid.occupied, 1, constant_values=True)
    enclosed = padded[:-2, 1:-1] & padded[2:, 1:-1] & padded[1:-1, :-2] & padded[1:-1, 2:]
    return grid.occupied & ~enclosed


def _inside(rect: Rect, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    c, s = math.cos(rect.yaw), math.sin(rect.yaw)
    dx, dy = x - rect.x, y - rect.y
    return (
        (abs(c * dx + s * dy) <= rect.length / 2) & (abs(-s * dx + c * dy) <= rect.width / 2))


def save_map(
    grid: OccupancyGrid, directory: Path, name: str, surfaces_only: bool = False,
) -> Path:
    """Write the grid as a ROS map (a PGM image and a YAML file); return the YAML path.

    With surfaces_only, the inside of walls and shelves is marked unknown. AMCL
    needs that: it accepts LiDAR hits anywhere in an occupied area, so thick
    walls would let its estimate slide towards them.
    """
    rows, columns = grid.occupied.shape
    # Images start at the top, which is the largest y.
    pixels = np.where(grid.occupied, 0, 254)
    if surfaces_only:
        pixels[grid.occupied & ~surface(grid)] = 205
    pixels = pixels[::-1].astype(np.uint8)
    image = directory / f'{name}.pgm'
    image.write_bytes(f'P5\n{columns} {rows}\n255\n'.encode() + pixels.tobytes())
    description = directory / f'{name}.yaml'
    description.write_text(
        f'image: {image.name}\n'
        f'resolution: {grid.resolution}\n'
        f'origin: [{grid.origin_x:.6f}, {grid.origin_y:.6f}, 0.0]\n'
        'mode: trinary\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n',
        encoding='utf-8')
    return description
