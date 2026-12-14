from aether_core.occupancy import rasterize, save_map, surface
from aether_core.scenario import load_scenario, parse_scenario
import numpy as np
import pytest
import yaml

LOPSIDED = parse_scenario({
    'name': 'lopsided',
    'description': 'one shelf in the upper left, one zone in the lower right',
    'warehouse': {'size_x': 10, 'size_y': 6, 'wall_height': 1, 'wall_thickness': 0.2},
    'shelves': [{'id': 's', 'x': -3, 'y': 2, 'length': 2, 'width': 1, 'height': 1}],
    'restricted_zones': [{'id': 'z', 'x': 4, 'y': -2, 'length': 1, 'width': 1}],
    'robots': [{'id': 'r', 'x': 0, 'y': 0}],
})


def occupied_at(grid, x, y):
    column = int((x - grid.origin_x) / grid.resolution)
    row = int((y - grid.origin_y) / grid.resolution)
    return bool(grid.occupied[row, column])


def test_cells_match_the_world():
    grid = rasterize(LOPSIDED)
    assert occupied_at(grid, -3, 2)
    assert not occupied_at(grid, -3, -2)
    assert not occupied_at(grid, 3, 2)
    assert not occupied_at(grid, -4.95, 0)
    assert occupied_at(grid, -5.05, 0)
    assert occupied_at(grid, 0, 3.05)


def test_restricted_zones_block_planning_only():
    assert not occupied_at(rasterize(LOPSIDED), 4, -2)
    assert occupied_at(rasterize(LOPSIDED, block_restricted=True), 4, -2)


@pytest.mark.parametrize('resolution', [0.05, 0.1, 0.07])
def test_occupied_area_is_right_at_any_resolution(resolution):
    scenario = load_scenario('simple')
    grid = rasterize(scenario, resolution)
    x, y = grid.centers()
    inside = (abs(x) < scenario.size_x / 2) & (abs(y) < scenario.size_y / 2)
    area = np.count_nonzero(grid.occupied & inside) * resolution ** 2
    expected = sum(solid.length * solid.width for solid in scenario.solids)
    assert area == pytest.approx(expected, rel=0.06)


def test_saved_map_has_the_shelf_at_the_top_left(tmp_path):
    grid = rasterize(LOPSIDED, 0.1)
    path = save_map(grid, tmp_path, 'm')
    info = yaml.safe_load(path.read_text())
    header, size, _, pixels = (tmp_path / info['image']).read_bytes().split(b'\n', 3)
    columns, rows = map(int, size.split())
    image = np.frombuffer(pixels, np.uint8).reshape(rows, columns)
    assert header == b'P5'
    # Shelf centre (-3, 2) counted from the image's upper left corner.
    column = int((-3 - info['origin'][0]) / info['resolution'])
    row = rows - 1 - int((2 - info['origin'][1]) / info['resolution'])
    assert row < rows / 2 and column < columns / 2
    assert image[row, column] == 0
    assert image[rows - 1 - row, column] == 254


def test_localisation_map_shows_surfaces_only(tmp_path):
    grid = rasterize(LOPSIDED, 0.1)
    save_map(grid, tmp_path, 'm', surfaces_only=True)
    pixels = (tmp_path / 'm.pgm').read_bytes().split(b'\n', 3)[3]
    image = np.frombuffer(pixels, np.uint8).reshape(grid.occupied.shape)[::-1]
    x, y = grid.centers()
    shelf = (abs(x + 3) < 1) & (abs(y - 2) < 0.5)
    edge = shelf & ((abs(x + 3) > 0.9) | (abs(y - 2) > 0.4))
    assert (image[edge] == 0).all()
    assert (image[shelf & ~edge] == 205).all()
    assert (image[~grid.occupied] == 254).all()
    assert surface(grid)[shelf].sum() == edge.sum()
