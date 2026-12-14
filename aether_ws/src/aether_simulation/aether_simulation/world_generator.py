"""Convert an AETHER scenario into a Gazebo Harmonic world (SDF)."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from aether_core.scenario import Area, load_scenario, Scenario, ScenarioError, Solid

# The world name is part of Gazebo's service names, so it is the same for all scenarios.
WORLD_NAME = 'warehouse'

FLOOR = (0.55, 0.56, 0.58)
WALL = (0.82, 0.82, 0.80)
RACK_BASE = (0.25, 0.28, 0.33)
RACK_FRAME = (0.85, 0.40, 0.08)
CARTON = (0.68, 0.50, 0.31)
OBSTACLE = (0.60, 0.55, 0.15)
PICKUP = (0.15, 0.40, 0.85)
DELIVERY = (0.15, 0.65, 0.30)
CHARGING = (0.95, 0.75, 0.10)
RESTRICTED = (0.80, 0.15, 0.15)

# Shelves are solid up to this height, so the robots' LiDAR (0.21 m) sees them
# as the planner does: as closed rectangles.
RACK_BASE_HEIGHT = 0.35

_PLUGINS = (
    ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
    ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
    ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
    ('gz-sim-imu-system', 'gz::sim::systems::Imu'),
    ('gz-sim-contact-system', 'gz::sim::systems::Contact'),
)


def generate_world(scenario: Scenario) -> str:
    """Return the SDF text of the scenario's warehouse, without robots."""
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name=WORLD_NAME)

    physics = ET.SubElement(world, 'physics', name='default', type='ignored')
    _text(physics, 'max_step_size', 0.004)
    _text(physics, 'real_time_factor', 1.0)
    for filename, name in _PLUGINS:
        ET.SubElement(world, 'plugin', filename=filename, name=name)
    sensors = ET.SubElement(
        world, 'plugin', filename='gz-sim-sensors-system', name='gz::sim::systems::Sensors')
    _text(sensors, 'render_engine', 'ogre2')

    scene = ET.SubElement(world, 'scene')
    _text(scene, 'ambient', '0.6 0.6 0.6 1')
    _text(scene, 'background', '0.75 0.80 0.85 1')
    # Shadows would add a rendering pass without changing any sensor reading.
    _text(scene, 'shadows', 'false')
    light = ET.SubElement(world, 'light', name='sun', type='directional')
    _text(light, 'cast_shadows', 'false')
    _text(light, 'pose', '0 0 10 0 0 0')
    _text(light, 'diffuse', '0.8 0.8 0.8 1')
    _text(light, 'direction', '-0.4 0.3 -0.9')

    _add_floor(world, scenario)
    _add_walls(world, scenario)
    for shelf in scenario.shelves:
        _add_shelf(world, shelf)
    for obstacle in scenario.obstacles:
        link = _static_model(world, obstacle.id, obstacle.x, obstacle.y, obstacle.yaw)
        size = (obstacle.length, obstacle.width, obstacle.height)
        _box(link, 'body', size, (0, 0, obstacle.height / 2), OBSTACLE, collides=True)
    for areas, color in (
        (scenario.pickup_stations, PICKUP),
        (scenario.delivery_stations, DELIVERY),
        (scenario.charging_stations, CHARGING),
        (scenario.restricted_zones, RESTRICTED),
    ):
        for area in areas:
            _add_floor_marking(world, area, color)

    ET.indent(sdf)
    return '<?xml version="1.0"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n'


def _text(parent: ET.Element, tag: str, value: object) -> ET.Element:
    element = ET.SubElement(parent, tag)
    element.text = str(value)
    return element


def _numbers(*values: float) -> str:
    return ' '.join(f'{value:.6g}' for value in values)


def _static_model(world: ET.Element, name: str, x: float, y: float, yaw: float) -> ET.Element:
    model = ET.SubElement(world, 'model', name=name)
    _text(model, 'static', 'true')
    _text(model, 'pose', _numbers(x, y, 0, 0, 0, yaw))
    return ET.SubElement(model, 'link', name='link')


def _box(
    link: ET.Element,
    name: str,
    size: tuple[float, float, float],
    position: tuple[float, float, float],
    color: tuple[float, float, float] | None,
    collides: bool,
) -> None:
    """Add a box to a link; without a color it is collision-only."""
    tags = (['visual'] if color else []) + (['collision'] if collides else [])
    for tag in tags:
        # SDF requires names to be unique among all children of a link.
        element = ET.SubElement(link, tag, name=f'{name}_{tag}')
        _text(element, 'pose', _numbers(*position, 0, 0, 0))
        box = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
        _text(box, 'size', _numbers(*size))
        if tag == 'visual':
            material = ET.SubElement(element, 'material')
            _text(material, 'ambient', _numbers(*color, 1))
            _text(material, 'diffuse', _numbers(*color, 1))


def _add_floor(world: ET.Element, scenario: Scenario) -> None:
    link = _static_model(world, 'floor', 0, 0, 0)
    size = (
        scenario.size_x + 2 * scenario.wall_thickness,
        scenario.size_y + 2 * scenario.wall_thickness,
        0.1,
    )
    _box(link, 'floor', size, (0, 0, -0.05), FLOOR, collides=True)


def _add_walls(world: ET.Element, scenario: Scenario) -> None:
    """Add four walls whose inner faces bound the size_x by size_y floor."""
    link = _static_model(world, 'walls', 0, 0, 0)
    thickness, height = scenario.wall_thickness, scenario.wall_height
    offset_x = (scenario.size_x + thickness) / 2
    offset_y = (scenario.size_y + thickness) / 2
    long_side = (scenario.size_x + 2 * thickness, thickness, height)
    short_side = (thickness, scenario.size_y, height)
    for name, size, x, y in (
        ('north', long_side, 0, offset_y),
        ('south', long_side, 0, -offset_y),
        ('east', short_side, offset_x, 0),
        ('west', short_side, -offset_x, 0),
    ):
        _box(link, name, size, (x, y, height / 2), WALL, collides=True)


def _add_shelf(world: ET.Element, shelf: Solid) -> None:
    """Add a storage rack: one collision box, and a visual base, frame, boards and cartons."""
    link = _static_model(world, shelf.id, shelf.x, shelf.y, shelf.yaw)
    length, width, height = shelf.length, shelf.width, shelf.height
    _box(link, 'body', (length, width, height), (0, 0, height / 2), None, collides=True)

    base = min(RACK_BASE_HEIGHT, height)
    _box(link, 'base', (length, width, base), (0, 0, base / 2), RACK_BASE, collides=False)
    if height <= 2 * base:
        return

    post = 0.06
    for index, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        position = (sx * (length - post) / 2, sy * (width - post) / 2, (base + height) / 2)
        _box(link, f'post_{index}', (post, post, height - base), position, RACK_FRAME, False)

    middle = (base + height) / 2
    _box(link, 'board', (length, width, 0.04), (0, 0, middle), RACK_FRAME, collides=False)
    carton = 0.6 * (height - base) / 2
    for level, bottom in enumerate((base, middle + 0.02)):
        size = (0.8 * length, 0.75 * width, carton)
        _box(link, f'cartons_{level}', size, (0, 0, bottom + carton / 2), CARTON, False)


def _add_floor_marking(world: ET.Element, area: Area, color: tuple[float, float, float]) -> None:
    link = _static_model(world, area.id, area.x, area.y, area.yaw)
    _box(link, 'marking', (area.length, area.width, 0.004), (0, 0, 0.002), color, collides=False)


def main() -> int:
    """Command line: write a scenario's world to a file or to standard output."""
    parser = argparse.ArgumentParser(description='Generate a Gazebo world from a scenario.')
    parser.add_argument('scenario', help='name of a shipped scenario, or path to a YAML file')
    parser.add_argument('-o', '--output', type=Path, help='output file (default: standard output)')
    args = parser.parse_args()
    try:
        world = generate_world(load_scenario(args.scenario))
    except ScenarioError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    if args.output:
        args.output.write_text(world, encoding='utf-8')
    else:
        print(world, end='')
    return 0


if __name__ == '__main__':
    sys.exit(main())
