"""Warehouse scenarios: the single description every AETHER component is built from.

A scenario is a YAML file. Loading one validates it completely, so code that
receives a Scenario never has to re-check it. Coordinates are in metres in the
``map`` frame, whose origin is the centre of the warehouse floor.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
import math
from pathlib import Path
import re
from typing import Any

from aether_core.geometry import Rect
import yaml

SCENARIO_DIR = Path(__file__).parent / 'scenarios'

# Outer dimensions of the robot chassis and wheels, seen from above.
ROBOT_LENGTH = 0.50
ROBOT_WIDTH = 0.44

# Free space required around a robot's starting pose.
START_CLEARANCE = 0.10

# Each robot's LiDAR ignores its own body through one bit of Gazebo's visibility
# mask. Bits 28 and above are reserved by Gazebo.
MAX_ROBOTS = 28

# Names become ROS namespaces and TF prefixes, so they must be valid in both.
_NAME = re.compile(r'^[a-z][a-z0-9_]*$')


class ScenarioError(ValueError):
    """A scenario file is malformed or describes an impossible warehouse."""


@dataclass(frozen=True)
class Solid:
    """A box that blocks robots: a shelf or a static obstacle."""

    id: str
    x: float
    y: float
    length: float
    width: float
    height: float
    yaw: float = 0.0

    @property
    def footprint(self) -> Rect:
        return Rect(self.x, self.y, self.yaw, self.length, self.width)


@dataclass(frozen=True)
class Area:
    """A marked floor area that robots can drive over: a station or restricted zone."""

    id: str
    x: float
    y: float
    length: float
    width: float
    yaw: float = 0.0

    @property
    def footprint(self) -> Rect:
        return Rect(self.x, self.y, self.yaw, self.length, self.width)


@dataclass(frozen=True)
class RobotStart:
    """A robot and its starting pose."""

    id: str
    x: float
    y: float
    yaw: float = 0.0

    @property
    def footprint(self) -> Rect:
        return Rect(self.x, self.y, self.yaw, ROBOT_LENGTH, ROBOT_WIDTH)


@dataclass(frozen=True)
class Scenario:
    """A complete, validated warehouse."""

    name: str
    description: str
    size_x: float
    size_y: float
    wall_height: float
    wall_thickness: float
    shelves: tuple[Solid, ...]
    obstacles: tuple[Solid, ...]
    pickup_stations: tuple[Area, ...]
    delivery_stations: tuple[Area, ...]
    charging_stations: tuple[Area, ...]
    restricted_zones: tuple[Area, ...]
    robots: tuple[RobotStart, ...]

    @property
    def solids(self) -> tuple[Solid, ...]:
        return self.shelves + self.obstacles

    @property
    def stations(self) -> tuple[Area, ...]:
        return self.pickup_stations + self.delivery_stations + self.charging_stations


def available_scenarios() -> list[str]:
    """Return the names of the scenarios shipped with AETHER."""
    return sorted(path.stem for path in SCENARIO_DIR.glob('*.yaml'))


def load_scenario(name_or_path: str | Path) -> Scenario:
    """Load a shipped scenario by name, or any scenario file by path."""
    path = Path(name_or_path)
    if path.suffix not in ('.yaml', '.yml'):
        path = SCENARIO_DIR / f'{name_or_path}.yaml'
    if not path.is_file():
        raise ScenarioError(
            f"scenario '{name_or_path}' not found; available: {', '.join(available_scenarios())}")
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except yaml.YAMLError as error:
        raise ScenarioError(f'{path}: invalid YAML: {error}') from error
    return parse_scenario(data)


def parse_scenario(data: Any) -> Scenario:
    """Build and validate a Scenario from parsed YAML."""
    data = _mapping(data, 'scenario')
    lists = {
        'shelves': Solid,
        'obstacles': Solid,
        'pickup_stations': Area,
        'delivery_stations': Area,
        'charging_stations': Area,
        'restricted_zones': Area,
        'robots': RobotStart,
    }
    _reject_unknown(data, {'name', 'description', 'warehouse', *lists}, 'scenario')

    warehouse = _mapping(data.get('warehouse'), 'warehouse')
    size_keys = ('size_x', 'size_y', 'wall_height', 'wall_thickness')
    _reject_unknown(warehouse, set(size_keys), 'warehouse')
    sizes = {key: _number(warehouse, key, 'warehouse', positive=True) for key in size_keys}

    scenario = Scenario(
        name=_text(data, 'name'),
        description=_text(data, 'description'),
        **sizes,
        **{key: _items(data.get(key), key, cls) for key, cls in lists.items()},
    )
    _validate_layout(scenario)
    return scenario


def _mapping(value: Any, where: str) -> dict:
    if not isinstance(value, dict):
        raise ScenarioError(f'{where}: expected a mapping, got {type(value).__name__}')
    return value


def _reject_unknown(data: dict, allowed: set[str], where: str) -> None:
    unknown = sorted(str(key) for key in data if key not in allowed)
    if unknown:
        raise ScenarioError(f"{where}: unknown key(s): {', '.join(unknown)}")


def _text(data: dict, key: str) -> str:
    value = data.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ScenarioError(f"scenario: '{key}' must be a non-empty string")
    return value.strip()


def _number(data: dict, key: str, where: str, positive: bool) -> float:
    value = data.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ScenarioError(f"{where}: '{key}' must be a finite number, got {value!r}")
    if positive and value <= 0:
        raise ScenarioError(f"{where}: '{key}' must be positive, got {value}")
    return float(value)


def _items(value: Any, section: str, cls: type) -> tuple:
    if value is None:
        return ()
    if not isinstance(value, list):
        raise ScenarioError(f'{section}: expected a list')
    keys = [field.name for field in fields(cls)]
    items = []
    for position, entry in enumerate(value):
        entry = _mapping(entry, f'{section}[{position}]')
        identifier = entry.get('id')
        if not isinstance(identifier, str) or not _NAME.match(identifier):
            raise ScenarioError(
                f'{section}[{position}]: id must be lower-case letters, digits and underscores, '
                f'starting with a letter; got {identifier!r}')
        where = f"{section} '{identifier}'"
        _reject_unknown(entry, set(keys), where)
        numbers = {
            key: _number(entry, key, where, positive=key in ('length', 'width', 'height'))
            for key in keys if key != 'id' and (key != 'yaw' or 'yaw' in entry)
        }
        items.append(cls(id=identifier, **numbers))
    return tuple(items)


def _validate_layout(scenario: Scenario) -> None:
    if not scenario.robots:
        raise ScenarioError('robots: at least one robot is required')
    if len(scenario.robots) > MAX_ROBOTS:
        raise ScenarioError(f'robots: at most {MAX_ROBOTS} are supported')

    placed = [
        *scenario.solids, *scenario.stations, *scenario.restricted_zones, *scenario.robots]
    seen: set[str] = set()
    for item in placed:
        if item.id in seen:
            raise ScenarioError(f"duplicate id '{item.id}'")
        seen.add(item.id)
        for x, y in item.footprint.corners():
            if abs(x) > scenario.size_x / 2 + 1e-9 or abs(y) > scenario.size_y / 2 + 1e-9:
                raise ScenarioError(f"'{item.id}' extends outside the warehouse")

    for station in scenario.stations:
        for solid in scenario.solids:
            if station.footprint.overlaps(solid.footprint):
                raise ScenarioError(f"station '{station.id}' is blocked by '{solid.id}'")

    for index, robot in enumerate(scenario.robots):
        space = robot.footprint.inflated(START_CLEARANCE)
        for other in (*scenario.solids, *scenario.robots[index + 1:]):
            if space.overlaps(other.footprint):
                raise ScenarioError(f"robot '{robot.id}' starts too close to '{other.id}'")
