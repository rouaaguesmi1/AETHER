import copy

from aether_core.scenario import (
    available_scenarios, load_scenario, MAX_ROBOTS, parse_scenario, ScenarioError)
import pytest

BASE = {
    'name': 'test',
    'description': 'test warehouse',
    'warehouse': {'size_x': 10, 'size_y': 8, 'wall_height': 1, 'wall_thickness': 0.1},
    'shelves': [{'id': 'shelf', 'x': 0, 'y': 0, 'length': 2, 'width': 1, 'height': 1}],
    'pickup_stations': [{'id': 'pickup', 'x': 3, 'y': 0, 'length': 1, 'width': 1}],
    'robots': [{'id': 'robot_1', 'x': -3, 'y': 0}],
}


def changed(**sections):
    data = copy.deepcopy(BASE)
    data.update(sections)
    return data


def robot(identifier, x, y, **extra):
    return {'id': identifier, 'x': x, 'y': y, **extra}


@pytest.mark.parametrize('name', available_scenarios())
def test_shipped_scenarios_are_valid(name):
    assert load_scenario(name).name == name


def test_scenario_a_meets_its_specification():
    scenario = load_scenario('simple')
    assert len(scenario.robots) == 3
    assert scenario.pickup_stations
    assert scenario.delivery_stations
    assert scenario.charging_stations
    assert scenario.restricted_zones


def test_values_are_parsed():
    scenario = parse_scenario(changed(robots=[robot('robot_1', -3, 1, yaw=1.5)]))
    assert scenario.size_x == 10.0
    assert scenario.robots[0].yaw == 1.5
    assert scenario.shelves[0].yaw == 0.0
    assert scenario.charging_stations == ()


@pytest.mark.parametrize('sections, message', [
    ({'robots': []}, 'at least one robot'),
    ({'robots': [robot('Robot 1', -3, 0)]}, 'id must be'),
    ({'robots': [robot('robot_1', -3, 0, speed=2)]}, 'unknown key'),
    ({'robots': [robot('robot_1', '-3', 0)]}, 'finite number'),
    ({'robots': [robot('robot_1', float('nan'), 0)]}, 'finite number'),
    ({'robots': [robot('robot_1', 4.9, 3)]}, 'outside the warehouse'),
    ({'robots': [robot('robot_1', -1.3, 0)]}, "too close to 'shelf'"),
    ({'robots': [robot('robot_1', -3, 0), robot('robot_2', -3, 0.5)]}, "too close to 'robot_2'"),
    ({'robots': [robot('robot_1', -3, 0), robot('robot_1', -3, 2)]}, 'duplicate id'),
    ({'robots': [robot(f'r{i}', 0, 0) for i in range(MAX_ROBOTS + 1)]}, 'at most'),
    ({'pickup_stations': [{'id': 'p', 'x': 1, 'y': 0, 'length': 1, 'width': 1}]}, 'blocked by'),
    ({'shelves': [{'id': 's', 'x': 0, 'y': 0, 'length': 0, 'width': 1, 'height': 1}]}, 'positive'),
    ({'shelfs': []}, 'unknown key'),
    ({'warehouse': None}, 'expected a mapping'),
])
def test_invalid_scenarios_are_rejected(sections, message):
    with pytest.raises(ScenarioError, match=message):
        parse_scenario(changed(**sections))


def test_unknown_scenario_lists_the_available_ones():
    with pytest.raises(ScenarioError, match='simple'):
        load_scenario('does_not_exist')


def test_scenario_can_be_loaded_from_a_path(tmp_path):
    path = tmp_path / 'custom.yaml'
    path.write_text(
        'name: custom\ndescription: d\n'
        'warehouse: {size_x: 5, size_y: 5, wall_height: 1, wall_thickness: 0.1}\n'
        'robots: [{id: solo, x: 0, y: 0}]\n')
    assert load_scenario(path).robots[0].id == 'solo'
