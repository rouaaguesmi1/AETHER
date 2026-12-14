import math
import random

from aether_core.occupancy import rasterize
from aether_core.scenario import load_scenario
from aether_navigation.parameters import robot_parameters
from aether_navigation.slam_report import compare, surface_points
from aether_navigation.stations import choose_station, station_pose
import numpy as np
import pytest
import yaml

SCENARIO = load_scenario('simple')


def test_parameters_belong_to_one_robot_only():
    path = robot_parameters(
        'navigation.yaml', 'robot_9', {'amcl': {'initial_pose': {'x': 1.0}}})
    with open(path, encoding='utf-8') as file:
        text = file.read()
    parameters = yaml.safe_load(text)
    assert list(parameters) == ['robot_9']
    assert 'ROBOT' not in text
    assert '&id' not in text and '*id' not in text  # ROS 2 cannot read YAML aliases
    nodes = parameters['robot_9']
    assert nodes['amcl']['ros__parameters']['initial_pose'] == {'x': 1.0}
    costmap = nodes['local_costmap']['local_costmap']['ros__parameters']
    assert costmap['use_sim_time'] is True
    assert costmap['obstacle_layer']['scan']['topic'] == '/robot_9/scan'


def test_trips_alternate_between_free_pickups_and_deliveries():
    rng = random.Random(1)
    pickups = {station.id for station in SCENARIO.pickup_stations}
    deliveries = {station.id for station in SCENARIO.delivery_stations}
    for _ in range(20):
        assert choose_station(SCENARIO, 0, {'pickup_1', 'pickup_3'}, rng).id == 'pickup_2'
        assert choose_station(SCENARIO, 3, pickups, rng).id in deliveries
    assert choose_station(SCENARIO, 0, pickups, rng) is None


def test_robots_face_the_wall_at_a_station():
    assert station_pose(SCENARIO.pickup_stations[0])[2] == pytest.approx(math.pi)
    assert station_pose(SCENARIO.delivery_stations[0])[2] == pytest.approx(0.0)


def test_map_comparison_notices_errors():
    truth = rasterize(SCENARIO)
    surface = surface_points(truth)
    assert compare(surface, truth, 0.1) == {'accuracy': 1.0, 'coverage': 1.0}

    shifted = compare(surface + np.array([0.3, 0.3]), truth, 0.1)
    assert shifted['accuracy'] < 0.5

    left_half = compare(surface[surface[:, 0] < 0], truth, 0.1)
    assert left_half['accuracy'] == 1.0
    assert left_half['coverage'] == pytest.approx(0.5, abs=0.1)
