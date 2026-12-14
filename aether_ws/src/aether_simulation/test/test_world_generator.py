import shutil
import subprocess
import xml.etree.ElementTree as ET

from aether_core.scenario import available_scenarios, load_scenario
from aether_simulation.world_generator import generate_world
import pytest


def models(scenario_name='simple'):
    world = ET.fromstring(generate_world(load_scenario(scenario_name))).find('world')
    return {model.get('name'): model for model in world.iter('model')}


def test_every_scenario_item_is_in_the_world():
    scenario = load_scenario('simple')
    items = scenario.solids + scenario.stations + scenario.restricted_zones
    assert set(models()) == {'floor', 'walls'} | {item.id for item in items}


def test_solids_collide_with_the_planned_footprint():
    world = models()
    for solid in load_scenario('simple').solids:
        sizes = [size.text for size in world[solid.id].findall('.//collision//size')]
        assert len(sizes) == 1
        assert [float(v) for v in sizes[0].split()] == pytest.approx(
            [solid.length, solid.width, solid.height])
        pose = [float(v) for v in world[solid.id].find('pose').text.split()]
        assert pose == pytest.approx([solid.x, solid.y, 0, 0, 0, solid.yaw])


def test_robots_can_drive_over_floor_markings():
    scenario = load_scenario('simple')
    world = models()
    for area in scenario.stations + scenario.restricted_zones:
        assert world[area.id].find('.//collision') is None


def test_walls_enclose_exactly_the_floor_area():
    scenario = load_scenario('simple')
    inner = {}
    for wall in models()['walls'].iter('collision'):
        x, y = (float(v) for v in wall.find('pose').text.split()[:2])
        length, width = (float(v) for v in wall.find('.//size').text.split()[:2])
        inner[wall.get('name').removesuffix('_collision')] = abs(x) - length / 2 if x else abs(y) - width / 2
    assert inner['east'] == inner['west'] == pytest.approx(scenario.size_x / 2)
    assert inner['north'] == inner['south'] == pytest.approx(scenario.size_y / 2)


@pytest.mark.skipif(shutil.which('gz') is None, reason='Gazebo is not installed')
@pytest.mark.parametrize('name', available_scenarios())
def test_gazebo_accepts_the_world(name, tmp_path):
    path = tmp_path / 'world.sdf'
    path.write_text(generate_world(load_scenario(name)), encoding='utf-8')
    result = subprocess.run(
        ['gz', 'sdf', '--check', str(path)], capture_output=True, text=True, timeout=60)
    assert 'Valid' in result.stdout, result.stdout + result.stderr
