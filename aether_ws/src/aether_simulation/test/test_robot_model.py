"""Check the robot model after the same conversion Gazebo applies when spawning it."""

from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from aether_core.scenario import ROBOT_LENGTH, ROBOT_WIDTH
from ament_index_python.packages import get_package_share_directory
import pytest
import xacro

MODEL = Path(get_package_share_directory('aether_description')) / 'urdf/aether_robot.urdf.xacro'


def urdf(name, index):
    return xacro.process_file(str(MODEL), mappings={'name': name, 'index': str(index)}).toxml()


def as_sdf(name, index, directory):
    path = directory / f'{name}.urdf'
    path.write_text(urdf(name, index), encoding='utf-8')
    result = subprocess.run(
        ['gz', 'sdf', '--print', str(path)], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
    return ET.fromstring(result.stdout[result.stdout.index('<sdf'):])


def test_all_gazebo_topics_and_frames_belong_to_the_robot(tmp_path):
    root = as_sdf('robot_7', 6, tmp_path)
    tags = {
        'topic', 'odom_topic', 'tf_topic', 'frame_id', 'child_frame_id', 'gz_frame_id',
        'robot_base_frame'}
    values = [element.text.strip() for element in root.iter() if element.tag in tags]
    assert len(values) >= 10
    assert all(value.lstrip('/').startswith('robot_7/') for value in values), values


def test_lidar_ignores_only_its_own_robot(tmp_path):
    flags, masks = {}, {}
    for index in (0, 1, 27):
        root = as_sdf(f'robot_{index}', index, tmp_path)
        visuals = list(root.iter('visual'))
        assert len(visuals) >= 7
        flags[index] = {int(v.findtext('visibility_flags', '-1')) for v in visuals}
        masks[index] = int(root.find('.//visibility_mask').text)
    for observer, mask in masks.items():
        for observed, bits in flags.items():
            visible = {bool(mask & bit) for bit in bits}
            assert visible == {observer != observed}


def test_wheels_grip_and_casters_slide(tmp_path):
    root = as_sdf('robot_1', 0, tmp_path)
    friction = {
        collision.get('name'): float(collision.findtext('surface/friction/ode/mu', 'nan'))
        for collision in root.iter('collision')}
    casters = [mu for name, mu in friction.items() if 'caster' in name]
    wheels = [mu for name, mu in friction.items() if 'wheel' in name]
    assert casters == [0.0, 0.0], friction
    assert wheels == [1.0, 1.0], friction


def test_scenario_footprint_matches_the_model():
    root = ET.fromstring(urdf('robot_1', 0))
    chassis = root.find(".//link[@name='base_link']/collision//box")
    wheel_width = float(root.find(".//link[@name='left_wheel_link']//cylinder").get('length'))
    wheel_y = {
        joint.get('name'): float(joint.find('origin').get('xyz').split()[1])
        for joint in root.iter('joint') if joint.get('type') == 'continuous'}
    width = wheel_y['left_wheel_joint'] - wheel_y['right_wheel_joint'] + wheel_width
    assert float(chassis.get('size').split()[0]) == pytest.approx(ROBOT_LENGTH)
    assert width == pytest.approx(ROBOT_WIDTH)
