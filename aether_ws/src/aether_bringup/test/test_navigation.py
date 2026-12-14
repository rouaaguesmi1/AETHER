"""System test: three robots drive themselves between stations while one of them maps."""

import json
import math
from pathlib import Path
import subprocess

from aether_bringup.testing import SimulationTestCase
from aether_core.scenario import load_scenario
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest

SCENARIO = load_scenario('simple')
RESULTS = Path('/tmp/aether_test_navigation.json')
GOALS = 3


@pytest.mark.launch_test
def generate_test_description():
    RESULTS.unlink(missing_ok=True)
    launch_file = (
        Path(get_package_share_directory('aether_bringup')) / 'launch/navigation.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)),
            launch_arguments={
                'gui': 'false', 'rviz': 'false', 'slam': 'robot_1',
                'goals_per_robot': str(GOALS), 'output': str(RESULTS),
            }.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestNavigation(SimulationTestCase):

    ROBOT_NAMES = tuple(robot.id for robot in SCENARIO.robots)

    def in_restricted_zone(self):
        for name in self.ROBOT_NAMES:
            x, y, _ = self.true_pose(name)
            for zone in SCENARIO.restricted_zones:
                if abs(x - zone.x) < zone.length / 2 and abs(y - zone.y) < zone.width / 2:
                    return True
        return False

    def test_1_every_goal_is_reached_without_collision(self):
        violations = []

        def finished():
            if self.in_restricted_zone():
                violations.append(self.true_poses())
            return RESULTS.exists() and RESULTS.read_text().endswith('}\n')

        self.wait(finished, 420, lambda: 'the tour did not finish')
        results = json.loads(RESULTS.read_text())
        self.assertEqual(
            results['outcomes'], {'reached': GOALS * len(self.ROBOT_NAMES)}, results)
        self.assertEqual(results['collisions'], 0)
        self.assertEqual(violations, [], 'a robot entered a restricted zone')
        for trip in results['trips']:
            self.assertLess(trip['position_error'], 0.25, trip)
            self.assertLess(trip['localisation_error'], 0.12, trip)

    def test_2_the_slam_map_matches_the_warehouse(self):
        output = subprocess.run(
            ['ros2', 'run', 'aether_navigation', 'slam_report', 'robot_1'],
            capture_output=True, text=True, timeout=60)
        self.assertEqual(output.returncode, 0, output.stderr)
        report = json.loads(output.stdout)
        self.assertGreater(report['accuracy'], 0.90, report)
        self.assertGreater(report['coverage'], 0.80, report)

    def test_3_a_single_robot_can_be_sent_anywhere(self):
        target = (-5.0, 4.6)
        process = subprocess.Popen(
            ['ros2', 'run', 'aether_navigation', 'go_to', 'robot_2', *map(str, target)])
        self.wait(lambda: process.poll() is not None, 150, lambda: 'go_to did not finish')
        self.assertEqual(process.returncode, 0)
        self.assertLess(math.dist(self.true_pose('robot_2')[:2], target), 0.25)
