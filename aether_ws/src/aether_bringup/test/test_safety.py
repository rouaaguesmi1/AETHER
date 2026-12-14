"""System test of the velocity gate: one robot, real physics, a sudden obstacle."""

from pathlib import Path
import subprocess
import time

from aether_bringup.testing import SimulationTestCase
from aether_core.scenario import ROBOT_LENGTH
from aether_simulation.world_generator import WORLD_NAME
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest

SIZE = 0.4
BOX = f"""<?xml version="1.0"?>
<sdf version="1.10"><model name="sudden_box"><static>true</static><link name="link">
  <collision name="c"><geometry><box><size>{SIZE} {SIZE} {SIZE}</size></box></geometry></collision>
  <visual name="v"><geometry><box><size>{SIZE} {SIZE} {SIZE}</size></box></geometry></visual>
</link></model></sdf>"""

EMPTY_HALL = """
name: hall
description: A long empty hall with one robot
warehouse: {size_x: 14.0, size_y: 4.0, wall_height: 1.0, wall_thickness: 0.2}
robots:
  - {id: robot_1, x: -6.0, y: 0.0}
"""


@pytest.mark.launch_test
def generate_test_description():
    scenario = Path('/tmp/aether_test_hall.yaml')
    scenario.write_text(EMPTY_HALL, encoding='utf-8')
    launch_file = (
        Path(get_package_share_directory('aether_bringup')) / 'launch/multi_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)),
            launch_arguments={
                'scenario': str(scenario), 'gui': 'false', 'rviz': 'false', 'demo': 'false',
            }.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestVelocityGate(SimulationTestCase):

    ROBOT_NAMES = ('robot_1',)

    def speed(self):
        return self.latest['robot_1', 'ground_truth/odom'].twist.twist.linear.x

    def test_1_robot_stops_when_commands_stop(self):
        request = Twist()
        request.linear.x = 0.5
        deadline = time.monotonic() + 30
        while self.speed() < 0.45:
            self.assertLess(time.monotonic(), deadline, 'robot did not start')
            self.requests['robot_1'].publish(request)
            self.wait(lambda: True, 1)
            self.run_for(0.04)
        # No stop command: the controller simply goes silent.
        self.run_for(2.0)
        self.assertEqual(self.gate('robot_1')[0], 'REQUEST_TIMEOUT')
        self.assertLess(abs(self.speed()), 0.01)

    def test_2_full_speed_towards_a_sudden_obstacle(self):
        # The box appears when the robot is at full speed, about 1.2 m before it.
        box_x = self.true_pose('robot_1')[0] + 4.0
        trigger = box_x - SIZE / 2 - ROBOT_LENGTH / 2 - 1.2
        spawned = []

        def spawn_when_close():
            if not spawned and self.true_pose('robot_1')[0] > trigger - 0.9:
                spawned.append(subprocess.Popen([
                    'ros2', 'run', 'ros_gz_sim', 'create', '-world', WORLD_NAME,
                    '-name', 'sudden_box', '-string', BOX,
                    '-x', str(box_x), '-y', '0', '-z', str(SIZE / 2)]))
            return False

        self.drive({'robot_1': (1.0, 0.0)}, duration=7.0, until=spawn_when_close)
        self.assertTrue(spawned, 'robot never came close')
        self.assertEqual(spawned[0].wait(timeout=30), 0)

        gap = box_x - SIZE / 2 - ROBOT_LENGTH / 2 - self.true_pose('robot_1')[0]
        _, values = self.gate('robot_1')
        print(f'stopped {gap:.3f} m before the box')
        self.assertEqual(values['collisions'], 0)
        self.assertGreater(gap, 0.04)
        self.assertLess(gap, 0.30, 'the gate stopped the robot needlessly early')

    def test_3_blocked_robot_can_back_away(self):
        before = self.true_pose('robot_1')[0]
        self.drive({'robot_1': (-0.3, 0.0)}, duration=2.0)
        self.assertLess(self.true_pose('robot_1')[0], before - 0.4)

    def test_4_bumper_reports_a_collision(self):
        # Bypass the gate, as a broken gate would, to prove collisions are noticed.
        bypass = self.node.create_publisher(Twist, '/robot_1/cmd_vel', 10)
        push = Twist()
        push.linear.x = 0.6
        deadline = time.monotonic() + 60
        while self.gate('robot_1')[1]['collisions'] == 0:
            self.assertLess(time.monotonic(), deadline, 'no collision reported')
            for _ in range(20):
                bypass.publish(push)
            self.wait(lambda: True, 1)
            self.run_for(0.04)
        self.assertEqual(self.gate('robot_1')[1]['collisions'], 1)
