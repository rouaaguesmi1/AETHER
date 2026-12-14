"""System test: start the real simulation with three robots and check it from outside.

Expected values come from the scenario file and from the physics engine's ground
truth, never from the robots' own estimates.
"""

import math
from pathlib import Path

from aether_bringup.testing import pose_of, SimulationTestCase, STREAMS
from aether_core.scenario import load_scenario, ROBOT_WIDTH
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
from rclpy.time import Time

SCENARIO = load_scenario('simple')
ROBOTS = {robot.id: robot for robot in SCENARIO.robots}


@pytest.mark.launch_test
def generate_test_description():
    launch_file = (
        Path(get_package_share_directory('aether_bringup')) / 'launch/multi_robot.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)),
            launch_arguments={'gui': 'false', 'rviz': 'false', 'demo': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMultiRobot(SimulationTestCase):

    ROBOT_NAMES = tuple(ROBOTS)

    def test_1_robots_start_where_the_scenario_says(self):
        self.run_for(1.0)
        for name, pose in self.true_poses().items():
            start = ROBOTS[name]
            for actual, wanted in zip(pose, (start.x, start.y, start.yaw)):
                self.assertAlmostEqual(actual, wanted, delta=0.02, msg=name)

    def test_2_every_message_carries_its_own_robots_frames(self):
        for (name, stream), message in self.latest.items():
            if stream == 'ground_truth/odom':
                self.assertEqual(message.header.frame_id, 'map')
            elif stream not in ('joint_states', 'diagnostics'):
                self.assertTrue(message.header.frame_id.startswith(f'{name}/'), (name, stream))
            if 'odom' in stream:
                self.assertEqual(message.child_frame_id, f'{name}/base_footprint')

    def test_3_no_topic_is_shared_between_robots(self):
        for name in ROBOTS:
            for stream in STREAMS:
                publishers = self.node.get_publishers_info_by_topic(f'/{name}/{stream}')
                self.assertEqual(len(publishers), 1, f'/{name}/{stream}')
                self.assertEqual(publishers[0].node_namespace, f'/{name}')
        for topic in ('/tf', '/tf_static'):
            publishers = self.node.get_publishers_info_by_topic(topic)
            self.assertEqual([p.node_name for p in publishers], ['tf_aggregator'], topic)

    def test_4_one_tf_tree_contains_every_robot(self):
        for name, start in ROBOTS.items():
            for link, height in (('lidar_link', 0.2075), ('left_wheel_link', 0.08)):
                frame = f'{name}/{link}'
                self.wait(
                    lambda: self.tf.can_transform('map', frame, Time()), 20,
                    lambda: f'no transform from map to {frame}')
                position = self.tf.lookup_transform('map', frame, Time()).transform.translation
                side = 0.20 if link == 'left_wheel_link' else 0.0
                self.assertAlmostEqual(position.x, start.x, delta=0.03)
                self.assertAlmostEqual(position.y, start.y + side, delta=0.03)
                self.assertAlmostEqual(position.z, height, delta=0.01)

    def lidar_range(self, name, bearing):
        scan = self.latest[name, 'scan']
        index = round((bearing - scan.angle_min) / scan.angle_increment) % len(scan.ranges)
        return scan.ranges[index]

    def test_5_lidar_sees_walls_and_other_robots_but_not_itself(self):
        for name, start in ROBOTS.items():
            finite = [r for r in self.latest[name, 'scan'].ranges if math.isfinite(r)]
            self.assertGreater(len(finite), 300, name)
            self.assertGreater(min(finite), 1.0, f'{name} sees its own body')
            west_wall = start.x + SCENARIO.size_x / 2
            self.assertAlmostEqual(self.lidar_range(name, math.pi), west_wall, delta=0.06)

        # robot_2 is directly to the right of robot_1, which looks along +x.
        gap = ROBOTS['robot_1'].y - ROBOTS['robot_2'].y - ROBOT_WIDTH / 2
        self.assertAlmostEqual(self.lidar_range('robot_1', -math.pi / 2), gap, delta=0.05)

    def test_6_a_command_moves_only_its_own_robot(self):
        for name in ROBOTS:
            publishers = self.node.get_publishers_info_by_topic(f'/{name}/cmd_vel')
            self.assertEqual([p.node_name for p in publishers], ['velocity_gate'])
        before = self.true_poses()
        self.drive({'robot_2': (0.3, 0.0)}, duration=3.0)
        after = self.true_poses()
        self.assertGreater(after['robot_2'][0] - before['robot_2'][0], 0.7)
        for name in ('robot_1', 'robot_3'):
            moved = math.dist(before[name][:2], after[name][:2])
            self.assertLess(moved, 0.01, f'{name} moved {moved:.3f} m without a command')

    def test_7_robots_obey_different_commands_at_the_same_time(self):
        before = self.true_poses()
        self.drive(
            {'robot_1': (0.0, 0.5), 'robot_2': (-0.2, 0.0), 'robot_3': (0.0, -0.5)}, duration=2.0)
        after = self.true_poses()
        self.assertGreater(after['robot_1'][2] - before['robot_1'][2], 0.6)
        self.assertLess(after['robot_2'][0] - before['robot_2'][0], -0.2)
        self.assertLess(after['robot_3'][2] - before['robot_3'][2], -0.6)

    def test_8_wheel_odometry_agrees_with_ground_truth(self):
        # Several full turns: a wrong effective wheel separation shows up as a
        # heading error that grows with every turn, which short moves would hide.
        rate, duration = 1.2, 12.0
        self.drive({name: (0.0, rate) for name in ROBOTS}, duration)
        turned = rate * duration
        for name, start in ROBOTS.items():
            x, y, yaw = pose_of(self.latest[name, 'odom'])
            c, s = math.cos(start.yaw), math.sin(start.yaw)
            estimated = (start.x + c * x - s * y, start.y + s * x + c * y)
            true_x, true_y, true_yaw = self.true_poses()[name]
            self.assertLess(math.dist(estimated, (true_x, true_y)), 0.05, name)
            error = math.remainder(start.yaw + yaw - true_yaw, 2 * math.pi)
            self.assertLess(abs(error), 0.01 * turned, f'{name}: heading error {error:.3f} rad')
