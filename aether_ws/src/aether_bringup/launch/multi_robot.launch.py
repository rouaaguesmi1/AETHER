"""Start a warehouse with its whole robot fleet.

    ros2 launch aether_bringup multi_robot.launch.py
"""

from pathlib import Path
import tempfile

from aether_bringup.rviz_config import build_rviz_config
from aether_core.scenario import load_scenario
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_fleet(context):
    def enabled(name):
        return LaunchConfiguration(name).perform(context) == 'true'

    scenario_name = LaunchConfiguration('scenario').perform(context)
    robots = load_scenario(scenario_name).robots
    launch_dir = Path(get_package_share_directory('aether_simulation')) / 'launch'

    def include(file_name, **arguments):
        # The group gives each include its own scope, so robots cannot inherit
        # one another's launch arguments.
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / file_name)),
            launch_arguments=arguments.items())])

    actions = [
        include(
            'warehouse.launch.py',
            scenario=scenario_name, gui=LaunchConfiguration('gui').perform(context)),
        Node(
            package='aether_bringup',
            executable='tf_aggregator',
            output='screen',
        ),
    ]
    for index, robot in enumerate(robots):
        actions.append(include(
            'spawn_robot.launch.py', name=robot.id, index=str(index),
            x=str(robot.x), y=str(robot.y), yaw=str(robot.yaw),
            localised=LaunchConfiguration('localised').perform(context)))
        if enabled('demo'):
            actions.append(Node(
                package='aether_bringup',
                executable='square_driver',
                namespace=robot.id,
                # Different speeds make it visible that nothing is shared.
                parameters=[{'speed': 0.3 + 0.1 * (index % 3)}],
                output='screen',
            ))
    if enabled('rviz'):
        config = Path(tempfile.mkdtemp(prefix='aether_')) / 'fleet.rviz'
        config.write_text(build_rviz_config([robot.id for robot in robots]), encoding='utf-8')
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(config)],
            parameters=[{'use_sim_time': True}],
            output='screen',
            # RViz can hang while closing. It has nothing to save, so do not wait long.
            sigterm_timeout='2',
            sigkill_timeout='2',
        ))
    return actions


def generate_launch_description():
    switch = {'choices': ['true', 'false']}
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='simple',
            description='Name of a shipped scenario, or path to a scenario YAML file'),
        DeclareLaunchArgument(
            'gui', default_value='true', description='Open the Gazebo window', **switch),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz2', **switch),
        DeclareLaunchArgument(
            'demo', default_value='true',
            description='Drive every robot around a small square', **switch),
        DeclareLaunchArgument(
            'localised', default_value='false',
            description='Whether localisation is launched separately', **switch),
        OpaqueFunction(function=start_fleet),
    ])
