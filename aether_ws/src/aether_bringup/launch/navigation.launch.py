"""Start a warehouse in which every robot navigates by itself.

    ros2 launch aether_bringup navigation.launch.py

By default the robots keep driving between stations. With tour:=false they
wait for goals, for example from:

    ros2 run aether_navigation go_to robot_1 delivery_2
"""

from pathlib import Path

from aether_core.scenario import load_scenario
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    def include(package, file_name, **arguments):
        path = Path(get_package_share_directory(package)) / 'launch' / file_name
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())])

    scenario = load_scenario(argument('scenario'))
    actions = [
        include(
            'aether_bringup', 'multi_robot.launch.py',
            scenario=argument('scenario'), gui=argument('gui'), rviz=argument('rviz'),
            demo='false', localised='true'),
        include('aether_navigation', 'maps.launch.py', scenario=argument('scenario')),
    ]
    for robot in scenario.robots:
        actions.append(include(
            'aether_navigation', 'robot_navigation.launch.py',
            name=robot.id, x=str(robot.x), y=str(robot.y), yaw=str(robot.yaw)))
    if argument('slam'):
        if argument('slam') not in {robot.id for robot in scenario.robots}:
            raise ValueError(f"slam: no robot named '{argument('slam')}' in this scenario")
        actions.append(include('aether_navigation', 'slam.launch.py', name=argument('slam')))
    if argument('tour') == 'true':
        tour = Node(
            package='aether_navigation',
            executable='station_tour',
            parameters=[{
                'use_sim_time': True,
                'scenario': argument('scenario'),
                'seed': int(argument('seed')),
                'goals_per_robot': int(argument('goals_per_robot')),
                'output': argument('output'),
            }],
            output='screen',
        )
        actions.append(tour)
        if argument('exit_after_tour') == 'true':
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=tour, on_exit=[EmitEvent(event=Shutdown(reason='tour finished'))])))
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
            'tour', default_value='true',
            description='Send the robots back and forth between stations', **switch),
        DeclareLaunchArgument('seed', default_value='1', description='Random seed of the tour'),
        DeclareLaunchArgument(
            'goals_per_robot', default_value='0', description='Goals per robot; 0 is endless'),
        DeclareLaunchArgument(
            'output', default_value='', description='JSON file for the results of the tour'),
        DeclareLaunchArgument(
            'exit_after_tour', default_value='false',
            description='Stop everything once the tour is finished', **switch),
        DeclareLaunchArgument(
            'slam', default_value='', description='Robot that builds a map while driving'),
        OpaqueFunction(function=start),
    ])
