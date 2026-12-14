"""Serve a scenario's two maps to the whole fleet.

/map shows what a LiDAR can see and is for localisation. /planning_map also
blocks the restricted zones and is for path planning.
"""

from pathlib import Path
import tempfile

from aether_core.occupancy import rasterize, save_map
from aether_core.scenario import load_scenario
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def serve_maps(context):
    scenario = load_scenario(LaunchConfiguration('scenario').perform(context))
    directory = Path(tempfile.mkdtemp(prefix='aether_'))
    grids = {
        'map': rasterize(scenario),
        'planning_map': rasterize(scenario, block_restricted=True),
    }
    servers = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name=f'{topic}_server',
            parameters=[{
                'use_sim_time': True,
                'yaml_filename': str(
                    save_map(grid, directory, topic, surfaces_only=topic == 'map')),
                'topic_name': topic,
                'frame_id': 'map',
            }],
            output='screen',
        )
        for topic, grid in grids.items()]
    return [
        *servers,
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_maps',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'bond_timeout': 10.0,
                'node_names': [f'{topic}_server' for topic in grids],
            }],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='simple',
            description='Name of a shipped scenario, or path to a scenario YAML file'),
        OpaqueFunction(function=serve_maps),
    ])
