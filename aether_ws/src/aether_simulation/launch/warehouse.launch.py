"""Start Gazebo Harmonic with the warehouse of a scenario, without robots."""

from pathlib import Path
import tempfile

from aether_core.scenario import load_scenario
from aether_simulation.world_generator import generate_world
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_gazebo(context):
    scenario = load_scenario(LaunchConfiguration('scenario').perform(context))
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'

    world = Path(tempfile.mkdtemp(prefix='aether_')) / f'{scenario.name}.sdf'
    world.write_text(generate_world(scenario), encoding='utf-8')

    # -r starts the simulation running; -s runs the server alone.
    if gui:
        share = Path(get_package_share_directory('aether_simulation'))
        options = ['--gui-config', str(share / 'config' / 'gui.config')]
    else:
        options = ['-s', '--headless-rendering']

    return [
        # Not ros_gz_sim's gz_sim.launch.py: that runs Gazebo inside a shell,
        # which swallows the interrupt signal and leaves the server running.
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '-v', '2', *options, str(world), '--force-version', '8'],
            name='gazebo',
            output='screen',
            # With a window open, Gazebo allows itself 5 s each for the GUI and the server.
            sigterm_timeout='12',
            on_exit=Shutdown(reason='Gazebo has exited'),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='simple',
            description='Name of a shipped scenario, or path to a scenario YAML file'),
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Open the Gazebo window'),
        OpaqueFunction(function=start_gazebo),
    ])
