"""Spawn one robot, in its own namespace, into a running warehouse.

Can be included by another launch file or used by hand to add a robot to a
running simulation:

    ros2 launch aether_simulation spawn_robot.launch.py name:=robot_4 index:=3 x:=5.0 y:=5.0
"""

from pathlib import Path

from aether_core.scenario import MAX_ROBOTS
from aether_simulation.world_generator import WORLD_NAME
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

COLORS = ('0.10 0.45 0.80', '0.85 0.30 0.15', '0.15 0.60 0.35', '0.55 0.30 0.70', '0.90 0.65 0.10')


def spawn_robot(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    name = argument('name')
    index = int(argument('index'))
    if not 0 <= index < MAX_ROBOTS:
        raise ValueError(f'index must be from 0 to {MAX_ROBOTS - 1}, got {index}')
    x, y, yaw = (str(float(argument(key))) for key in ('x', 'y', 'yaw'))

    model = Path(get_package_share_directory('aether_description')) / 'urdf'
    urdf = xacro.process_file(
        str(model / 'aether_robot.urdf.xacro'),
        mappings={'name': name, 'index': str(index), 'color': COLORS[index % len(COLORS)]},
    ).toxml()

    tf_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    sim_time = {'use_sim_time': True}

    # In bridge arguments, '[' means Gazebo to ROS 2 and ']' means ROS 2 to Gazebo.
    bridged = [
        f'/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        f'/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        f'/{name}/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        f'/{name}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        f'/{name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        f'/{name}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        f'/{name}/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
        f'/{name}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
    ]
    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=name,
            parameters=[sim_time, {'robot_description': urdf, 'frame_prefix': f'{name}/'}],
            remappings=tf_remappings,
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gazebo_bridge',
            namespace=name,
            arguments=bridged,
            parameters=[sim_time],
            output='screen',
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawner',
            namespace=name,
            arguments=[
                '-world', WORLD_NAME, '-name', name, '-string', urdf,
                '-x', x, '-y', y, '-z', '0.01', '-Y', yaw,
            ],
            output='screen',
        ),
        Node(
            package='aether_safety',
            executable='velocity_gate_node',
            namespace=name,
            parameters=[sim_time],
            output='screen',
        ),
    ]
    if argument('localised') == 'false':
        # Wheel odometry starts at zero where the robot spawns, so this fixed
        # transform places it on the map as long as nothing else does.
        actions.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom',
            namespace=name,
            arguments=[
                '--x', x, '--y', y, '--yaw', yaw,
                '--frame-id', 'map', '--child-frame-id', f'{name}/odom',
            ],
            parameters=[sim_time],
            remappings=tf_remappings,
            output='screen',
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', description='Robot name: its namespace and frame prefix'),
        DeclareLaunchArgument(
            'index', description='Number that is unique in the fleet, starting at 0'),
        DeclareLaunchArgument('x', default_value='0.0', description='Start position (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Start position (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Start heading (rad)'),
        DeclareLaunchArgument(
            'localised', default_value='false', choices=['true', 'false'],
            description='Whether another node provides the transform from map to odom'),
        OpaqueFunction(function=spawn_robot),
    ])
