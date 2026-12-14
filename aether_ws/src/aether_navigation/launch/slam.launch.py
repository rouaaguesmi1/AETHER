"""Build a map with one robot's LiDAR and odometry while it drives around."""

from aether_navigation.parameters import robot_parameters
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def start_slam(context):
    robot = LaunchConfiguration('name').perform(context)
    parameters = robot_parameters('slam.yaml', robot)
    return [
        LifecycleNode(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace=robot,
            parameters=[parameters],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('/map', 'slam/map'),
                ('/map_metadata', 'slam/map_metadata'),
            ],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_slam',
            namespace=robot,
            parameters=[parameters],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', description='Name of the robot that maps'),
        OpaqueFunction(function=start_slam),
    ])
