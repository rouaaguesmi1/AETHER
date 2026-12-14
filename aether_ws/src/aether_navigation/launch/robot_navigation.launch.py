"""Run localisation and Nav2 for one robot, inside its namespace.

All of one robot's servers share a process, which saves memory. The lifecycle
manager that watches them is separate, so it notices if that process dies.
"""

from pathlib import Path

from aether_navigation.parameters import robot_parameters
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

SERVERS = (
    ('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl'),
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server'),
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
)


def start_navigation(context):
    robot = LaunchConfiguration('name').perform(context)
    start = {
        key: float(LaunchConfiguration(key).perform(context)) for key in ('x', 'y', 'yaw')}
    behavior_tree = (
        Path(get_package_share_directory('aether_navigation')) / 'config/navigate_to_pose.xml')
    parameters = robot_parameters('navigation.yaml', robot, {
        'amcl': {'initial_pose': {**start, 'z': 0.0}},
        'bt_navigator': {'default_nav_to_pose_bt_xml': str(behavior_tree)},
    })
    remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
        # Nothing but the velocity gate may command the wheels.
        ('cmd_vel', 'cmd_vel_request'),
    ]
    servers = ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container_isolated',
        name='navigation',
        namespace=robot,
        # The costmaps are created inside other nodes and read their
        # parameters and remappings from the process, not from the component.
        parameters=[parameters],
        remappings=remappings,
        composable_node_descriptions=[
            ComposableNode(
                package=package, plugin=plugin, name=name, namespace=robot,
                parameters=[parameters], remappings=remappings)
            for package, plugin, name in SERVERS],
        output='screen',
        # Nav2 can hang while closing. It has nothing to save, so do not wait long.
        sigterm_timeout='3',
        sigkill_timeout='3',
    )
    manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        namespace=robot,
        parameters=[parameters],
        output='screen',
    )
    return [servers, manager]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', description='Robot name'),
        DeclareLaunchArgument('x', description='Start position on the map (m)'),
        DeclareLaunchArgument('y', description='Start position on the map (m)'),
        DeclareLaunchArgument('yaw', description='Start heading (rad)'),
        OpaqueFunction(function=start_navigation),
    ])
