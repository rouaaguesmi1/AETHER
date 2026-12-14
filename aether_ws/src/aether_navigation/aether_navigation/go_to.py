"""Send one robot to a station or position.

    ros2 run aether_navigation go_to robot_1 delivery_2
    ros2 run aether_navigation go_to robot_1 0.3 1.5
"""

import argparse
import sys

from action_msgs.msg import GoalStatus
from aether_core.scenario import load_scenario
from aether_navigation.stations import goal_message, station_pose
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args


def main():
    parser = argparse.ArgumentParser(description='Send one robot to a station or position.')
    parser.add_argument('robot')
    parser.add_argument('target', nargs='+', help='station id, or x y [yaw]')
    parser.add_argument('--scenario', default='simple')
    # Negative coordinates must not be mistaken for options.
    args, extra = parser.parse_known_args(remove_ros_args(sys.argv)[1:])
    target = args.target + extra

    stations = {station.id: station for station in load_scenario(args.scenario).stations}
    if len(target) == 1 and target[0] in stations:
        pose = station_pose(stations[target[0]])
    else:
        try:
            numbers = [float(value) for value in target]
        except ValueError:
            numbers = []
        if len(numbers) not in (2, 3):
            parser.error(f"expected x y [yaw] or a station: {', '.join(stations)}")
        pose = (*numbers, 0.0)[:3]

    # Keep ROS 2 alive on Ctrl+C: the cancel request still has to be sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('go_to')
    client = ActionClient(node, NavigateToPose, f'/{args.robot}/navigate_to_pose')
    succeeded = False
    handle = None
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            print(f'{args.robot} does not offer navigation. Is the fleet running?')
            return 1
        request = client.send_goal_async(NavigateToPose.Goal(pose=goal_message(*pose)))
        rclpy.spin_until_future_complete(node, request)
        handle = request.result()
        if not handle.accepted:
            print('The goal was rejected. Navigation may still be starting.')
            return 1
        print(f'{args.robot} is on its way. Ctrl+C cancels.')
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result)
        succeeded = result.result().status == GoalStatus.STATUS_SUCCEEDED
        print('Arrived.' if succeeded else f'Failed: {result.result().result.error_msg}')
    except KeyboardInterrupt:
        if handle is not None:
            rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=5.0)
            print('Cancelled.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if succeeded else 1


if __name__ == '__main__':
    sys.exit(main())
