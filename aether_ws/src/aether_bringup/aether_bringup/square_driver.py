"""Drive one robot around a square, to demonstrate independent velocity control.

The node uses only relative topic names, so the namespace it is started in
decides which robot it controls. It steers by wheel odometry and does not look
at the LiDAR: it needs a clear area and is not a navigation system.
"""

import math
import signal

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


def wrap_angle(angle):
    """Return the equivalent angle between -pi and pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def square_corners(x, y, yaw, side):
    """Return the next corners of a left-handed square that starts and ends at (x, y)."""
    forward = (side * math.cos(yaw), side * math.sin(yaw))
    left = (-forward[1], forward[0])
    return [
        (x + forward[0], y + forward[1]),
        (x + forward[0] + left[0], y + forward[1] + left[1]),
        (x + left[0], y + left[1]),
        (x, y),
    ]


def steer(x, y, yaw, target, speed, turn_speed):
    """Return (linear, angular) velocity towards target: turn first, then drive."""
    dx, dy = target[0] - x, target[1] - y
    error = wrap_angle(math.atan2(dy, dx) - yaw)
    angular = max(-turn_speed, min(turn_speed, 2.0 * error))
    if abs(error) > 0.15:
        return 0.0, angular
    return min(speed, 0.8 * math.hypot(dx, dy) + 0.05), angular


class SquareDriver(Node):

    def __init__(self):
        super().__init__('square_driver')
        self._side = self.declare_parameter('side', 1.2).value
        self._speed = self.declare_parameter('speed', 0.4).value
        self._turn_speed = self.declare_parameter('turn_speed', 0.8).value
        self._corners = None
        self._next = 0
        self._command = self.create_publisher(Twist, 'cmd_vel_request', 10)
        self.create_subscription(Odometry, 'odom', self._on_odometry, 10)

    def _on_odometry(self, message):
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self._corners is None:
            self._corners = square_corners(position.x, position.y, yaw, self._side)
            self.get_logger().info(f'Driving a {self._side} m square')

        target = self._corners[self._next]
        if math.hypot(target[0] - position.x, target[1] - position.y) < 0.05:
            self._next = (self._next + 1) % len(self._corners)
            target = self._corners[self._next]

        command = Twist()
        command.linear.x, command.angular.z = steer(
            position.x, position.y, yaw, target, self._speed, self._turn_speed)
        self._command.publish(command)

    def stop(self):
        """Request zero velocity, rather than leaving it to the velocity gate's timeout."""
        self._command.publish(Twist())


def main():
    # The stop command must go out before ROS 2 shuts down, so this node handles
    # the termination signals itself instead of letting rclpy do it.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    running = True

    def finish(_signal, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, finish)
    signal.signal(signal.SIGTERM, finish)

    node = SquareDriver()
    while running:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
