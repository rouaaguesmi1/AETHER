"""Shared base for tests that observe a running simulation from outside."""

import math
import time
import unittest

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

STREAMS = {
    'odom': Odometry,
    'ground_truth/odom': Odometry,
    'scan': LaserScan,
    'imu': Imu,
    'joint_states': JointState,
    'diagnostics': DiagnosticArray,
}


def yaw_of(q):
    """Return the heading of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_of(odometry):
    """Return (x, y, yaw) of an odometry message."""
    pose = odometry.pose.pose
    return pose.position.x, pose.position.y, yaw_of(pose.orientation)


class SimulationTestCase(unittest.TestCase):
    """Collects every robot's latest messages. Subclasses set ROBOT_NAMES."""

    ROBOT_NAMES = ()

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'simulation_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.latest = {}
        cls.requests = {}
        for name in cls.ROBOT_NAMES:
            cls.requests[name] = cls.node.create_publisher(Twist, f'/{name}/cmd_vel_request', 1)
            for stream, message_type in STREAMS.items():
                cls.node.create_subscription(
                    message_type, f'/{name}/{stream}',
                    lambda message, key=(name, stream): cls.latest.__setitem__(key, message),
                    qos_profile_sensor_data)
        cls.tf = Buffer(node=cls.node)
        cls.listener = TransformListener(cls.tf, cls.node)
        expected = {(name, stream) for name in cls.ROBOT_NAMES for stream in STREAMS}
        cls.wait(
            lambda: expected <= cls.latest.keys(), 120,
            lambda: f'no data on: {sorted(expected - cls.latest.keys())}')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def wait(cls, condition, timeout, explain=lambda: 'timed out'):
        """Process messages until the condition holds, for at most timeout real seconds."""
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise AssertionError(explain())
            rclpy.spin_once(cls.node, timeout_sec=0.1)

    def sim_time(self):
        """Return the simulated time that every robot has reached."""
        stamps = [self.latest[n, 'ground_truth/odom'].header.stamp for n in self.ROBOT_NAMES]
        return min(stamp.sec + stamp.nanosec * 1e-9 for stamp in stamps)

    def true_pose(self, name):
        return pose_of(self.latest[name, 'ground_truth/odom'])

    def true_poses(self):
        return {name: self.true_pose(name) for name in self.ROBOT_NAMES}

    def gate(self, name):
        """Return the velocity gate's state and its values."""
        status = self.latest[name, 'diagnostics'].status[0]
        return status.message, {pair.key: float(pair.value) for pair in status.values}

    def drive(self, commands, duration, settle=1.5, until=lambda: False):
        """Request (linear, angular) velocities for some simulated time, then stop."""
        end = self.sim_time() + duration
        deadline = time.monotonic() + 30 + 20 * duration
        while self.sim_time() < end and not until():
            self.assertLess(time.monotonic(), deadline, 'simulation stalled')
            for name, (linear, angular) in commands.items():
                message = Twist()
                message.linear.x, message.angular.z = float(linear), float(angular)
                self.requests[name].publish(message)
            next_request = time.monotonic() + 0.05
            while time.monotonic() < next_request:
                rclpy.spin_once(self.node, timeout_sec=0.01)
        for name in commands:
            self.requests[name].publish(Twist())
        self.run_for(settle)

    def run_for(self, duration):
        """Let some simulated time pass without commanding anything."""
        end = self.sim_time() + duration
        self.wait(
            lambda: self.sim_time() >= end, 30 + 20 * duration, lambda: 'simulation stalled')
