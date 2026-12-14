"""Merge every robot's private transforms into the global /tf and /tf_static.

Each robot publishes on /<name>/tf and /<name>/tf_static. Fleet-wide tools such
as RViz can follow only one pair of topics, so this node republishes all of
them together. Frame names are already unique because robots prefix them.

Robots are found by looking for their topics, so ones spawned later are picked
up without a restart.
"""

import re

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

_ROBOT_TOPIC = re.compile(r'^/[^/]+/(tf|tf_static)$')
_LATCHED = DurabilityPolicy.TRANSIENT_LOCAL


class TfAggregator(Node):

    def __init__(self):
        super().__init__('tf_aggregator')
        self._dynamic = self.create_publisher(TFMessage, '/tf', QoSProfile(depth=100))
        self._static = self.create_publisher(
            TFMessage, '/tf_static', QoSProfile(depth=1, durability=_LATCHED))
        self._static_transforms = {}
        self._followed = set()
        self.create_timer(1.0, self._discover)

    def _discover(self):
        for topic, _ in self.get_topic_names_and_types():
            match = _ROBOT_TOPIC.match(topic)
            if not match or topic in self._followed:
                continue
            self._followed.add(topic)
            if match.group(1) == 'tf':
                self.create_subscription(
                    TFMessage, topic, self._dynamic.publish, QoSProfile(depth=100))
            else:
                self.create_subscription(
                    TFMessage, topic, self._on_static, QoSProfile(depth=10, durability=_LATCHED))
            self.get_logger().info(f'Following {topic}')

    def _on_static(self, message):
        # A late subscriber receives only the last latched message, so each
        # message has to contain every static transform known so far.
        for transform in message.transforms:
            self._static_transforms[transform.child_frame_id] = transform
        self._static.publish(TFMessage(transforms=list(self._static_transforms.values())))


def main():
    rclpy.init()
    try:
        rclpy.spin(TfAggregator())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
