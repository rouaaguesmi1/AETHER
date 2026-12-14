"""Keep every robot driving between pickup and delivery stations, and measure it.

With goals_per_robot set to 0 this is an endless demonstration. Otherwise it is
a trial: the node stops after that many goals per robot, prints a summary and
writes the results as JSON.

Every robot chooses its stations at random from its own seeded generator and
never heads for a station that another robot holds. That is the only
coordination here: routes are not planned together.

Positions are judged by the simulator's ground truth, not by the robots.
"""

from collections import defaultdict
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import random
import sys

from action_msgs.msg import GoalStatus
from aether_core.scenario import load_scenario
from aether_navigation.stations import choose_station, goal_message, station_pose
from diagnostic_msgs.msg import DiagnosticArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


@dataclass
class Trip:
    """One goal and what became of it."""

    robot: str
    station: str
    outcome: str             # reached, failed or timeout
    duration: float          # simulated seconds
    distance: float          # metres really driven
    position_error: float    # metres between the goal and the true position
    localisation_error: float | None  # metres between believed and true position


class Robot:
    """What the tour knows about one robot."""

    def __init__(self, name, client, seed):
        self.name = name
        self.client = client
        self.rng = random.Random(f'{seed}/{name}')
        self.trips_started = 0
        self.busy = False
        self.retry_at = 0.0
        self.station = None
        self.started = 0.0
        self.distance = 0.0
        self.position = None
        self.handle = None
        self.timed_out = False
        self.counters = {}


class StationTour(Node):

    def __init__(self):
        super().__init__('station_tour')
        self._scenario = load_scenario(self.declare_parameter('scenario', 'simple').value)
        seed = self.declare_parameter('seed', 1).value
        self._goals = self.declare_parameter('goals_per_robot', 0).value
        self._timeout = self.declare_parameter('goal_timeout', 180.0).value
        self._startup_timeout = self.declare_parameter('startup_timeout', 120.0).value
        self._output = self.declare_parameter('output', '').value
        names = self.declare_parameter(
            'robots', [robot.id for robot in self._scenario.robots]).value

        self.finished = False
        self.failed = False
        self._waiting_since = None
        self._seed = seed
        self._trips = []
        self._begin = None
        self._closest = math.inf
        self._tf = Buffer(node=self)
        self._listener = TransformListener(self._tf, self)
        self._robots = {}
        for name in names:
            client = ActionClient(self, NavigateToPose, f'/{name}/navigate_to_pose')
            robot = self._robots[name] = Robot(name, client, seed)
            self.create_subscription(
                Odometry, f'/{name}/ground_truth/odom',
                lambda message, robot=robot: self._on_position(robot, message), 5)
            self.create_subscription(
                DiagnosticArray, f'/{name}/diagnostics',
                lambda message, robot=robot: self._on_diagnostics(robot, message), 5)
        self.create_timer(0.2, self._update)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_position(self, robot, message):
        position = (message.pose.pose.position.x, message.pose.pose.position.y)
        if robot.position is not None:
            robot.distance += math.dist(robot.position, position)
        robot.position = position
        for other in self._robots.values():
            if other is not robot and other.position is not None:
                self._closest = min(self._closest, math.dist(other.position, position))

    def _on_diagnostics(self, robot, message):
        values = {pair.key: pair.value for pair in message.status[0].values}
        robot.counters = {key: int(values[key]) for key in ('collisions', 'near_misses')}

    def _update(self):
        if self.finished or self._now() == 0.0:
            return
        if self._waiting_since is None:
            self._waiting_since = self._now()
        late = [robot.name for robot in self._robots.values() if robot.trips_started == 0]
        if late and self._now() - self._waiting_since > self._startup_timeout:
            self.get_logger().error(f"Navigation did not start on {', '.join(late)}")
            self.finished = self.failed = True
            return
        for robot in self._robots.values():
            if robot.busy:
                overdue = self._now() - robot.started > self._timeout
                if overdue and robot.handle is not None and not robot.timed_out:
                    robot.timed_out = True
                    robot.handle.cancel_goal_async()
            elif not self._goals or robot.trips_started < self._goals:
                self._start_trip(robot)
        if self._goals and len(self._trips) == self._goals * len(self._robots):
            self._finish()

    def _start_trip(self, robot):
        if (self._now() < robot.retry_at or robot.position is None
                or not robot.client.server_is_ready()):
            return
        taken = {r.station.id for r in self._robots.values() if r.station is not None}
        station = choose_station(self._scenario, robot.trips_started, taken, robot.rng)
        if station is None:
            return
        previous, robot.station = robot.station, station
        robot.busy = True
        robot.timed_out = False
        robot.handle = None
        robot.started = self._now()
        robot.distance = 0.0
        goal = NavigateToPose.Goal(pose=goal_message(*station_pose(station)))
        robot.client.send_goal_async(goal).add_done_callback(
            lambda future: self._on_response(robot, previous, future))

    def _on_response(self, robot, previous, future):
        robot.handle = future.result()
        if not robot.handle.accepted:
            # Navigation is still starting up.
            robot.busy = False
            robot.station = previous
            robot.retry_at = self._now() + 1.0
            return
        if self._begin is None:
            self._begin = self._now()
        robot.trips_started += 1
        self.get_logger().info(f'{robot.name} -> {robot.station.id}')
        robot.handle.get_result_async().add_done_callback(
            lambda result: self._on_result(robot, result))

    def _on_result(self, robot, future):
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            outcome = 'reached'
        else:
            outcome = 'timeout' if robot.timed_out else 'failed'
        goal = station_pose(robot.station)
        trip = Trip(
            robot=robot.name,
            station=robot.station.id,
            outcome=outcome,
            duration=round(self._now() - robot.started, 2),
            distance=round(robot.distance, 2),
            position_error=round(math.dist(goal[:2], robot.position), 3),
            localisation_error=self._localisation_error(robot),
        )
        self._trips.append(trip)
        robot.busy = False
        self.get_logger().info(
            f'{trip.robot} {trip.outcome} {trip.station} after {trip.duration:.1f} s, '
            f'{trip.position_error:.2f} m from the goal')

    def _localisation_error(self, robot):
        try:
            transform = self._tf.lookup_transform('map', f'{robot.name}/base_footprint', Time())
        except TransformException:
            return None
        believed = transform.transform.translation
        return round(math.dist((believed.x, believed.y), robot.position), 3)

    def _finish(self):
        self.finished = True
        outcomes = defaultdict(int)
        for trip in self._trips:
            outcomes[trip.outcome] += 1
        results = {
            'scenario': self._scenario.name,
            'seed': self._seed,
            'robots': list(self._robots),
            'goals': len(self._trips),
            'outcomes': dict(outcomes),
            'success_rate': outcomes['reached'] / len(self._trips),
            'duration': round(self._now() - self._begin, 1),
            'collisions': sum(r.counters.get('collisions', 0) for r in self._robots.values()),
            'near_misses': sum(r.counters.get('near_misses', 0) for r in self._robots.values()),
            'closest_robot_centres': (
                round(self._closest, 3) if math.isfinite(self._closest) else None),
            'trips': [asdict(trip) for trip in self._trips],
        }
        if self._output:
            Path(self._output).write_text(json.dumps(results, indent=2) + '\n', encoding='utf-8')
        self.get_logger().info(
            f"{outcomes['reached']} of {len(self._trips)} goals reached in "
            f"{results['duration']:.0f} s, {results['collisions']} collisions, "
            f"{results['near_misses']} near misses")


def main():
    rclpy.init()
    node = StationTour()
    try:
        while not node.finished:
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
    return 1 if node.failed else 0


if __name__ == '__main__':
    sys.exit(main())
