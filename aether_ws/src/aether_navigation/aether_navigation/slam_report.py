"""Compare a robot's SLAM map with the real warehouse.

    ros2 run aether_navigation slam_report robot_1 --save /tmp/maps

Two numbers describe the map:

- accuracy: share of the mapped obstacle cells that lie within a tolerance of
  a real obstacle surface;
- coverage: share of the real, visible obstacle surface that has a mapped
  obstacle cell within the same tolerance.
"""

import argparse
import json
from pathlib import Path
import sys

from aether_core.occupancy import OccupancyGrid, rasterize, save_map, surface
from aether_core.scenario import load_scenario
from nav_msgs.msg import OccupancyGrid as OccupancyGridMessage
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile


def surface_points(grid: OccupancyGrid) -> np.ndarray:
    """Return the centres of occupied cells that touch a free cell."""
    touching = surface(grid)
    x, y = grid.centers()
    return np.column_stack([x[touching], y[touching]])


def share_within(points: np.ndarray, targets: np.ndarray, tolerance: float) -> float:
    """Return the share of points that have a target within the tolerance."""
    if len(points) == 0 or len(targets) == 0:
        return 0.0
    near = 0
    for block in np.array_split(points, max(1, len(points) // 500)):
        squared = ((block[:, None, :] - targets[None, :, :]) ** 2).sum(axis=2)
        near += np.count_nonzero(squared.min(axis=1) <= tolerance ** 2)
    return near / len(points)


def compare(mapped: np.ndarray, truth: OccupancyGrid, tolerance: float) -> dict[str, float]:
    """Return the accuracy and coverage of mapped obstacle points."""
    real = surface_points(truth)
    return {
        'accuracy': round(share_within(mapped, real, tolerance), 4),
        'coverage': round(share_within(real, mapped, tolerance), 4),
    }


def receive_map(robot: str, timeout: float) -> OccupancyGridMessage | None:
    """Return the robot's latest SLAM map, or None if there is none in time."""
    node = rclpy.create_node('slam_report')
    received = []
    node.create_subscription(
        OccupancyGridMessage, f'/{robot}/slam/map', received.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = node.get_clock().now().nanoseconds + int(timeout * 1e9)
    while not received and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    return received[-1] if received else None


def main():
    parser = argparse.ArgumentParser(description='Compare a SLAM map with the real warehouse.')
    parser.add_argument('robot')
    parser.add_argument('--scenario', default='simple')
    parser.add_argument('--tolerance', type=float, default=0.10, help='metres')
    parser.add_argument('--save', type=Path, help='directory for the map and the report')
    args = parser.parse_args()

    scenario = load_scenario(args.scenario)
    start = next((robot for robot in scenario.robots if robot.id == args.robot), None)
    if start is None:
        parser.error(f"scenario '{args.scenario}' has no robot '{args.robot}'")

    rclpy.init()
    message = receive_map(args.robot, timeout=30.0)
    rclpy.shutdown()
    if message is None:
        print(f'No map received from {args.robot}. Is SLAM running?', file=sys.stderr)
        return 1

    info = message.info
    cells = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
    grid = OccupancyGrid(
        cells > 50, info.resolution, info.origin.position.x, info.origin.position.y)
    x, y = grid.centers()
    # The SLAM map's origin is the robot's starting pose.
    c, s = np.cos(start.yaw), np.sin(start.yaw)
    mapped = np.column_stack([
        start.x + c * x[grid.occupied] - s * y[grid.occupied],
        start.y + s * x[grid.occupied] + c * y[grid.occupied]])

    result = compare(mapped, rasterize(scenario), args.tolerance)
    result['tolerance'] = args.tolerance
    print(json.dumps(result))
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)
        save_map(grid, args.save, f'slam_{scenario.name}')
        (args.save / f'slam_{scenario.name}.json').write_text(
            json.dumps(result, indent=2) + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
