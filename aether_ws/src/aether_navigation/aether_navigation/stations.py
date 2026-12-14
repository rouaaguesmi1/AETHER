"""Stations as navigation goals."""

import math
import random

from aether_core.scenario import Area, Scenario
from geometry_msgs.msg import PoseStamped


def station_pose(station: Area) -> tuple[float, float, float]:
    """Return the pose to take at a station: at its centre, facing out of the warehouse."""
    return station.x, station.y, math.atan2(0.0, station.x)


def goal_message(x: float, y: float, yaw: float) -> PoseStamped:
    """Return a pose in the map frame. A zero time stamp means 'now' to Nav2."""
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.pose.position.x = x
    message.pose.position.y = y
    message.pose.orientation.z = math.sin(yaw / 2)
    message.pose.orientation.w = math.cos(yaw / 2)
    return message


def choose_station(
    scenario: Scenario, trip: int, taken: set[str], rng: random.Random,
) -> Area | None:
    """Pick a free station: a pickup on even trips, a delivery on odd ones."""
    options = scenario.delivery_stations if trip % 2 else scenario.pickup_stations
    free = [station for station in options if station.id not in taken]
    return rng.choice(free) if free else None
