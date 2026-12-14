# AETHER

**Autonomous Environment for Teamwork, Hierarchical Execution and Robotics**
*Many robots. One intelligence.*

AETHER is a research platform for teams of autonomous mobile robots that deliver packages in a warehouse. It is being built to compare classical coordination (task allocation and multi-robot path planning) with multi-agent reinforcement learning (MAPPO) under identical conditions.

Built with ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04.

![Three robots in the simulated warehouse](docs/images/m1_gazebo.png)

## Status

Milestone 1 of 11 is complete: a simulated warehouse with three independent robots, each with LiDAR, IMU, wheel odometry and its own namespace. The robots do **not** navigate, share tasks or learn yet; in the demo, each one drives a fixed square. See the [roadmap](docs/architecture/README.md#7-roadmap).

## Quick start (Windows 11, Docker Desktop)

Run from the repository folder. The first command takes about half an hour, once.

```
docker compose build
docker compose run --rm sim colcon build --symlink-install
docker compose -f docker-compose.yml -f docker/compose.wslg.yml run --rm sim ros2 launch aether_bringup multi_robot.launch.py
```

Gazebo and RViz open with three robots moving. Press Ctrl+C in the terminal to stop.

Ubuntu 24.04 and other setups: [installation guide](docs/installation/README.md).

## Launch options

| Argument | Default | Meaning |
|---|---|---|
| `scenario` | `simple` | Shipped scenario name, or path to a scenario YAML file |
| `gui` | `true` | Open the Gazebo window |
| `rviz` | `true` | Open RViz2 |
| `demo` | `true` | Drive each robot around a square |

## Tests

```
docker compose run --rm sim bash -c "colcon build && colcon test --executor sequential; colcon test-result --verbose"
```

## Documentation

- [Architecture, roadmap and risks](docs/architecture/README.md)
- [Installation and troubleshooting](docs/installation/README.md)
- [Milestone 1 report](docs/milestones/m1_foundation.md): what was built, measured and learned

## Licence

[Apache 2.0](LICENSE)
