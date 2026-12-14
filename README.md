# AETHER

**Autonomous Environment for Teamwork, Hierarchical Execution and Robotics**
*Many robots. One intelligence.*

AETHER is a research platform for teams of autonomous mobile robots that deliver packages in a warehouse. It is being built to compare classical coordination (task allocation and multi-robot path planning) with multi-agent reinforcement learning (MAPPO) under identical conditions.

Built with ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04.

![Three robots in the simulated warehouse](docs/images/m1_gazebo.png)

## Status

Milestones 1 and 2 of 11 are complete. Three robots localise themselves, plan their own routes between stations and avoid obstacles, each with its own Nav2 stack. A velocity gate checks every command before it reaches the wheels.

In five trials with different random seeds, the robots reached 90 of 90 goals over 1.2 km, with no collisions and two near misses ([details and limits](docs/milestones/m2_navigation.md)).

The robots do **not** share tasks, plan together or learn yet: each one sees the others only as obstacles. See the [roadmap](docs/architecture/README.md#7-roadmap).

## Quick start (Windows 11, Docker Desktop)

Run from the repository folder. The first command takes about half an hour, once.

```
docker compose build
docker compose run --rm sim colcon build --symlink-install
docker compose -f docker-compose.yml -f docker/compose.wslg.yml run --rm sim ros2 launch aether_bringup navigation.launch.py
```

Gazebo and RViz open, and after about half a minute three robots start driving between stations. Press Ctrl+C in the terminal to stop.

Ubuntu 24.04 and other setups: [installation guide](docs/installation/README.md).

## Launch options

`navigation.launch.py` starts the complete system:

| Argument | Default | Meaning |
|---|---|---|
| `scenario` | `simple` | Shipped scenario name, or path to a scenario YAML file |
| `gui` | `true` | Open the Gazebo window |
| `rviz` | `true` | Open RViz2 |
| `tour` | `true` | Send the robots back and forth between stations |
| `seed` | `1` | Random seed for the choice of stations |
| `goals_per_robot` | `0` | Stop after this many goals per robot; 0 means never |
| `output` | none | JSON file for the results of the tour |
| `exit_after_tour` | `false` | Stop everything once the tour is finished |
| `slam` | none | Robot that also builds a map with SLAM Toolbox, for example `robot_1` |

`multi_robot.launch.py` starts the robots without navigation. It takes `scenario`, `gui`, `rviz` and `demo`, which drives each robot around a square.

To repeat the trials above, run this in the built container; the results go to `experiments/results/my_trials`:

```
bash /aether/experiments/scripts/navigation_trials.sh /aether/experiments/results/my_trials 6 1 2 3 4 5
python3 /aether/experiments/scripts/summarize_navigation.py /aether/experiments/results/my_trials
```

## Tests

```
docker compose run --rm sim bash -c "colcon build && colcon test --executor sequential; colcon test-result --verbose"
```

## Documentation

- [Architecture, roadmap and risks](docs/architecture/README.md)
- [Installation and troubleshooting](docs/installation/README.md)
- Milestone reports, with what was built, measured and learned: [1 Foundation](docs/milestones/m1_foundation.md), [2 Navigation and safety](docs/milestones/m2_navigation.md)

## Licence

[Apache 2.0](LICENSE)
