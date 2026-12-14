# Milestone 1: foundation

**Goal:** one command starts a warehouse with three independent robots.
**Result:** achieved and verified on 14 December 2026.

![RViz after about one minute of driving](../images/m1_rviz.png)

*RViz after about one minute. Each colour is one robot's LiDAR and odometry trail. The robots' scans agree on where the walls and shelves are.*

## What was built

| Requirement | Where |
|---|---|
| Environment and Gazebo verification | [verify_environment.sh](../../scripts/verify_environment.sh) |
| Workspace | [aether_ws](../../aether_ws/src), four packages |
| Warehouse world | [simple.yaml](../../aether_ws/src/aether_core/aether_core/scenarios/simple.yaml), converted by [world_generator.py](../../aether_ws/src/aether_simulation/aether_simulation/world_generator.py) |
| Robot, LiDAR, IMU, odometry | [aether_robot.urdf.xacro](../../aether_ws/src/aether_description/urdf/aether_robot.urdf.xacro), [gazebo.xacro](../../aether_ws/src/aether_description/urdf/gazebo.xacro) |
| Spawning and namespaces | [spawn_robot.launch.py](../../aether_ws/src/aether_simulation/launch/spawn_robot.launch.py) |
| Velocity control | [square_driver.py](../../aether_ws/src/aether_bringup/aether_bringup/square_driver.py) |
| Fleet TF and RViz | [tf_aggregator.py](../../aether_ws/src/aether_bringup/aether_bringup/tf_aggregator.py), [rviz_config.py](../../aether_ws/src/aether_bringup/aether_bringup/rviz_config.py) |
| Single launch command | [multi_robot.launch.py](../../aether_ws/src/aether_bringup/launch/multi_robot.launch.py) |

## Design decisions

**The LiDAR does not see its own robot, but sees the others at full size.** A LiDAR on top of the chassis would look over the other robots. The scan plane is therefore 15 cm above the floor, inside the body, and each robot's own body is hidden from its own LiDAR with Gazebo's visibility mask. This stands for the merged output of two corner safety scanners. The mask has 28 usable bits, so a fleet can have at most 28 robots.

**Odometry comes from the wheels.** It drifts as on a real robot. The exact pose is published separately under `ground_truth`, for evaluation only.

**Worlds are generated at launch, not stored.** A stored copy could disagree with its scenario file.

## Verification

All 36 tests pass from a clean build. One of them is the [system test](../../aether_ws/src/aether_bringup/test/test_multi_robot.py), which starts the real simulation and makes eight checks:

1. Robots start where the scenario says.
2. Every message carries its own robot's frame names.
3. No topic has publishers from two robots.
4. One TF tree contains all robots.
5. The LiDAR measures the known distance to a wall and to a neighbouring robot, and never the robot's own body.
6. A command to one robot moves the others by less than 1 cm.
7. Robots follow three different commands at once.
8. After 14.4 rad of turning on the spot, the heading error of the odometry is below 1%.

Checked by hand as well: a fourth robot was added to the running simulation and driven by itself; both windows opened on a Windows 11 desktop; Ctrl+C left no processes behind in headless and windowed runs.

### Measured performance

Laptop with an Intel i7-11370H (4 cores), Docker Desktop, software rendering, three robots:

| | Configured | Measured |
|---|---|---|
| LiDAR | 10 Hz | 10.0 Hz |
| Odometry | 25 Hz | 24.9 Hz |
| Joint states | 25 Hz | 24.8 Hz |
| IMU | 50 Hz | 50.0 Hz |
| Speed, no windows | real time | 1.00 × real time |
| Speed, both windows | real time | 0.43 to 1.26 × (three instantaneous readings) |

## Faults found by testing

| Fault | Effect | Remedy |
|---|---|---|
| Gazebo's URDF converter ignores a link's settings if its shapes have custom names | Casters had full friction, and the LiDAR saw its own robot | Shapes are left unnamed; a test checks the converted model |
| Wide wheels touch the floor at their inner edge | Robots turned 10% further than odometry reported; a first fix left 2%, seen in RViz as rotated walls | 1 mm contact width; a test makes several full turns |
| The standard Gazebo launch file runs it inside a shell | Stopping a launch left a hidden simulator that disturbed the next run | Gazebo is started directly |
| `colcon` found no tests | CI would have failed with nothing tested | Packages declare pytest |

## Limitations

- Robots do not avoid anything. The demo is safe only because its squares lie in free space.
- A robot keeps its last velocity command if its controller dies. The velocity gate in milestone 2 solves this.
- The transform from `map` to `odom` is fixed at the starting pose, so errors in odometry accumulate until localisation is added in milestone 2.
- The CI workflow has been exercised step by step locally, but has not yet run on GitHub.
