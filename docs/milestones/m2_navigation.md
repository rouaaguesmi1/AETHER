# Milestone 2: navigation and safety

**Goal:** every robot drives to a station by itself, and no command reaches the wheels unchecked.
**Result:** achieved and verified in simulation on 14 December 2026.

![Three robots driving between stations](../images/m2_rviz.png)

*RViz during a tour: each robot has its own colour. Thick lines are planned paths, thin dotted lines the odometry trail.*

## What was built

| Requirement | Where |
|---|---|
| Velocity gate | [velocity_gate.cpp](../../aether_ws/src/aether_safety/src/velocity_gate.cpp) (logic), [velocity_gate_node.cpp](../../aether_ws/src/aether_safety/src/velocity_gate_node.cpp) (ROS node) |
| Collision detection | Bumper around the body, [gazebo.xacro](../../aether_ws/src/aether_description/urdf/gazebo.xacro) |
| Maps | Drawn from the scenario by [occupancy.py](../../aether_ws/src/aether_core/aether_core/occupancy.py) |
| Nav2 for each robot | [navigation.yaml](../../aether_ws/src/aether_navigation/config/navigation.yaml), [navigate_to_pose.xml](../../aether_ws/src/aether_navigation/config/navigate_to_pose.xml) |
| SLAM and its evaluation | [slam.yaml](../../aether_ws/src/aether_navigation/config/slam.yaml), [slam_report.py](../../aether_ws/src/aether_navigation/aether_navigation/slam_report.py) |
| Station tour and trials | [station_tour.py](../../aether_ws/src/aether_navigation/aether_navigation/station_tour.py), [navigation_trials.sh](../../experiments/scripts/navigation_trials.sh) |
| Single launch command | [navigation.launch.py](../../aether_ws/src/aether_bringup/launch/navigation.launch.py) |

## Interface change

Controllers now publish to `/robot_N/cmd_vel_request`, no longer to `/robot_N/cmd_vel`. Only the velocity gate publishes to `cmd_vel`. The gate stops the robot when requests stop arriving, so they must be repeated.

## Design decisions

**The gate predicts; it does not just stop at a fixed distance.** A fixed stop zone is either too large for the aisles or too small at full speed. The gate simulates where the robot would be if it followed the command and then braked, starting from the speed it already has. It slows the command until that path stays 8 cm clear.

**Other robots get more room than walls.** The gate compares scans taken about 0.3 s apart. For a point that moved, it assumes the other side keeps coming. Using that assumption for every point would block the robots in the aisles.

**The planner keeps more distance (12 cm) than the gate requires (8 cm).** Otherwise the planner chooses routes that the gate then refuses, and the robot stands still.

**There are two maps.** Localisation uses one that contains only surfaces a LiDAR can hit. Planning uses one that also blocks restricted zones, which the LiDAR cannot see.

**A stuck robot reverses first.** Two robots that meet nose to nose cannot turn without touching. Nav2's default behaviour reverses last.

## Measurements

### Navigation trials

Five seeds, 18 goals each, three robots. The raw results are in [m2_navigation](../../experiments/results/m2_navigation) and [m2_navigation_default_tree](../../experiments/results/m2_navigation_default_tree).

| | Nav2's default recovery | Reverse first (current) |
|---|---|---|
| Goals reached | 86 of 90 | 90 of 90 |
| Trips longer than 60 s | 6 | 0 |
| Longest trip | 180 s (time limit) | 38 s |
| Collisions | 0 | 0 |
| Near misses (under 4 cm) | 2 | 2 |
| Average speed of successful trips | 0.52 m/s | 0.52 m/s |
| True distance from the goal, mean / max | 0.14 / 0.18 m | 0.14 / 0.18 m |
| Localisation error at the goal, mean / max | 0.04 / 0.07 m | 0.04 / 0.07 m |

The current configuration also detects a stuck robot sooner: after 5 s without 0.2 m of progress.

How to read this: the difference comes from a few jams between robots. All four failures of the default version belong to one jam with seed 5. Goals within one run are therefore not independent, and five runs are too few for a statistical claim about the success rate. They do show that the jams that were observed no longer last.

### Safety

| Test | Result |
|---|---|
| In Gazebo: a box appears about 1.2 m ahead of a robot driving at 1 m/s | Stopped 13 cm before it, no collision |
| Gate logic only: 300 random drives among stationary obstacles | Never closer than 6 cm |
| Gate logic only: 3000 runs of two robots, steered at random or straight at each other | **Contact in 22 runs (0.7%)** |

The 22 contacts need explaining. In the cases examined, two robots stood about 7 cm apart and one or both suddenly turned towards the other. Until a robot has been seen moving, the other one's gate takes it for a wall. Such a contact is not gentle: the simulated outlines overlapped by up to 13 cm.

Limiting the speed to 0.3 m/s within 20 cm of any obstacle reduced the contacts to 9 in 3000 runs, but the worst overlap was still 9 cm. The limit was not adopted, because it treats the symptom: robots start moving without warning. In milestone 3 they announce their intentions. The limit remains an option if that is not enough.

### Mapping

SLAM Toolbox built a map during a tour of 12 goals. Within a tolerance of 10 cm, 97.5% of the mapped surfaces are real, and 94.6% of the real surfaces were mapped. This is one run.

### Load

With three robots, Nav2 and SLAM but no windows, the simulation ran at real-time speed and used about 1.9 GB of memory, on the laptop described in the [milestone 1 report](m1_foundation.md#measured-performance).

## Verification

All 62 tests pass from a clean build, in an image built from the [Dockerfile](../../docker/Dockerfile). Three of the tests start the real simulation and each makes several checks:

- [test_safety.py](../../aether_ws/src/aether_bringup/test/test_safety.py): the robot stops when commands stop, stops for a sudden obstacle, can back away afterwards, and reports a collision when pushed past the gate.
- [test_navigation.py](../../aether_ws/src/aether_bringup/test/test_navigation.py): every goal of a tour is reached without collision, the SLAM map matches the warehouse, and a single robot can be sent to a chosen station.
- [test_multi_robot.py](../../aether_ws/src/aether_bringup/test/test_multi_robot.py): the isolation checks of milestone 1 still hold.

Checked by hand as well: a tour with RViz open, on a virtual display. The CI workflow has still not run on GitHub.

## Faults found by testing

| Fault | Effect | Remedy |
|---|---|---|
| The gate ignored the robot's current momentum | 2 mm of contact in a random test | It predicts the motion from the present speed |
| The gate treated other robots as stationary | Two collisions between robots in the trials | It detects moving obstacles and assumes they keep coming |
| The planner went closer to shelves than the gate allows | One robot stood still for 140 s | Wider planning margin, and a footprint check in the local controller |
| Robots met nose to nose | Trips of over two minutes, four goals missed | Own behaviour tree that reverses first |
| Solid walls in the localisation map | Position estimate pulled up to 11 cm towards walls | That map contains surfaces only |
| The LiDAR missed a 4 cm high bumper when a robot pitched | Distances to other robots were wrong at times | Bumper 8.5 cm high |
| Two containers found each other over the network | Their simulations mixed | ROS discovery is limited to one container |

## Limitations

- **The gate does not guarantee freedom from contact.** Robots that start moving right beside each other can collide, as measured above. It reduces risk in simulation; it is not a certified safety function and says nothing about a physical robot.
- The robots do not coordinate. They still meet head-on and lose time reversing. Announcing intentions comes with milestone 3, joint planning with milestone 5.
- The maps used for driving come from the scenario file, not from SLAM. The SLAM map is evaluated but not used.
- Robots stop 14 cm from the goal on average, which may be too far for docking.
- The trials cover one warehouse with three robots and no people or other moving obstacles.
- Nav2 sometimes crashes while shutting down, after the results have been saved. The launch therefore reports exit codes -6, -9 or -11.
