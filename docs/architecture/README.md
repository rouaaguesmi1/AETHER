# AETHER architecture

AETHER (Autonomous Environment for Teamwork, Hierarchical Execution and Robotics) is a research platform in which a team of mobile robots moves packages through a warehouse that changes while they work. It exists to answer one question with measurements: **when does multi-agent reinforcement learning (MAPPO) coordinate a robot fleet better than classical allocation and planning, and when does it not?**

This document describes the whole target system. Only the parts marked *built* in the [roadmap](#7-roadmap) exist today.

## 1. Technical overview

The system has three layers of decision-making, each running at its own rate:

| Layer | Decides | Rate | Where it runs |
|---|---|---|---|
| Fleet | Which robot takes which task; who yields when paths conflict | ~1 Hz and on events | One fleet manager |
| Robot | Which route to follow; when to charge; whether to accept a task | 1–10 Hz | On each robot |
| Motion | Wheel speed, obstacle avoidance, emergency stop | 10–50 Hz | On each robot |

Classical methods and learned policies plug into the same interfaces, so any two can be compared on identical scenarios.

Four decisions shape everything else:

1. **Algorithms do not depend on ROS.** Scenarios, allocation, planning, reservations and the energy model live in a plain Python library, `aether_core`. The ROS nodes, the training environment and the experiments all import it. An algorithm measured in an experiment is the one the robots run.
2. **Training does not happen in Gazebo.** MAPPO needs millions of steps, and Gazebo runs at roughly real time. Agents train in a fast 2D kinematic simulator built from the same scenario files; Gazebo is used to check how well the result transfers.
3. **Scenario files are the single source of truth.** One YAML file describes a warehouse. The Gazebo world, the planner's grid, the training environment and the dashboard map are all generated from it.
4. **Robots survive losing the fleet manager.** A robot that stops hearing from it finishes or safely abandons its current motion by itself. The fleet manager assigns and advises; it never drives wheels.

## 2. System architecture

```mermaid
flowchart TB
  subgraph UI[Operator]
    D[aether_dashboard<br/>React + TypeScript]
  end
  subgraph BE[Backend]
    API[FastAPI + WebSocket]
    DB[(PostgreSQL)]
  end
  subgraph FLEET[Fleet level]
    FM[aether_fleet_manager<br/>tasks, health, reassignment]
    TA[aether_task_allocator]
    PL[aether_planner<br/>CBS, reservations, deadlock]
  end
  subgraph ROBOT[On each robot, namespace /robot_i]
    AG[aether_robot_agent<br/>state, battery, bids]
    NAV[aether_navigation<br/>Nav2]
    POL[MAPPO actor]
    SAF[aether_safety<br/>velocity gate]
  end
  subgraph SIM[Simulation]
    GZ[Gazebo Harmonic]
    BR[ros_gz_bridge]
  end
  CORE[[aether_core: ROS-free algorithms]]
  MARL[aether_marl<br/>fast 2D training]

  D <--> API
  API <--> DB
  API <--> FM
  FM <--> TA
  FM <--> PL
  FM <--> AG
  AG --> NAV
  AG --> POL
  NAV --> SAF
  POL --> SAF
  SAF --> BR
  BR <--> GZ
  MARL -. trained weights .-> POL
  CORE -. imported by .- TA
  CORE -. imported by .- PL
  CORE -. imported by .- MARL
```

Every velocity command passes through the safety gate, whether Nav2 or a learned policy produced it.

## 3. Subsystems

**Simulation (`aether_simulation`, `aether_description`).** Turns a scenario file into a Gazebo world and spawns any number of copies of one differential-drive robot. Gazebo components (physics, sensors, drive plugins) stay on the Gazebo side; only `ros_gz_bridge` crosses into ROS 2.

**Robot agent (`aether_robot_agent`).** The robot's own view of itself: validated state, battery, current task, heartbeat. It computes bids for the auction and decides when to charge.

**Navigation (`aether_navigation`).** Nav2 in each robot's namespace: A\* for the route, DWB for steering around obstacles, and AMCL for localisation. The fleet shares two maps, both drawn from the scenario file: one shows what a LiDAR can see and is for localisation, the other also blocks restricted zones and is for planning. SLAM Toolbox can build a map from sensor data alone, and a report compares it with the real layout.

**Safety (`aether_safety`).** The velocity gate, the last node before the wheels. Twenty times a second it predicts the robot's motion, including the momentum it already has, and slows or stops any command after which the robot could no longer brake in time. It tells moving obstacles from stationary ones by comparing scans, and gives moving ones more room. It also stops the robot when commands or scans stop arriving. Collisions (bumper contact) and near misses are counted separately. It is written in C++ because its latency matters.

**Task allocation (`aether_task_allocator`).** Nearest-robot, Hungarian and auction methods behind one interface. All three use one normalised cost function, so differences come from the method and not from its weights.

**Path planning (`aether_planner`).** A\*, Dijkstra, Cooperative A\* and CBS on a time-expanded grid, plus the reservation table and deadlock detection (cycles in the wait-for graph).

**Fleet manager (`aether_fleet_manager`).** Owns the task lifecycle, tracks heartbeats, and on a failure releases reservations, reassigns tasks and records the event.

**Learning (`aether_marl`).** MAPPO with a shared actor and centralised critic, plus independent PPO and scripted baselines. Actors see only what a real robot could sense or receive by radio. The critic sees everything, but is used only in training.

**Backend and dashboard (`backend`, `aether_dashboard`).** The backend subscribes to ROS 2 topics, streams state over WebSockets and stores aggregated telemetry. The dashboard shows only what the backend reports.

**Experiments (`experiments`).** Configuration-driven runs over fixed seeds that write raw results, from which every statistic and chart is regenerated.

### Changes from the original package list

| Original | Now | Why |
|---|---|---|
| `robot_state_manager`, `battery_manager`, `robot_communication` | `aether_robot_agent` | All three maintain one message, the robot's state. Separate nodes would only pass fragments of it to each other. |
| `fault_manager` | inside `aether_fleet_manager` | Failure handling must change task ownership atomically, and the fleet manager owns tasks. |
| — | `aether_core` | Keeps algorithms testable without ROS and shared with training. |

## 4. Package dependencies

```mermaid
flowchart LR
  bringup[aether_bringup] --> simulation[aether_simulation]
  bringup --> navigation[aether_navigation]
  bringup --> fleet[aether_fleet_manager]
  simulation --> description[aether_description]
  simulation --> core[aether_core]
  simulation --> safety[aether_safety]
  navigation --> core
  fleet --> allocator[aether_task_allocator]
  fleet --> planner[aether_planner]
  fleet --> interfaces[aether_interfaces]
  agent[aether_robot_agent] --> interfaces
  agent --> core
  allocator --> core
  allocator --> interfaces
  planner --> core
  planner --> interfaces
  bringup --> agent
```

`aether_core` and `aether_interfaces` depend on no other AETHER package, and there are no cycles.

## 5. Communication

### Namespaces and frames

Each robot owns one namespace and one frame prefix, both equal to its name:

| Topic | Type | Direction | QoS |
|---|---|---|---|
| `/robot_1/cmd_vel_request` | `geometry_msgs/Twist` | to the velocity gate | reliable |
| `/robot_1/cmd_vel` | `geometry_msgs/Twist` | from the gate to the wheels; nothing else may publish here | reliable |
| `/robot_1/diagnostics` | `diagnostic_msgs/DiagnosticArray` | from the gate: state, clearance, event counts | reliable |
| `/robot_1/contacts` | `ros_gz_interfaces/Contacts` | from the bumper | reliable |
| `/robot_1/navigate_to_pose` | `nav2_msgs/NavigateToPose` (action) | to robot | actions default |
| `/robot_1/odom` | `nav_msgs/Odometry` | from robot | reliable |
| `/robot_1/scan` | `sensor_msgs/LaserScan` | from robot | reliable |
| `/robot_1/imu` | `sensor_msgs/Imu` | from robot | reliable |
| `/robot_1/joint_states` | `sensor_msgs/JointState` | from robot | reliable |
| `/robot_1/tf`, `/robot_1/tf_static` | `tf2_msgs/TFMessage` | from robot | reliable; static is latched |
| `/robot_1/ground_truth/odom` | `nav_msgs/Odometry` | evaluation only | reliable |

The QoS column gives what the bridge publishes. Reliable publishers also serve best-effort subscribers, so each consumer can choose; Nav2 subscribes to scans as best effort.

Transforms are isolated twice: each robot has **its own TF topics** and **prefixed frame names** (`robot_1/odom`). Separate topics mean a robot never processes the traffic of the others. Prefixes mean that messages from different robots stay unambiguous when they meet, in a bag file, in the fleet manager or in RViz. With navigation running, AMCL provides the transform from `map` to `odom`; otherwise it is fixed at the starting pose. The `tf_aggregator` node merges all robots into the global `/tf` for fleet-wide viewing; no robot depends on it.

```
map ── robot_1/odom ── robot_1/base_footprint ── robot_1/base_link ─┬─ robot_1/lidar_link
 │                                                                  ├─ robot_1/imu_link
 │                                                                  └─ robot_1/{left,right}_wheel_link
 ├── robot_2/odom ── …
 └── robot_3/odom ── …
```

`ground_truth` is the simulator's exact pose. It exists to score experiments and must never feed a controller or a policy.

### Planned fleet interfaces

| Interface | Kind | Purpose | QoS |
|---|---|---|---|
| `RobotState` | topic, 5 Hz | State and heartbeat | reliable, depth 1, 0.5 s deadline |
| `PathIntent` | topic, on change | Planned cells and times | reliable, latched |
| `ObstacleNotice` | topic, on detection | Share blocked corridors | reliable, 5 s lifespan |
| `FleetAlert` | topic, on event | Emergency and failure | reliable, latched |
| `AssignTask`, `RequestReplanning`, `RequestCharging` | service | Request and confirm | services default |
| `DeliverPackage` | action | Long-running delivery with progress | actions default |

Lost messages show up as missed deadlines; a robot silent for a configurable time is treated as failed. The lifespan setting stops old obstacle notices from being acted on.

## 6. Directory structure

```
AETHER/
├── README.md, LICENSE, docker-compose.yml
├── docker/                    image and entrypoint
├── scripts/                   dependency installer, environment check
├── aether_ws/src/             ROS 2 workspace
│   ├── aether_core/           ROS-free library and scenario files   built
│   ├── aether_description/    robot model                           built
│   ├── aether_simulation/     world generator, robot spawning      built
│   ├── aether_bringup/        top-level launch, RViz, TF merge     built
│   ├── aether_interfaces/     messages, services, actions           M3
│   ├── aether_navigation/     Nav2, AMCL, maps, SLAM                built
│   ├── aether_safety/         velocity gate (C++)                   built
│   ├── aether_robot_agent/    robot state, battery, bidding         M3
│   ├── aether_fleet_manager/  tasks, health, reassignment           M3
│   ├── aether_task_allocator/ allocation node                       M4
│   └── aether_planner/        multi-robot planning node             M5
├── aether_marl/               training environment, MAPPO, IPPO     M7–M8
├── backend/                   FastAPI service                       M9
├── aether_dashboard/          React application                     M9
├── database/migrations/                                             M9
├── experiments/               trial scripts and raw results         grows with each milestone
└── docs/
```

Directories are created when they have content.

## 7. Roadmap

| Milestone | Delivers | Verified by |
|---|---|---|
| **M1 Foundation** (*built*) | Environment, warehouse, robot, three isolated robots, RViz | Launch test: isolation, odometry, LiDAR, TF |
| **M2 Navigation and safety** (*built*) | Maps, AMCL, Nav2 per robot, velocity gate, SLAM comparison | Goal success rate; gate stops the robot for a sudden obstacle |
| M3 Fleet core | Interfaces, robot agent, fleet manager, task generator, battery; robots announce their intentions | A delivery completes end to end; low battery sends a robot to charge |
| M4 Allocation | Nearest, Hungarian, auction | Hungarian matches brute force on small cases |
| M5 Multi-robot planning | A\*, Dijkstra, CA\*, CBS, reservations, deadlock recovery | No vertex or edge conflicts in plans; CBS cost matches exhaustive search |
| M6 Dynamics and faults | Scenarios B and C, moving obstacles, failure injection | Tasks of a killed robot are completed by others |
| M7 Learning environment | Gymnasium-compatible 2D simulator, baselines | Same seed gives same trajectory; motion agrees with Gazebo |
| M8 MAPPO | Training, IPPO, ablations, Gazebo deployment | Beats the random policy on held-out seeds; checkpoint restores exactly |
| M9 Backend and dashboard | API, WebSocket, database, interface | Dashboard state equals backend state |
| M10 Experiments | All six experiments with statistics | Every figure regenerates from raw data |
| M11 Academic documents | Report, literature review, user manual | Each reference checked against its source |

M8 is the only milestone whose outcome is uncertain. If MAPPO does not beat the classical baseline, that is a valid result and will be reported.

## 8. Requirements

**Software.** Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic, either natively or through the Docker image on Windows 11 (WSL 2) or Linux. Later milestones add Node.js, PostgreSQL 16 and PyTorch.

**Hardware.**

| | Minimum | Comfortable |
|---|---|---|
| CPU | 4 cores | 8 or more |
| Memory | 16 GB | 32 GB |
| Free disk | 15 GB | 50 GB |
| GPU | none (software rendering) | NVIDIA, 4 GB or more |

## 9. Computational expectations

These are **estimates for planning, not measurements**. Measured figures are in the [milestone reports](../milestones/).

- *Gazebo.* LiDAR rendering dominates. Without a GPU, ten robots will probably run slower than real time. That makes experiments longer, but does not change them, because all nodes use simulation time.
- *MAPPO.* The networks are small, so environment stepping on the CPU is the bottleneck. Expect hours per training run and, with several seeds and ablations, days for the full set.
- *CBS.* Worst-case time is exponential in the number of conflicts. It will be given a time limit and compared on the share of cases solved within it.

## 10. Testing and validation

1. **Unit tests** for pure logic in `aether_core`, where possible against an independent answer such as brute force.
2. **Launch tests** start real nodes and check behaviour from outside, through topics.
3. **Simulation tests** measure against ground truth rather than against the robot's own belief.
4. **Experiments** use fixed seeds, several independent runs, confidence intervals and suitable tests.

A test is worth keeping only if a plausible bug would make it fail. CI runs the first two levels in the same Docker image developers use.

## 11. Risks

| Risk | Mitigation |
|---|---|
| A policy trained in 2D fails in Gazebo | Match speed limits, footprint and LiDAR from the start; randomise dynamics in training; report the gap |
| MAPPO does not converge | Start with one robot and no obstacles, then raise difficulty; verify the PPO code on a standard task first |
| Reward hacking | Pay for completed deliveries, use potential-based shaping, run ablations |
| Simulation too slow on a laptop | Headless mode, configurable LiDAR resolution, large sweeps in the 2D simulator |
| Nav2 for ten robots exhausts memory | Composed nodes; measure after three robots; fall back to a lighter path follower |
| Overclaiming safety | CBS plans are conflict-free only if robots follow them in time. Real motion deviates, so collisions are always measured, never assumed absent |
| Scope | Each milestone works by itself, and M1–M6 already form a complete classical system |

Nothing here makes the system safe for physical robots. That would need certified hardware, a risk assessment and compliance with standards such as ISO 3691-4.
