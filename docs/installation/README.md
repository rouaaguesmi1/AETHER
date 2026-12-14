# Installation

Choose one option. Both use the same installer, [install_dependencies.sh](../../scripts/install_dependencies.sh).

## Option A: Docker on Windows 11 or Linux

You need Docker with Compose and about 10 GB of free disk space. On Windows, use Docker Desktop with the WSL 2 engine.

```
docker compose build
docker compose run --rm sim bash /aether/scripts/verify_environment.sh
docker compose run --rm sim colcon build --symlink-install
```

The check should end with:

```
Gazebo
  [ ok ] Gazebo Harmonic (gz-sim 8.15.0)
...
Environment ready.
```

Start the fleet with windows, on Windows 11:

```
docker compose -f docker-compose.yml -f docker/compose.wslg.yml run --rm sim ros2 launch aether_bringup navigation.launch.py
```

Or without windows, on any system:

```
docker compose run --rm sim ros2 launch aether_bringup navigation.launch.py gui:=false rviz:=false
```

Source files are shared with the container, so you edit them on your machine. Build output lives in the Docker volume `aether_workspace`.

To open a second terminal in the running container, find its name with `docker ps`, then:

```
docker exec -it <container> aether-entrypoint bash
```

## Option B: Ubuntu 24.04

```bash
./scripts/install_dependencies.sh
source /opt/ros/jazzy/setup.bash
./scripts/verify_environment.sh
cd aether_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch aether_bringup navigation.launch.py
```

The installer has been tested in a clean Ubuntu 24.04 container, not yet on a physical Ubuntu installation.

## Try it

With the fleet running, in a second terminal:

```bash
ros2 topic list                        # /robot_1/..., /robot_2/..., /robot_3/...
ros2 topic hz /robot_1/scan            # about 10 Hz
ros2 run tf2_ros tf2_echo map robot_2/lidar_link
```

To choose a robot's destination yourself, start the fleet with `tour:=false`, then name a station from the scenario file:

```bash
ros2 run aether_navigation go_to robot_2 pickup_1
```

To build a map with SLAM Toolbox while the robots drive, start the fleet with `slam:=robot_1`. Navigation keeps using the map from the scenario file. To compare the result with the real layout:

```bash
ros2 run aether_navigation slam_report robot_1
```

To drive a robot by keyboard, start the fleet without navigation, `ros2 launch aether_bringup multi_robot.launch.py demo:=false`, then:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/robot_2/cmd_vel_request
```

Commands go to `cmd_vel_request`, where the velocity gate checks them. Never publish to `cmd_vel`: that bypasses the gate. The gate stops the robot half a second after the last command, so hold a key down to keep driving.

To see what the gate is doing:

```bash
ros2 topic echo /robot_2/diagnostics
```

To add a fourth robot while the simulation runs:

```bash
ros2 launch aether_simulation spawn_robot.launch.py name:=robot_4 index:=3 x:=5.5 y:=4.5
```

`index` must be different for every robot: it stops the robot's LiDAR from seeing its own body.

## Troubleshooting

| Symptom | Cause and remedy |
|---|---|
| `package 'aether_bringup' not found` | The workspace is not built or not sourced. Run `colcon build`; outside Docker also run `source install/setup.bash`. |
| `could not connect to display` | No desktop is available. Use the WSLg command above, or `gui:=false rviz:=false`. |
| `XML Element[gz_frame_id] ... not defined in SDF` | Harmless. Gazebo reads this setting although its SDF schema does not list it. |
| `additional publishers on /clock` | Two simulators are running. Stop the other one; `docker ps` lists containers. |
| Simulation slower than real time | Rendering without a GPU is the limit. Close one window with `rviz:=false` or `gui:=false`. Results do not change, because all nodes use simulated time. |
| RViz reports an error when closing | RViz sometimes hangs on exit, so it is stopped after a few seconds. Nothing is lost. |
| A robot does not react to velocity commands | Commands must go to `/robot_N/cmd_vel_request` and be repeated. The robot's `diagnostics` topic says why the gate is holding it. |
| A Nav2 process reports an error (exit code -6, -9 or -11) when closing | Nav2 sometimes crashes while it shuts down. Nothing is lost. |
| Two containers do not see each other's topics | Intended: discovery is limited to one container, so that two simulations cannot mix. Use `docker exec` as shown above. |
