# ROS 2 Waypoint Navigator

A ROS 2 mission node that drives a simulated TurtleBot3 using the Nav2 navigation stack. It can follow a list of waypoints, generate its own search sweep over an area, or wait idle and take missions at runtime through a ROS 2 service. Every goal's real outcome is checked and reported in a mission summary.

[![Watch the demo on YouTube](https://img.youtube.com/vi/AupuNN1-x7s/hqdefault.jpg)](https://youtu.be/AupuNN1-x7s)

*Click the image to watch the demo.*

## What it does

- **Three mission modes:**
  - `list`: follows (x, y) waypoints from a YAML parameter file
  - `grid`: generates a lawnmower sweep from area bounds and spacing, covering the area row by row
  - `idle`: waits for missions on the `/start_mission` service, then sweeps the requested area
- Sends goals one at a time to Nav2's `NavigateToPose` action server
- Checks the result of every goal, so an aborted or rejected goal is logged as a failure and skipped rather than reported as reached
- Rejects a new mission while one is already running
- Times each leg in simulation time and prints a final success count

## How it works

Nav2 does the path planning and obstacle avoidance. This node is the mission layer on top: an action client that sends a goal, waits asynchronously for the result, then sends the next one. Before starting, it waits for the simulator's clock so that goal timestamps and timings are valid.

The sweep generator (`waypoint_navigator/grid.py`) builds a boustrophedon pattern: rows along x, stepping in y, alternating direction each row so the robot never doubles back.

Note that Nav2 reports success when the robot is within its goal tolerance, which is not always the exact point requested.

## Requirements

- Ubuntu 26.04 (tested on WSL2 under Windows 11)
- ROS 2 Lyrical Luth
- Nav2 and its TurtleBot3 simulation:

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup build-essential
```

## Build

This project uses two packages: the navigator and its service definitions ([waypoint_navigator_interfaces](https://github.com/Rudra25-n/waypoint_navigator_interfaces)). Clone both into the same workspace:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Rudra25-n/waypoint_navigator.git
git clone https://github.com/Rudra25-n/waypoint_navigator_interfaces.git
cd ~/ros2_ws && colcon build && source install/setup.bash
```

## Run

One command starts Gazebo, Nav2 and RViz, sets the robot's starting pose, and runs the navigator:

```bash
ros2 launch waypoint_navigator mission.launch.py
```

The launch file sets the initial pose after 15 seconds and starts the navigator after 25 seconds, once Nav2 is active. RViz opens with a custom layout (`config/mission.rviz`) that shows only the map, robot and laser scan.

Pick a mode by passing a config file:

```bash
# list mode (default): fixed waypoints from config/waypoints.yaml
ros2 launch waypoint_navigator mission.launch.py

# grid mode: automatic sweep from config/sweep.yaml
ros2 launch waypoint_navigator mission.launch.py \
  waypoints:=$(ros2 pkg prefix waypoint_navigator)/share/waypoint_navigator/config/sweep.yaml

# idle mode: wait for missions on /start_mission
ros2 launch waypoint_navigator mission.launch.py \
  waypoints:=$(ros2 pkg prefix waypoint_navigator)/share/waypoint_navigator/config/idle.yaml
```

Add `headless:=True` to run without the Gazebo GUI.

### Sending a mission at runtime

With the navigator in idle mode, send a search mission from another terminal:

```bash
source ~/ros2_ws/install/setup.bash
ros2 service call /start_mission waypoint_navigator_interfaces/srv/StartMission \
  "{target_name: 'Test Subject', x_min: -1.65, x_max: 1.65, y_min: -0.55, y_max: 0.55, spacing: 1.1}"
```

The service replies with whether the mission was accepted and how many waypoints were generated. A second request while a mission is running is rejected.

## Configuration

**List mode** (`config/waypoints.yaml`): waypoints as a flat list read in x, y pairs.

```yaml
waypoint_navigator:
  ros__parameters:
    use_sim_time: true
    waypoints: [0.5, 0.5,
                0.5, -0.5,
                -0.5, -0.5,
                -0.5, 0.5]
```

**Grid mode** (`config/sweep.yaml`): area bounds in metres and the spacing between sweep points.

```yaml
waypoint_navigator:
  ros__parameters:
    use_sim_time: true
    mode: grid
    area: [-1.65, 1.65, -0.55, 0.55]   # x_min, x_max, y_min, y_max
    spacing: 1.1
```

**Idle mode** (`config/idle.yaml`): just `mode: idle`. The area comes from the service request.

## Example output

A runtime mission sent to an idle robot, sweeping 8 points between the pillars of the TurtleBot3 world:

```
Idle mode: waiting for a mission on /start_mission
Mission received: searching for "Test Subject" in x[-1.65, 1.65] y[-0.55, 0.55], spacing 1.1 -> 8 waypoints
Navigating to waypoint 1/8: (-1.65, -0.55)
Waypoint 1 reached in 0.9s
Navigating to waypoint 2/8: (-0.55, -0.55)
Waypoint 2 reached in 4.1s
Navigating to waypoint 3/8: (0.55, -0.55)
Waypoint 3 reached in 3.9s
Navigating to waypoint 4/8: (1.65, -0.55)
Waypoint 4 reached in 4.4s
Navigating to waypoint 5/8: (1.65, 0.55)
Waypoint 5 reached in 8.2s
Navigating to waypoint 6/8: (0.55, 0.55)
Waypoint 6 reached in 10.4s
Navigating to waypoint 7/8: (-0.55, 0.55)
Waypoint 7 reached in 10.1s
Navigating to waypoint 8/8: (-1.65, 0.55)
Waypoint 8 reached in 9.9s
Mission complete for "Test Subject": 8/8 waypoints reached
```

## Failure handling

When Nav2 aborts or rejects a goal, the node logs it, skips that waypoint and carries on. From a run where the controller could not get through a narrow gap:

```
Waypoint 2 FAILED after 61.4s (status 6), skipping
Navigating to waypoint 3/4: (-0.5, -0.5)
Waypoint 3 reached in 10.7s
Mission complete: 3/4 waypoints reached
```

## Roadmap

Next, this project grows into a search-and-rescue robot for terrain that's hard for people to reach:

- [x] One-command launch file
- [x] Search grid generator: area bounds + spacing → automatic sweep waypoints
- [x] `/start_mission` service to start missions at runtime without relaunching
- [ ] Detection events that pause the robot and log coordinates
- [ ] Voice, sound and person detection, then deployment on a Raspberry Pi robot

## Author

Rudra Bhosale

## License

© 2026 Rudra Bhosale. All rights reserved. Shared for portfolio viewing only. No permission is granted to use, copy, modify, or distribute this code.
