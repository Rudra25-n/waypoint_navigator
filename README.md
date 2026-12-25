# ROS 2 Waypoint Navigator

A ROS 2 node that drives a simulated TurtleBot3 through a list of waypoints using the Nav2 navigation stack. It sends each goal in turn, checks the real outcome, and reports a mission summary.

[![Watch the demo on YouTube](https://img.youtube.com/vi/AupuNN1-x7s/hqdefault.jpg)](https://youtu.be/AupuNN1-x7s)

*Click the image to watch the demo.*

## What it does

- Loads a list of (x, y) waypoints from a YAML parameter file
- Sends them one at a time to Nav2's `NavigateToPose` action server
- Checks the result status of every goal, so an aborted goal is logged as a failure and skipped rather than reported as reached
- Times each leg in simulation time and prints a final success count

## How it works

Nav2 does the path planning and obstacle avoidance. This node is the mission layer on top: an action client that sends a goal, waits asynchronously for the result, then sends the next one. Before starting, it waits for the simulator's clock so that goal timestamps and timings are valid.

Note that Nav2 reports success when the robot is within its goal tolerance, which is not always the exact point requested.

## Requirements

- Ubuntu 26.04 (tested on WSL2 under Windows 11)
- ROS 2 Lyrical Luth
- Nav2 and its TurtleBot3 simulation:

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup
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

One command starts Gazebo, Nav2 and RViz, sets the robot's starting pose, and runs the mission:

```bash
ros2 launch waypoint_navigator mission.launch.py
```

The launch file sets the initial pose after 15 seconds and starts the navigator after 25 seconds, once Nav2 is active. RViz opens with a custom layout (`config/mission.rviz`) that shows only the map, robot and laser scan.

Optional arguments:

```bash
# run without the Gazebo GUI
ros2 launch waypoint_navigator mission.launch.py headless:=True

# use a different waypoint file
ros2 launch waypoint_navigator mission.launch.py waypoints:=/path/to/your_waypoints.yaml
```

## Configuration

Waypoints live in `config/waypoints.yaml` as a flat list read in x, y pairs:

```yaml
waypoint_navigator:
  ros__parameters:
    use_sim_time: true
    waypoints: [0.5, 0.5,
                0.5, -0.5,
                -0.5, -0.5,
                -0.5, 0.5]
```

## Example output

```
Loaded 4 waypoints
Navigating to waypoint1: (0.5,0.5)
Waypoint 1 reached in 2.7s
Navigating to waypoint2: (0.5,-0.5)
Waypoint 2 reached in 7.1s
Navigating to waypoint3: (-0.5,-0.5)
Waypoint 3 reached in 13.1s
Navigating to waypoint4: (-0.5,0.5)
Waypoint 4 reached in 6.8s
Mission complete: 4/4 waypoints reached
```

## Failure handling

When Nav2 aborts a goal, the node logs it, skips that waypoint and carries on. From a run where the controller could not get through a narrow gap:

```
Waypoint 2 FAILED after 61.4s (status 6), skipping
Navigating to waypoint3: (-0.5,-0.5)
Waypoint 3 reached in 10.7s
Mission complete: 3/4 waypoints reached
```

## Roadmap

Next, this project grows into a search-and-rescue robot for terrain that's hard for people to reach:

- [x] One-command launch file
- [ ] Search grid generator: area bounds + spacing → automatic sweep waypoints
- [ ] `/start_mission` service to start missions at runtime without relaunching
- [ ] Detection events that pause the robot and log coordinates
- [ ] Voice, sound and person detection, then deployment on a Raspberry Pi robot

## Author

Rudra Bhosale

## License

© 2026 Rudra Bhosale. All rights reserved. Shared for portfolio viewing only. No permission is granted to use, copy, modify, or distribute this code.
