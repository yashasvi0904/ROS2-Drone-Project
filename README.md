# Autonomous Drone Navigation & Tracking (ROS2)

A simulated drone that flies by itself. It can do two things:

1. **Fly to a goal** you choose, finding its own way around obstacles.
2. **Find and follow a moving car** using its camera.

Built with **ROS2 Humble, Gazebo, Python and OpenCV** on Ubuntu 22.04.

### Flying to a goal

![The drone flies around pillars and walls to reach a goal](docs/navigation.gif)

### Following a car

![The drone follows a red car around a road](docs/tracking.gif)

*The yellow line shows the drone's path. It was added to the video afterwards.*

## Contents

- [Features](#features)
- [Install](#install)
- [Run](#run)
- [How it works](#how-it-works)
- [Project structure](#project-structure)
- [Results](#results)
- [Change the settings](#change-the-settings)
- [Fix common problems](#fix-common-problems)
- [Limitations and next steps](#limitations-and-next-steps)

## Features

- Automatic take-off, hovering and landing
- New goals accepted at any time, even in mid-flight
- A map of the surroundings, built live from the lidar
- Avoids walls, pillars, dead ends and a moving obstacle
- Detects the car by colour, shape and real-world size
- Keeps following when the car is hidden for a few seconds under a bridge
- Searches for the car if it gets lost

## Install

You need **Ubuntu 22.04** with
[ROS2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) installed.
Windows works too, through WSL2 (see [Fix common problems](#fix-common-problems)).

**1. Install the required packages**

```bash
sudo apt update
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-xacro \
  ros-humble-vision-msgs python3-colcon-common-extensions python3-opencv
```

**2. Get the code.** Put this repository in your home folder as `~/drone_ws`.

**3. Build it**

```bash
cd ~/drone_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

You should see `Summary: 3 packages finished`.

**4. Set up your terminal.** Run these lines in every new terminal, or add them to the end of
`~/.bashrc` so it happens automatically:

```bash
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash
source ~/drone_ws/install/setup.bash
```

## Run

Run one mission at a time. Press `Ctrl+C` to stop it before starting the other.

### Mission 1: fly to a goal

```bash
ros2 launch drone_autonomy navigation.launch.py
```

The drone takes off and hovers at 2 m. Now give it a goal in one of two ways:

- **With the mouse:** click **2D Goal Pose** in RViz, then click and drag on the map.
- **From a second terminal:**

  ```bash
  ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{pose: {position: {x: 20.0, y: 0.0}}}"
  ```

RViz shows what the drone knows: obstacles in black, the live lidar in red and the planned path in
green.

![RViz showing the map and the planned path](docs/rviz_navigation.png)

### Mission 2: follow the car

```bash
ros2 launch drone_autonomy tracking.launch.py
```

The drone takes off, finds the red car and follows it. To see what the detector sees, run this in a
second terminal:

```bash
ros2 run rqt_image_view rqt_image_view /vehicle/image
```

### Other useful commands

| What | Command |
|---|---|
| Land | `ros2 service call /land std_srvs/srv/Trigger` |
| Take off again | `ros2 service call /takeoff std_srvs/srv/Trigger` |
| Run without the Gazebo window (faster) | add `gui:=false` to a launch command |
| Start out of sight of the car | add `x:=-8.0 y:=-13.0` to the tracking command |
| Run the tests | `cd ~/drone_ws/src/drone_autonomy && python3 -m pytest test` |

## How it works

Each mission has its own "brain" that decides where to fly. Both send a speed command to the same
flight controller, which keeps the drone stable.

```mermaid
flowchart LR
    L["Lidar"] --> N["go_to_goal<br/>map, plan, avoid"]
    C["Downward camera"] --> D["vehicle_detector<br/>find the car"]
    D --> F["vehicle_follower<br/>predict and follow"]
    N -- "speed command" --> FC["flight_controller"]
    F -- "speed command" --> FC
    FC -- "thrust and torque" --> G["Drone in Gazebo"]
```

### Flying to a goal

1. **Map.** Every lidar scan is added to a grid that marks which areas are free or blocked.
2. **Plan.** The A* algorithm finds a short path through the free areas. It plans again twice per
   second, and immediately if something blocks the path.
3. **Stay safe.** The closer an obstacle is, the slower the drone may fly towards it. If something
   comes too close, the drone backs away.

### Following the car

1. **Find red areas.** OpenCV keeps only the red pixels in the camera image.
2. **Check the size.** The drone knows its height, so it can work out how big each red area really
   is. Only something the size of a car counts, so red barrels and barriers are ignored.
3. **Locate it.** The car's position in the image is converted to a position on the ground.
4. **Predict.** A Kalman filter estimates the car's position and speed, so the drone knows where to
   go even when the car is hidden.

The follower is always in one of three states:

| State | Meaning |
|---|---|
| `TRACK` | The car is visible and the drone is following it |
| `COAST` | The car is hidden, so the drone follows the prediction |
| `SEARCH` | The car is lost, so the drone flies in a growing spiral to find it |

### Keeping the drone stable

The flight controller runs 100 times per second. It compares the wanted speed with the real speed,
works out how far the drone should tilt, and calculates the thrust and torque needed to get there.

## Project structure

```
drone_ws/src/
├── drone_description/    the drone: 3D model and sensors (Xacro)
├── drone_gazebo/         the worlds, the car and the moving pillar
└── drone_autonomy/       the Python code
    ├── drone_autonomy/   nodes and algorithms
    ├── config/           settings for both missions
    ├── launch/           start files for both missions
    └── test/             unit tests
```

Good files to start reading:

| File | What it does |
|---|---|
| `avoidance.py` | Follows the path and keeps a safe distance |
| `path_planner.py` | A* path planning |
| `obstacle_map.py` | Builds the map from lidar scans |
| `vision.py` | Finds the car in the image |
| `target_filter.py` | Kalman filter that predicts the car's movement |
| `attitude_control.py` | Keeps the drone stable |

<details>
<summary><b>List of ROS2 topics</b></summary>

| Topic | Type | Purpose |
|---|---|---|
| `/goal_pose` | `geometry_msgs/PoseStamped` | Where to fly |
| `/cmd_vel` | `geometry_msgs/Twist` | Speed command |
| `/wrench` | `geometry_msgs/Wrench` | Thrust and torque |
| `/odom` | `nav_msgs/Odometry` | Position and speed of the drone |
| `/flight_state` | `std_msgs/String` | `IDLE`, `TAKEOFF`, `FLYING` or `LANDING` |
| `/goal_reached` | `std_msgs/Bool` | Whether the goal was reached |
| `/map` | `nav_msgs/OccupancyGrid` | Obstacle map |
| `/planned_path` | `nav_msgs/Path` | Planned path |
| `/vehicle/detection` | `vision_msgs/Detection2D` | Car position in the image |
| `/vehicle/image` | `sensor_msgs/Image` | Camera image with the detection drawn in |
| `/vehicle/estimate` | `geometry_msgs/PoseStamped` | Estimated car position |
| `/follow_state` | `std_msgs/String` | `TRACK`, `COAST` or `SEARCH` |
| `/scan`, `/imu`, `/gps/fix`, `/sonar` | `sensor_msgs` | Sensors |
| `/front_camera/image_raw`, `/down_camera/image_raw` | `sensor_msgs/Image` | Cameras |

</details>

## Results

Measured in simulation:

| Test | Result |
|---|---|
| 18 goals in a row, with a moving obstacle | All reached, no collisions |
| Flight through the 20 m obstacle course | About 18 seconds |
| Closest distance to a wall | 0.83 m |
| Closest distance to the moving pillar | 0.62 m |
| Distance from the car while following (3 laps) | 0.18 m on average, 1.0 m at most |

Obstacle distances are measured from the drone's centre. Its rotors reach out 0.5 m. Results vary
slightly between runs.

## Change the settings

Edit the files in `src/drone_autonomy/config/`, then start the mission again. If you built without
`--symlink-install`, rebuild first.

| To change | Edit |
|---|---|
| Flying speed | `max_speed` in `navigation.yaml` |
| Distance kept from obstacles | `min_clearance` and `safe_distance` in `navigation.yaml` |
| Height above the car | `follow_height` in `tracking.yaml` |
| Car speed | `speed` in `tracking.yaml` |
| Shade of red to detect | `hue_low` and `hue_high` in `tracking.yaml` |

To fly a fixed route, add this under `/go_to_goal` → `ros__parameters` in `navigation.yaml`:

```yaml
    waypoints: [10.0, -4.0, 2.0, 20.0, 0.0, 2.5, 0.0, 0.0, 2.0]   # x, y, z for each point
    loop: true
```

## Fix common problems

<details>
<summary><b>Gazebo or RViz crashes with "exit code -11" (common on Windows/WSL)</b></summary>

The graphics driver is crashing. Draw on the CPU instead:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
```

Add both lines to `~/.bashrc` to make this permanent.

</details>

<details>
<summary><b>"exit code 255" or "Entity [drone] already exists"</b></summary>

Another simulation is still running. Press `Ctrl+C` in its terminal, then run:

```bash
pkill -9 -f "ros2 launch"
pkill -9 -f lib/drone_autonomy
killall -9 gzserver gzclient rviz2
```

</details>

<details>
<summary><b>"Package 'drone_autonomy' not found" or "0 packages finished"</b></summary>

Build from inside the `drone_ws` folder, then load the result:

```bash
cd ~/drone_ws
colcon build --symlink-install
source install/setup.bash
```

</details>

<details>
<summary><b>Gazebo hangs when it starts</b></summary>

Run `source /usr/share/gazebo/setup.bash` in that terminal, then launch again.

</details>

<details>
<summary><b>The simulation is slow</b></summary>

Add `gui:=false` to the launch command and watch in RViz instead.

</details>

## Limitations and next steps

- **Exact position:** the drone uses its true position from Gazebo. A real drone would have to
  estimate it, so combining the GPS and IMU data is the natural next step.
- **Flat navigation:** the drone flies around obstacles, not over or under them.
- **Space around goals:** a goal needs about 1 m of free space around it. If the drone can't reach
  it, it gives up after 10 seconds.
- **One kind of car:** the detector only looks for a red car of a known size.

## Credits

The drone model comes from
[hector_quadrotor](https://github.com/tu-darmstadt-ros-pkg/hector_quadrotor) by TU Darmstadt, under
the BSD licence. The rest of this project is under the [MIT licence](LICENSE).
