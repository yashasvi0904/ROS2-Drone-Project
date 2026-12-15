# Autonomous Drone Navigation & Tracking (ROS2)

A quadrotor simulation in **ROS2 Humble** and **Gazebo 11** (Ubuntu 22.04). The Hector drone
flies to goals you send it while avoiding obstacles, and finds and follows a moving car with an
OpenCV vision pipeline. All nodes are written in Python.

| Go-to-goal and obstacle avoidance | Vehicle detection and following |
|---|---|
| ![navigation](docs/navigation.gif) | ![tracking](docs/tracking.gif) |

(The yellow flight trail was drawn in afterwards.)

## Setup

With ROS2 Humble installed on Ubuntu 22.04 (64-bit PC; Gazebo 11 is not packaged for ARM):

```bash
sudo apt update
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-xacro \
  ros-humble-vision-msgs python3-colcon-common-extensions python3-opencv

cd drone_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

In **every** new terminal:

```bash
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash     # needed, otherwise Gazebo may hang or crash
source ~/drone_ws/install/setup.bash
```

## Run

### 1. Navigation

```bash
ros2 launch drone_autonomy navigation.launch.py
```

The drone takes off to 2 m and waits. Send a goal with the **2D Goal Pose** button in RViz, or:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{pose: {position: {x: 20.0, y: 0.0}}}"
```

![RViz](docs/rviz_navigation.png)

You can send a new goal at any time, also mid-flight. Set `z` to choose the height; 0 means 2 m.
For a fixed mission, add this to `config/navigation.yaml` under `go_to_goal`:

```yaml
    waypoints: [10.0, -4.0, 2.0, 20.0, 0.0, 2.5, 0.0, 0.0, 2.0]   # x, y, z, x, y, z, ...
    loop: true
```

### 2. Vehicle tracking

```bash
ros2 launch drone_autonomy tracking.launch.py
ros2 run rqt_image_view rqt_image_view /vehicle/image     # larger detector view
```

Add `x:=-8.0 y:=-13.0` to start out of sight of the car and watch the search pattern.

### Useful extras

```bash
ros2 service call /land std_srvs/srv/Trigger
ros2 service call /takeoff std_srvs/srv/Trigger
ros2 launch drone_autonomy navigation.launch.py gui:=false     # no Gazebo window, much lighter
cd src/drone_autonomy && python3 -m pytest test                # unit tests, no simulator needed
```

## How it works

```
                 /odom  /scan                      /cmd_vel                      /wrench
   ┌────────┐ ─────────────► ┌───────────────────┐ ────────► ┌───────────────────┐ ─────► Gazebo
   │ Gazebo │                │ go_to_goal        │           │ flight_controller │
   │        │ ─────────────► │   or              │           └───────────────────┘
   └────────┘ down_camera    │ vehicle_detector ─► vehicle_follower
                             └───────────────────┘
```

| Package | Contents |
|---|---|
| `drone_description` | Hector drone in Xacro: lidar, IMU, GPS, sonar, front and downward camera |
| `drone_gazebo` | Worlds, car and moving pillar, `sim.launch.py` |
| `drone_autonomy` | The Python nodes, their configuration, launch files and tests |

**Flight control** (`attitude_control.py`). Velocity error → wanted acceleration → add gravity →
thrust vector. Its direction gives the wanted tilt, and a second loop turns the tilt error into
torque. Force and torque go to Gazebo at 100 Hz, so the drone is really flown, not just moved.

**Navigation** (`obstacle_map.py`, `path_planner.py`, `avoidance.py`).
1. Lidar scans, corrected for the drone's tilt, build an occupancy grid.
2. A* plans on the grid twice per second and at once when the path gets blocked. Being near
   obstacles costs extra, so paths keep their distance when there is room. The map remembers
   dead ends, so the drone flies around the U-shaped wall.
3. A safety layer uses the newest scan only: the speed towards any obstacle is limited by the
   distance to it, and turns negative when something comes too close.

**Vision** (`vision.py`). Blur → HSV threshold for red (two hue ranges, because red wraps
around) → morphology → contours → rotated bounding boxes. Blobs are converted to metres with the
known height, and only car-sized ones pass. That rejects the red barrels and the barrier.

**Following** (`target_filter.py`, `vehicle_follower_node.py`). The pixel is projected to the
ground using the drone's pose when the picture was taken. A Kalman filter estimates position and
velocity. The drone flies at the car's velocity plus a correction for the remaining distance.
When the car is under the bridge it follows the prediction (`COAST`); if the car stays lost it
flies a growing spiral (`SEARCH`).

### Main topics

| Topic | Type | |
|---|---|---|
| `/goal_pose` | `geometry_msgs/PoseStamped` | input: where to fly |
| `/cmd_vel` | `geometry_msgs/Twist` | velocity command, heading frame |
| `/goal_reached`, `/navigation_status` | `std_msgs/Bool`, `String` | progress |
| `/map`, `/planned_path` | `nav_msgs/OccupancyGrid`, `Path` | shown in RViz |
| `/vehicle/detection`, `/vehicle/image` | `vision_msgs/Detection2D`, `sensor_msgs/Image` | detector output |
| `/vehicle/estimate`, `/follow_state` | `geometry_msgs/PoseStamped`, `std_msgs/String` | tracker output |
| `/scan`, `/imu`, `/gps/fix`, `/sonar`, `/front_camera/*`, `/down_camera/*` | | sensors |

## Measured in simulation

| Test | Result |
|---|---|
| 18 goals in a row on the obstacle course, many across the moving pillar's track | 18 reached, no collision |
| Closest distance from the drone's centre (rotor tips reach 0.5 m) | 0.83 m to walls, 0.62 m to the moving pillar |
| 20 m course past all obstacles | about 18 s |
| Distance between drone and car while following at 1.3 m/s, 3 laps | 0.18 m on average, 1.0 m at most |
| Error of the estimated car position | 0.05 m on average |

Measured with ROS2 Humble and Gazebo 11 on a 2-core machine without a GPU. Expect small
differences between runs.

## Limits

- The controllers use Gazebo's true pose (`/odom`). IMU, GPS and sonar are simulated and
  published but not fused. An EKF (`robot_localization`) would be the natural next step.
- Navigation is planar: the drone flies around obstacles, not over or under them.
- Goals need about 1 m of free space around them. Otherwise the drone waits 10 s and gives up.
- The detector looks for one red car of known size. Other colours: change the HSV limits in
  `config/tracking.yaml`.

## Troubleshooting

| Problem | Fix |
|---|---|
| Gazebo hangs at start or the window crashes | Source `/usr/share/gazebo/setup.bash`, then `killall -9 gzserver gzclient` |
| Slow or jerky simulation, for example in a VM | Use `gui:=false` and watch in RViz |
| `package 'drone_autonomy' not found` | Source `install/setup.bash` in this terminal |

## Credits

Airframe mesh, mass and inertia: [hector_quadrotor](https://github.com/tu-darmstadt-ros-pkg/hector_quadrotor),
TU Darmstadt, BSD licence (`src/drone_description/LICENSE.hector_quadrotor`). Everything else is
under the MIT licence.
