# AMR Navigation Module Simulation

A ROS 2 Humble / Gazebo environment for autonomous mobile robot (AMR) navigation module training, covering simulation, SLAM, and navigation.

<p align="center">
  <img src="./images/amr-field-final.png" width="65%" alt="AMR Simulation">
</p>

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- RViz2
- Cartographer
- SLAM Toolbox

## Installation

Clone the repository and copy the ROS 2 packages into your workspace.

```bash
cd ~
git clone https://github.com/ChiaweiYu0824/AMR-Navigation-Module-Simulation.git

cd ~/ros2_ws/src
cp -r ~/AMR-Navigation-Module-Simulation/src/. ~/ros2_ws/src/
```

### Install Dependencies

```bash
source /opt/ros/humble/setup.bash

sudo apt update
sudo apt install python3-rosdep python3-colcon-common-extensions ros-humble-xacro
```

If rosdep has not been initialized:

```bash
sudo rosdep init
```

```bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

### Script Permissions

```bash
cd ~/ros2_ws
find src -type f \( -name "*.py" -o -name "*.sh" \) -exec chmod +x {} +
```

### Build

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Unless your `.bashrc` already does it, source the workspace in each new terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

## 1. Simulation

Launch the 400 × 400 field:

```bash
ros2 launch amr_sim site.launch.py world:=$HOME/ros2_ws/src/amr_sim/worlds/Map_400x400.world
```

![Gazebo Simulation](./images/gazebo-map-400x400.png)

Or launch the default world:

```bash
ros2 launch amr_sim site.launch.py
```

## 2. SLAM

Keep Gazebo running. In another terminal, start either Cartographer or SLAM Toolbox.

### Cartographer

```bash
ros2 launch amr_slam cartographer.launch.py use_sim_time:=true
```

### SLAM Toolbox

```bash
ros2 launch amr_slam slam_toolbox.launch.py use_sim_time:=true
```

![SLAM](./images/slam-start.png)

### Keyboard Control

In another terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

<p align="center">
  <img src="./images/keyboard-teleop.png" width="500">
</p>

Drive the robot around the field and watch the map build in RViz2.

![SLAM Map](./images/slam-map.png)

## 3. Save the Map

With SLAM still running, open another terminal:

```bash
ros2 run nav2_map_server map_saver_cli \-f ~/ros2_ws/src/amr_pkg/maps/Map_400x400
```

![Map Saver](./images/map-saver.png)

This creates two files:

- `Map_400x400.pgm`
- `Map_400x400.yaml`

<p align="center">
  <img src="./images/map-preview.png" width="400">
</p>

## 4. Navigation

The repository includes a prebuilt map, so you can skip SLAM if you only want to test navigation.

Stop SLAM and keyboard control, but keep Gazebo running.

```bash
ros2 launch amr_pkg navigation.launch.py rviz:=true map:=$HOME/ros2_ws/src/amr_pkg/maps/Map_400x400.yaml use_sim_time:=true
```

![Navigation](./images/navigation-rviz.png)

RViz2 is off by default; `rviz:=true` turns it on. To use a different map, change the `map` argument.

The navigation module has its own localization, A* path planning, and motion control.

![Navigation Path](./images/navigation-path.png)

To check the robot's current position and orientation:

```bash
ros2 topic echo /amr_pose
```

## 5. Python Example

Keep Gazebo and the navigation module running.

```bash
python3 ~/ros2_ws/src/amr_pkg/src/amr_pkg/main_400x400.py
```

<p align="center">
  <img src="./images/python-example.png" width="500">
</p>

### Control Functions

| Function | Description |
| --- | --- |
| `amr.set_goal(x, y, r)` | Set the initial pose (m, degrees). This is not a navigation goal. |
| `amr.navigate(x, y, qx, qy, qz, qw)` | Navigate to a target position and orientation |
| `amr.move(x, y, r)` | Relative movement (cm, degrees) |
| `amr.stop()` | Stop the robot |

### Relative Movement

In `move()`, positive `y` is to the right and positive `r` turns right.

```python
amr.move(50, 0, 0)    # Forward 50 cm
amr.move(-50, 0, 0)   # Backward 50 cm

amr.move(0, 30, 0)    # Right 30 cm
amr.move(0, -30, 0)   # Left 30 cm

amr.move(0, 0, 90)    # Turn right 90 degrees
amr.move(0, 0, -90)   # Turn left 90 degrees

amr.stop()
```

### Navigation Example

```python
from time import sleep
from amr_pkg import *

map_path = 'amr_pkg/maps/Map_400x400.yaml'

param = Param(
    linear_vel=0.45,
    angular_vel=0.8,
    xy_tolerance=0.10,
    yaw_tolerance=0.15,
)

def main():
    amr.set_goal(0, 0, 0)
    amr.navigate(2.863, 0.111, 0, 0, 0.012, 0.999)
    sleep(1)
    amr.navigate(1.370, -1.057, 0, 0, 0.0754, 0.997)
    sleep(1)
    amr.navigate(0.063, -0.772, 0, 0, 0.735, 0.677)
    sleep(1)
    amr.navigate(3.038, -2.704, 0, 0, -0.672, 0.739)
    amr.stop()

if __name__ == "__main__":
    main()
```

### Parameters

| Parameter | Value | Unit |
| --- | --- | --- |
| `linear_vel` | 0.45 | m/s |
| `angular_vel` | 0.8 | rad/s |
| `xy_tolerance` | 0.10 | m |
| `yaw_tolerance` | 0.15 | rad |

You can change these in the Python example.

## Simulation Field

<p align="center">
  <img src="./images/field-model.png" width="85%">
</p>

## Robot Coordinate Frames

<p align="center">
  <img src="./images/robot-tf-original.png" width="500">
</p>


## Repository Structure

```text
AMR-Navigation-Module-Simulation/
├── code/
│   └── src/
│       ├── amr_pkg/
│       ├── amr_sim/
│       └── amr_slam/
├── images/
└── README.md
```

| Package | Description |
| --- | --- |
| `amr_pkg` | Localization, path planning, navigation, and motion control |
| `amr_sim` | Gazebo simulation, robot model, sensors, and simulation fields |
| `amr_slam` | Cartographer and SLAM Toolbox |
