# Level 2 Autonomous Driving Test Bed

A scaled vehicle project combining CAD and hardware references with ROS 2
software. Its **Gazebo simulation** demonstrates LiDAR obstacle detection,
adaptive cruise control (ACC), reactive obstacle avoidance with lane return,
and a front camera; RViz2 displays the simulated vehicle, its LiDAR scan,
camera image and driven path.

> **Hardware vs. simulation.** The prototype photos and CAD below show the
> physical 1:10 scale vehicle. Everything under *Simulation* is a **software
> simulation of that project** (ROS 2 Humble + Gazebo Fortress). It does not
> control the physical vehicle.

## Vehicle preview

| Prototype | CAD assembly |
|---|---|
| ![Vehicle front view](docs/assets/prototype/vehicle-front-view.jpg) | ![CAD assembly render](docs/assets/prototype/cad-assembly-render.jpg) |

More views, circuit reference, and the STEP/STL chassis files are in
[`docs/`](docs/hardware-reference.md).

## Simulation (Gazebo + RViz2)

| Gazebo world | RViz2 (scan, true path vs. odometry path) |
|---|---|
| ![Gazebo simulation](docs/assets/simulation/gazebo-world.gif) | ![RViz2 view](docs/assets/simulation/rviz-3d-view.gif) |

| Simulated front camera (320x240, 15 Hz) |
|---|
| ![Camera view](docs/assets/simulation/camera-view.gif) |

Full-quality clips are in [`docs/assets/simulation/`](docs/assets/simulation/).

**What the simulated car does on the test track**

- Detects obstacles in a narrow driving corridor from the 2D LiDAR.
- Steers around two cones and a stationary lead vehicle by picking the free
  gap that needs the smallest turn, creeping slowly while it passes.
- Returns to the lane centre line afterwards, slowing down while it is turned
  away from the lane.
- ACC slows the car as the gap to an obstacle shrinks.

Details, results and **known limitations** are in
[`docs/simulation.md`](docs/simulation.md). Node behaviour and ROS topics are
in [`docs/software-architecture.md`](docs/software-architecture.md).

## Requirements

- Ubuntu 22.04 with ROS 2 Humble
- Gazebo Fortress / Ignition Gazebo (`ign gazebo`)
- `ros_gz`, `xacro`, `robot_state_publisher`, and `rviz2`

Install any missing ROS dependencies from the package manifest:

```bash
source /opt/ros/humble/setup.bash
cd ~/adas_ws
rosdep install --from-paths src --ignore-src -r -y
```

## Build and run

```bash
cd ~/adas_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select adas_vehicle
source install/setup.bash
ros2 launch adas_vehicle adas_vehicle.launch.py
```

The launch file starts Gazebo in server/headless mode to reduce graphics-memory
use, bridges simulation topics to ROS 2, spawns the vehicle and ADAS nodes, and
opens RViz. To open the Gazebo window, run `ign gazebo -g` in a second
terminal once the launch is up. To run without RViz (saves RAM):

```bash
ros2 launch adas_vehicle adas_vehicle.launch.py launch_rviz:=false
```

A lightweight camera viewer: `ros2 run rqt_image_view rqt_image_view`.
Tune node parameters in
[`src/adas_vehicle/config/adas_vehicle_params.yaml`](src/adas_vehicle/config/adas_vehicle_params.yaml).

## Package layout

- `adas_vehicle/` - obstacle detection, ACC, obstacle avoidance, lane return,
  vehicle command nodes, and a path publisher for RViz
- `config/` - ROS 2 node parameters
- `launch/` - Gazebo, ROS-Gazebo bridge, RViz, and node startup
- `rviz/` - robot, TF, LiDAR, camera and path visualization
- `urdf/` - Xacro description and Gazebo sensor/drive plugins
- `worlds/` - Gazebo test environment
- `tools/` - data logger for evaluating a run
- `docs/` - hardware reference, simulation notes, STEP/STL chassis models,
  project images, and circuit

The Xacro files are the Gazebo simulation model. The STEP is the mechanical
assembly; the STL is its tessellated mesh export. These are separate from the
Gazebo vehicle model. See the hardware notes for dimensions and limitations.

The package maintainer and contact fields still need your details before
publishing.
