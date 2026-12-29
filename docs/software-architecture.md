# Simulation software and ROS topics

This describes the **simulation** (Gazebo Fortress + ROS 2 Humble). Nothing
here drives the physical vehicle.

## Data flow

1. Gazebo publishes the virtual 2D LiDAR on `/scan`, odometry on `/odom`, the
   front camera on `/camera/image_raw` (+ `/camera/camera_info`), and the true
   vehicle pose on `/world/adas_test_track/pose/info`, all through
   `ros_gz_bridge`.
2. `obstacle_detection_node` finds the nearest LiDAR return inside a narrow
   driving corridor (+/-0.2 m wide, tapering to +/-0.125 m close to the car so
   an obstacle already alongside is not counted as "ahead") and publishes
   `/adas/obstacle_distance`, `/adas/obstacle_angle`, `/adas/obstacle_detected`.
3. `acc_node` turns the obstacle distance into a speed target on
   `/adas/acc_speed_cmd` (cruise 3.0 m/s, 1.5 s headway, 1.5 m minimum gap). It
   drops to a 0.6 m/s creep speed while avoidance is steering, stops hard below
   0.3 m, and applies the speed cap from `/adas/lane_speed_limit`.
4. `obstacle_avoidance_node` triggers at 3.5 m. It searches the forward
   +/-70 degrees for free gaps (obstacles inflated by the car's half width),
   aims for the gap needing the smallest turn and remembers its side. It
   publishes `/adas/avoidance_active` and `/adas/avoidance_steering_bias`.
   When the way is clear it steers back to the lane centre line (a speed-scaled
   law with a give-up distance, vetoed if it would turn toward an obstacle not
   yet passed) and publishes `/adas/lane_speed_limit`, which reduces speed
   when the car's heading is far from the lane direction.
5. `vehicle_controller_node` combines the avoidance bias and the ACC target
   into `/adas/throttle_cmd`, `/adas/brake_cmd`, `/adas/steering_cmd`, and a
   `geometry_msgs/msg/Twist` on `/cmd_vel` for Gazebo's Ackermann plugin.
6. `path_publisher_node` records the driven route as `/adas/path_true` (true
   pose) and `/adas/path_odom` (wheel odometry) for RViz.

The bridge also carries `/clock` and `/tf`. Default parameters are in
[`../src/adas_vehicle/config/adas_vehicle_params.yaml`](../src/adas_vehicle/config/adas_vehicle_params.yaml).

## Key topics

| Topic | Type | Source |
|---|---|---|
| `/scan` | LaserScan | Gazebo LiDAR |
| `/camera/image_raw` | Image | Gazebo camera, 320x240 @ 15 Hz |
| `/odom` | Odometry | Gazebo Ackermann plugin |
| `/adas/obstacle_distance` | Float32 | obstacle_detection_node |
| `/adas/acc_speed_cmd` | Float32 | acc_node |
| `/adas/avoidance_active` | Bool | obstacle_avoidance_node |
| `/adas/avoidance_steering_bias` | Float32 | obstacle_avoidance_node |
| `/adas/lane_speed_limit` | Float32 | obstacle_avoidance_node |
| `/adas/path_true`, `/adas/path_odom` | Path | path_publisher_node |
| `/cmd_vel` | Twist | vehicle_controller_node |

This is a research simulation, not a safety-certified driver-assistance
system. It does not include physical actuator interfaces.
