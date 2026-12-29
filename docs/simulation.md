# Simulation notes

Software simulation of the Level 2 test bed: ROS 2 Humble, Gazebo Fortress
(Gazebo Sim 6), RViz2, Ubuntu 22.04. The physical vehicle is **not** involved.

## Test track

`adas_test_track`: a straight track with two cones (x = 9 m on the centre
line, x = 15 m offset 0.6 m) and a stationary lead-vehicle box at about
x = 24-26 m. The simulated car is 0.42 m x 0.19 m with a 0.33 m wheelbase and
a 0.4 rad steering limit.

## What was observed

From a logged run (ground-truth pose, `tools/adas_logger_truth.py`):

- the car steers around cone 1 (peak lateral offset about 0.8 m) and cone 2;
- it slows to the creep speed and passes the lead-vehicle box on its left
  (peak offset about 1.05 m, roughly 40 cm body clearance);
- afterwards it returns to the lane centre line within about +/-0.1 m.

Before the final corridor and creep-speed changes, 8 and 10 of 135 simulated
corner-approach cases stalled beside the lead box (two random seeds). After
the change none stalled. This used a separate kinematic test model, not Gazebo.
These are qualitative results from one track and a small number of runs, not a
benchmark.

## Recording a run

```bash
ros2 launch adas_vehicle adas_vehicle.launch.py launch_rviz:=false
rviz2 -d src/adas_vehicle/rviz/adas_vehicle.rviz        # second terminal
ros2 run rqt_image_view rqt_image_view                  # camera, lighter
python3 tools/adas_logger_truth.py                      # CSV log of the run
ros2 bag record -o run1 /scan /odom /tf /adas/path_true /adas/path_odom
```

Screen recordings were trimmed with `ffmpeg`.

## Known limitations

- **Lane return uses Gazebo's true pose** (`pose_source: world`). A real car
  has no such signal, so on hardware this needs camera- or map-based
  localisation. Wheel odometry alone drifts by metres in this model.
- **The camera is not used by any control algorithm yet.** Lane keeping
  (LKA) from camera lane markings is not implemented, and the track has no
  lane markings.
- **ACC is tested only against stationary obstacles.** A moving lead vehicle
  is not simulated yet.
- Steering lag (about 0.7-0.9 s) was estimated from logs; parameters are tuned
  for this model and track only.
- The LiDAR needs the `ogre2` render engine; with `ogre` all beams read
  0.08 m.
