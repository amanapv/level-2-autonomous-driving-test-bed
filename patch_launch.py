#!/usr/bin/env python3
"""Add the Gazebo world-pose topic to the ROS bridge in your launch file.

Safe to run more than once. Run:  python3 patch_launch.py
Only inserts one line; your other launch-file edits (e.g. ogre2) stay.
"""
import os
import sys

path = os.path.expanduser(
    '~/adas_ws/src/adas_vehicle/launch/adas_vehicle.launch.py')
text = open(path).read()
anchor = "'/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',\n"
line = ("                '/world/adas_test_track/pose/info@tf2_msgs/msg/"
        "TFMessage[ignition.msgs.Pose_V',\n")
if 'pose/info' in text:
    print('Already patched, nothing to do.')
elif anchor not in text:
    sys.exit('Could not find the /scan bridge line; send me that part of the file.')
else:
    open(path, 'w').write(text.replace(anchor, anchor + line, 1))
    print('Patched:', path)
