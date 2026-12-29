#!/usr/bin/env python3
"""Add a low-resolution front camera + path publisher to ~/adas_ws.

Safe to run more than once. Put this file and path_publisher_node.py in the
same folder, then run:   python3 patch_camera.py
Edits (each skipped if already done): urdf camera link, Gazebo camera sensor,
bridge lines, path node entry point, launch entry. A .bak copy is made of
every file the first time it is changed.
"""
import os
import shutil
import sys

ROOT = os.path.expanduser('~/adas_ws/src/adas_vehicle')
HERE = os.path.dirname(os.path.abspath(__file__))
problems = []


def edit(rel, marker, anchor, new, before=False):
    path = os.path.join(ROOT, rel)
    text = open(path).read()
    if marker in text:
        print('already done :', rel, '->', marker)
        return
    if anchor not in text:
        problems.append((rel, anchor))
        return
    if not os.path.exists(path + '.bak'):
        shutil.copy(path, path + '.bak')
    text = text.replace(anchor, (new + anchor) if before else (anchor + new), 1)
    open(path, 'w').write(text)
    print('patched      :', rel, '->', marker)


# 1. camera link + joint (URDF). Below the lidar scan plane so it is not seen.
edit('urdf/vehicle.urdf.xacro', 'camera_link',
     '  <xacro:include filename="$(find adas_vehicle)/urdf/vehicle.gazebo.xacro"/>',
     '''  <!-- ===================== Front camera ===================== -->
  <link name="camera_link">
    <visual>
      <geometry><box size="0.02 0.05 0.02"/></geometry>
      <material name="camera_black"><color rgba="0.02 0.02 0.02 1.0"/></material>
    </visual>
    <inertial>
      <mass value="0.02"/>
      <inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/>
    </inertial>
  </link>
  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="camera_link"/>
    <!-- front of chassis, slightly above the roof, tilted down 8 deg.
         Top of the housing (z=0.07) stays below the lidar plane (z=0.105). -->
    <origin xyz="0.19 0 ${chassis_h/2 + 0.02}" rpy="0 0.14 0"/>
  </joint>

''', before=True)

# 2. camera sensor (Gazebo): 320x240 @ 15 Hz
edit('urdf/vehicle.gazebo.xacro', 'camera_front',
     '  <!-- ===================== Ackermann steering + drive plugin',
     '''  <!-- ===================== Front camera sensor ===================== -->
  <gazebo reference="camera_link">
    <sensor name="camera_front" type="camera">
      <always_on>true</always_on>
      <update_rate>15</update_rate>
      <visualize>false</visualize>
      <topic>camera/image_raw</topic>
      <gz_frame_id>camera_link</gz_frame_id>
      <camera>
        <horizontal_fov>1.2</horizontal_fov>
        <image>
          <width>320</width>
          <height>240</height>
          <format>R8G8B8</format>
        </image>
        <clip><near>0.05</near><far>30</far></clip>
      </camera>
    </sensor>
  </gazebo>

''', before=True)

# 3. bridge lines
edit('launch/adas_vehicle.launch.py', 'camera/image_raw',
     "'/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',\n",
     "                '/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',\n"
     "                '/camera/camera_info@sensor_msgs/msg/CameraInfo"
     "[ignition.msgs.CameraInfo',\n")

# 4. path node: copy file, entry point, launch entry
dest = os.path.join(ROOT, 'adas_vehicle', 'visualization')
os.makedirs(dest, exist_ok=True)
open(os.path.join(dest, '__init__.py'), 'a').close()
shutil.copy(os.path.join(HERE, 'path_publisher_node.py'), dest)
print('copied       : visualization/path_publisher_node.py')

edit('setup.py', 'path_publisher_node',
     "            'vehicle_controller_node = "
     "adas_vehicle.control.vehicle_controller_node:main',\n",
     "            'path_publisher_node = "
     "adas_vehicle.visualization.path_publisher_node:main',\n")

edit('launch/adas_vehicle.launch.py', "executable='path_publisher_node'",
     "        ])\n\n    rviz = Node(",
     "            Node(\n"
     "                package='adas_vehicle',\n"
     "                executable='path_publisher_node',\n"
     "                name='path_publisher_node',\n"
     "                output='screen',\n"
     "                parameters=[{'use_sim_time': use_sim_time}]),\n",
     before=True)

if problems:
    print('\nCould not patch these (anchor text not found) - send me those parts:')
    for rel, anchor in problems:
        print(' ', rel, ':', anchor.strip()[:70])
    sys.exit(1)
print('\nDone. Now:  cd ~/adas_ws && colcon build --packages-select adas_vehicle')
