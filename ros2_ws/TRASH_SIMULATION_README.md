# WALL-E Trash Collection Simulation — ROS 2 Jazzy / Gazebo

## What this patch changes

**No changes to the robot design.** The existing `wall_e.urdf.xacro`, all STL meshes,
`controllers.yaml`, original warehouse Gazebo launch/world, SLAM config, and saved maps
remain untouched.

This is a **deterministic simulated collection demo** in a new open arena. Its six
litter targets come from known SDF positions. The robot drives using wheel odometry,
keeps LiDAR safety active, stops within ~0.55m of each item, asks Gazebo to remove
that item and increments the count *only after the remove service confirms success*.

The camera node reports rough RGB color observations from real Gazebo frames; its
output is **not** used for goal selection, and is **not a trained AI detector**.
This initial demo also does **not** run Nav2/SLAM, global path planning, or sorting.
It is designed for the unobstructed test arena; when blocked it stops safely.

## Install as an overlay onto your existing ~/wall_e_ws

Keep a backup of your existing workspace. The patch ZIP uses paths relative to
`~/wall_e_ws` and only adds new files.

```bash
cd ~/wall_e_ws
unzip -o ~/Downloads/wall_e_trash_patch.zip -d ~/wall_e_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch wall_e_description trash_collection.launch.py
```

For manual monitoring in another sourced terminal:

```bash
ros2 topic echo /trash/status
ros2 topic echo /trash/collected_count
ros2 topic echo /trash/camera_colors
```

You should see the new arena, WALL-E moving toward six colored small litter objects,
and those objects disappearing as the mission acknowledges each pickup. The existing
robot model is reused exactly.

## Troubleshooting

1. Use **ROS 2 Jazzy**, the version identified in your archived build logs.
2. Do not run `keyboard_teleop` simultaneously with the autonomous mission: both
   would publish to `/cmd_vel_raw`.
3. If `WAITING` persists, check live odometry and scan:
   ```bash
   ros2 topic hz /diff_drive_controller/odom
   ros2 topic hz /scan
   ros2 control list_controllers
   ```
   Both joint_state_broadcaster and diff_drive_controller should be active.
4. If pickups fail, Gazebo needs its UserCommands system service:
   ```bash
   gz service -l | grep /world/trash_collection/remove
   ```
5. To manually verify the camera feed:
   ```bash
   ros2 topic hz /camera/image_raw
   ```
6. For `gazebo` display issues, check `gz sim` separately and inspect the ROS launch output.
7. If `ros2 launch` cannot find the new files, rebuild after unpacking and
   reopen a terminal or re-source `install/setup.bash`.
8. If the robot does not translate after its controller is active, examine the
   original Gazebo drive/wheel configuration; it is not modified by the patch.

## Acceptance criteria

- A successful `colcon build` for both original packages and `wall_e_trash`.
- Both `/diff_drive_controller/odom` and `/scan` publish in Gazebo.
- The robot navigates to the six known coordinates in an open arena.
- Gazebo's `/world/trash_collection/remove` confirms each deletion.
- `/trash/collected_count` reaches 6, `/trash/remaining` reaches 0,
  `/trash/status` reports `COMPLETE`.

**Validation limit:** Source and XML can be checked without ROS installed, but an
actual Gazebo simulation run must be performed on the target Ubuntu/ROS machine.
