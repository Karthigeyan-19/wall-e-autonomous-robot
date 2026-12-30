WALL-E PRECISION APPROACH PATCH - ROS 2 Jazzy / Gazebo

Scope: software only. Replaces exactly one implementation file (mission_core.py)
and its unit tests. Robot URDF, STL meshes, Gazebo world, launch, controllers,
and obstacle safety node are unchanged.

Improvements:
- The robot must face a trash object within ~7 degrees before virtual pickup.
- The last few centimeters of approach use a finite nonzero speed; avoids stalling.
- Turn-in-place for large heading errors, slower approach when slightly off-target.
- Retains 0.55m virtual collection radius + 0.03m numerical tolerance.

Limitations: This is still odometry + fixed known coordinates, NOT Nav2,
path planning, true pickup contact, or AI trash detection. It cannot fix
wheel odometry drift or plan around obstacles. It only improves alignment and
motion of the existing open-arena demo.

Install (with Gazebo stopped):
  cd ~/wall_e_ws
  mkdir -p ~/wall_e_ws_backups
  cp src/wall_e_trash/wall_e_trash/mission_core.py ~/wall_e_ws_backups/mission_core_before_precision.py
  unzip -o ~/Downloads/wall_e_precision_patch.zip -d .
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select wall_e_trash --symlink-install
  source install/setup.bash
  ros2 launch wall_e_description trash_collection.launch.py

Note: Some simulation resets may retain an old Gazebo process. Ensure the
previous launch has been stopped before relaunching.
