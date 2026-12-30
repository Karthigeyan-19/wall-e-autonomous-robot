# WALL-E Nav2 V4 — conservative speed and acceleration tuning

Based on the successful six-object ROS 2 Jazzy/Nav2 simulation using `trash_nav2.launch.py` and the previous arena-wall / collision-footprint accuracy patch.

## Scope / safety

- Only edits `src/wall_e_description/config/nav2_trash_params.yaml`.
- **No changes** to robot URDF, STL meshes, Gazebo world, collision footprint, AMCL, Nav2 maps, litter placement, obstacle stop, collection software or controller geometry.
- Keeps collision detection, approach-speed scaling, emergency obstacle-stop logic, and goal tolerances intact.
- Validates the existing 7 settings before writing. If the existing configuration differs from the known V3 state, it aborts without overwriting anything.
- Automatically makes a timestamped `.bak.v4_*` copy of the original Nav2 YAML before applying.

## Changes

| Setting | V3 | V4 |
| --- | --- | --- |
| Regulated PP `desired_linear_vel` | 0.16 m/s | 0.20 m/s |
| Regulated PP `rotate_to_heading_angular_vel` | 0.45 rad/s | 0.50 rad/s |
| Recovery `max_rotational_vel` | 0.55 rad/s | 0.60 rad/s |
| Velocity smoother max forward speed | 0.16 m/s | 0.20 m/s |
| Velocity smoother max yaw speed | 0.55 rad/s | 0.60 rad/s |
| Velocity smoother forward accel | 0.40 m/s² | 0.55 m/s² |
| Velocity smoother forward decel magnitude | 0.40 m/s² | 0.55 m/s² |
| Velocity smoother yaw accel/decel magnitude | 1.00 rad/s² | 1.30 rad/s² |

## Install

Close the running Gazebo process with Ctrl+C and download the zip to `~/Downloads`.

```bash
cd ~/wall_e_ws
unzip -o ~/Downloads/wall_e_speed_v4.zip -d .
source /opt/ros/jazzy/setup.bash
python3 speed_tuning_v4/apply_speed_tuning.py --dry-run
python3 speed_tuning_v4/apply_speed_tuning.py
colcon build --packages-select wall_e_description --symlink-install
source install/setup.bash
ros2 launch wall_e_description trash_nav2.launch.py
```

## Monitor (separate terminal)

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
ros2 topic echo /trash/status std_msgs/msg/String
```

You can also check the velocity limit parameter:

```bash
ros2 param get /velocity_smoother max_velocity
ros2 param get /velocity_smoother max_accel
```

## Restore V3 if accuracy deteriorates

Stop Gazebo (`Ctrl+C`) and run:

```bash
cd ~/wall_e_ws
python3 speed_tuning_v4/apply_speed_tuning.py --restore
source /opt/ros/jazzy/setup.bash
colcon build --packages-select wall_e_description --symlink-install
source install/setup.bash
ros2 launch wall_e_description trash_nav2.launch.py
```

The code is statically tested on the supplied V3 Nav2 YAML. Full Gazebo runtime validation needs to be done on the Ubuntu machine. Run the same six-object mission, confirm all 6 virtual collections, and compare travel time and clearance. If WALL-E overshoots or gets near a wall, restore the previous working settings.
