# WALL-E: Nav2 trash-collection simulation (ROS 2 Jazzy)

## What's included

This is an **additive** patch for the existing working `~/wall_e_ws` from the previous WALL-E trash collection demo. It adds a second launcher and a separate Python package:

- `src/wall_e_description/launch/trash_nav2.launch.py`: Gazebo + *Nav2* + AMCL + existing obstacle-stop node + Nav2 mission.
- `src/wall_e_description/config/nav2_trash_params.yaml`: Nav2 controller, planner, costmaps, AMCL, action navigator, velocity smoother.
- `src/wall_e_description/config/trash_arena_map.{pgm,yaml}`: known map generated from the existing 9 x 7 m Gazebo test arena boundaries.
- `src/wall_e_nav2/`: new ROS 2 Python package that sends Nav2 `NavigateToPose` actions and validates pickup proximity.

**No existing files are replaced:** not the meshes, Xacro, controllers, safety node, existing `trash_collection.launch.py`, or existing successful `wall_e_trash` mission. The original test remains runnable.

## Install and launch

**1. Stop the earlier Gazebo launch** with Ctrl+C in its own terminal.

**2. Install Nav2 packages if not already installed** (requires network and sudo):

```bash
sudo apt update
sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

**3. Unzip on top of your existing workspace** (do not unzip to a new `wall_e_ws` directory):

```bash
cd ~/wall_e_ws
unzip ~/Downloads/wall_e_nav2_patch.zip -d .
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch wall_e_description trash_nav2.launch.py
```

This is a **different** launcher from `trash_collection.launch.py`. Do **not** run both at once.

The Nav2 stack starts after the robot and controllers are given time to launch. The mission waits for `/navigate_to_pose` and the `map -> odom -> base_link` TF; it can take some time for those to become active.

## What to expect

1. Gazebo loads the same trash-collection arena and unchanged WALL-E model.
2. Nav2 map server loads the prebuilt arena boundary map, then AMCL localizes the robot using `/scan` and `/diff_drive_controller/odom`.
3. A Nav2 action client navigates toward a standoff pose for the blue bottle, then the other five litter objects.
4. On a **successful Nav2 action**, the mission checks **localized position and orientation** relative to the actual trash coordinates. Only when both are within tolerance does it request Gazebo model removal.
5. `/trash/status` and `/trash/collected_count` provide progress. If navigation or pickup validation fails three times, the mission **halts rather than falsely reporting success**.

**Important limitations:** The six trash object positions are still predefined in `wall_e_trash.mission_core` (not learned from the camera). Pickup is virtual Gazebo model removal; the unchanged arms do not grab the objects. Obstacles at heights below the existing laser scan plane may not appear in LiDAR. This map/AMCL approach does not run SLAM during this test.

## ROS 2 topic chain

```text
Nav2 controller / behavior_server
         |
         v
    /cmd_vel_nav  (TwistStamped)
         |
         v
  Nav2 velocity smoother
         |
         v
    /cmd_vel_raw  (TwistStamped)
         |
         v
 /wall_e_obstacle_stop  [existing safety node]
         |
         v
 /diff_drive_controller/cmd_vel
         |
         v
      ROS 2 control wheels
```

The old mission does **not** start, preventing two autonomous nodes from commanding the robot simultaneously.

## Diagnosing any startup issue

In a second terminal while Gazebo is open:

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
ros2 node list
ros2 lifecycle get /amcl
ros2 lifecycle get /bt_navigator
ros2 action list | grep navigate_to_pose
ros2 topic echo /trash/status --once
ros2 topic echo /trash/collected_count --once
ros2 topic info /cmd_vel_raw -v
```

If status says `WAITING_MAP`, check that `/map` and `map -> odom` exist:

```bash
ros2 topic list | grep -E '^/map$|^/scan$|^/tf$'
ros2 run tf2_ros tf2_echo map base_link
```

If status says `WAITING_NAV2`, inspect the Gazebo launch terminal for Nav2 node/lifecycle errors, especially controller plugin loading or missing apt packages. If status is `HALTED`, share the displayed error and the Gazebo terminal log; it deliberately does not fake collection.

## Validation performed before delivery

- Python source and launch file syntax compiled successfully.
- YAML configuration parsed successfully.
- Pure-geometry unit tests passed.
- Map dimensions, origin and sampled approach positions verified.
- Original files checked to be absent from the patch payload.
- **Not runtime-tested in Gazebo** here: ROS 2 Jazzy/Gazebo are not installed in the creation environment. Your Ubuntu machine is needed for the integration test.
