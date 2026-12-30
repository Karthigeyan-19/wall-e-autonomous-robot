# WALL-E Nav2 accuracy fix (ROS 2 Jazzy)

This patch updates **only** the trash-collection Gazebo world and its separate Nav2 configuration. It does NOT change the URDF/Xacro, meshes, drive controllers, original waypoint mission, target locations, or map.

## Diagnosed issues

- Gazebo spawns `base_link` at z=0.36 m; `lidar_link` is at base_link + 0.23 m => LiDAR at ~0.59 m. Existing 0.44 m walls are below the scan plane, so AMCL cannot reliably use those walls to localize against the existing boundary map. The patch raises the four environment walls to **1.00 m** (centre z=0.50), keeping their x/y footprint unchanged. The existing 2D map is still valid.
- The old Nav2 footprint y=+/-0.32 m omitted the existing arms: STL bounds extend to y=+/-0.607 m. New local and global costmap footprints are x=+/-0.31 m, y=+/-0.66 m, with clearance. No robot dimensions are changed.

## Install

1. Close the **Nav2 launch** with Ctrl+C. Do not run the old and new missions simultaneously.
2. Download this ZIP to ~/Downloads/wall_e_nav2_accuracy_fix.zip.
3. Run:

```bash
cd ~/wall_e_ws
mkdir -p ~/wall_e_ws_backups/nav2_accuracy_before
cp src/wall_e_description/worlds/trash_collection.sdf ~/wall_e_ws_backups/nav2_accuracy_before/
cp src/wall_e_description/config/nav2_trash_params.yaml ~/wall_e_ws_backups/nav2_accuracy_before/
unzip -o ~/Downloads/wall_e_nav2_accuracy_fix.zip -d .
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wall_e_description wall_e_nav2 wall_e_trash
source install/setup.bash
ros2 launch wall_e_description trash_nav2.launch.py
```

## Verify in a SECOND terminal (after nodes are ready)

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
ros2 lifecycle get /amcl
ros2 lifecycle get /bt_navigator
ros2 topic echo /trash/status --once
ros2 topic echo /trash/collected_count --once
ros2 topic echo /amcl_pose --once --field pose.pose.position
```

Check that /scan has *finite* ranges rather than mostly infinity; a small Python one-shot:

```bash
python3 - <<'PYCODE'
import math, rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
n=rclpy.create_node('walle_scan_check')
result=[]
def on_scan(s):
    valid=[v for v in s.ranges if math.isfinite(v) and s.range_min<=v<=s.range_max]
    result.append((len(valid),len(s.ranges), round(min(valid),2) if valid else None))
n.create_subscription(LaserScan,'/scan',on_scan,qos_profile_sensor_data)
for _ in range(100):
    rclpy.spin_once(n,timeout_sec=0.1)
    if result:break
print('Finite LiDAR beams / total, nearest metres:',result[0] if result else 'No /scan message')
n.destroy_node();rclpy.shutdown()
PYCODE
```

If the first several trash objects collect correctly but the robot still veers towards walls, collect the mission status (`ros2 topic echo /trash/status --once`), AMCL pose, Nav2 server logs, and an RViz screenshot of the local/global costmaps. This patch addresses the *confirmed geometry mismatch*, but requires a live Gazebo test.

## Roll back

```bash
cd ~/wall_e_ws
cp ~/wall_e_ws_backups/nav2_accuracy_before/trash_collection.sdf src/wall_e_description/worlds/
cp ~/wall_e_ws_backups/nav2_accuracy_before/nav2_trash_params.yaml src/wall_e_description/config/
colcon build --symlink-install --packages-select wall_e_description
```
