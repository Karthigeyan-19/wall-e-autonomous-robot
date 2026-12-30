# WALL-E V7.1 — bounded camera search when vision sees no new litter

## Cause and scope

In V7, `WAITING_VISION` means it has no sufficiently stable camera-derived target, and it produces no movement commands. Gazebo's drive controller will safely brake after its velocity command timeout. The original V7 deliberately had no scanning behavior.

This patch modifies ONLY:

- `src/wall_e_v7/wall_e_v7/vision_nav_node.py`
- `src/wall_e_v7/launch/vision_nav.launch.py`

No robot model, meshes, collision footprint, V4 collection mission, Nav2 parameters, map, or camera calibration changes. It is a software-only stage to test camera-directed searching; **it does not delete/collect models and does not patrol**.

## Behavior

- No motion by default.
- `enable_motion:=true enable_search:=true` explicitly allows both camera-derived Nav2 goals and a bounded camera search.
- If fresh V6 `/trash/vision/map_targets` messages exist but contain no *unvisited* targets, the robot asks Nav2's collision-checked `Spin` action to rotate **30 degrees**.
- After each step it pauses for **2.5 s** to let camera coordinates stabilize (V7 requires 4 detections within 20 cm during 2.5 s).
- It tries at most **12 steps (one turn)**, then reports `SEARCH_EXHAUSTED`, *not* success.
- If `/trash/vision/map_targets` is not publishing fresh valid data, the robot **does not spin**; it reports `WAITING_VISION_FEED`.
- If projected objects exist but do not stabilize, it reports `WAITING_VISION_UNSTABLE`. It does not randomly drive or loosen thresholds.
- If Nav2 rejects a spin/collision check fails, search aborts with `SEARCH_UNAVAILABLE`.

## Install and run

Stop V7 launch first using Ctrl+C. Keep your V4/V6 backup.

```bash
cd ~/wall_e_ws
mkdir -p ~/wall_e_ws_backups/v7_before_scan
cp src/wall_e_v7/wall_e_v7/vision_nav_node.py \
  ~/wall_e_ws_backups/v7_before_scan/
cp src/wall_e_v7/launch/vision_nav.launch.py \
  ~/wall_e_ws_backups/v7_before_scan/
unzip -o ~/Downloads/wall_e_v7_scan_fix.zip -d .
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wall_e_v7
source install/setup.bash
ros2 launch wall_e_v7 vision_nav.launch.py enable_motion:=true enable_search:=true
```

In a second terminal (with the same ROS_DOMAIN_ID and discovery settings):

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
ros2 topic echo /trash/v7/status
```

Expect `SCANNING`, `SCAN_PAUSE`, `NAVIGATING_VISION`, or one of the diagnostic wait statuses. Watch it for clearance and stop Gazebo if movement appears unsafe. **V7.1 has not been tested in live Gazebo in the authoring environment.**

If you see `WAITING_VISION_FEED`, inspect:

```bash
ros2 topic info /trash/vision/map_targets -v
ros2 topic echo /trash/vision/detections --once
ros2 topic echo /trash/vision/map_targets --once
ros2 action list | grep -E '/spin|navigate_to_pose'
```

If the feed is missing or target detection always empty even when litter is clearly in the robot camera, inspect camera imagery, TF and detector/projector instead of forcing motion.

## Restore V7

```bash
cd ~/wall_e_ws
cp ~/wall_e_ws_backups/v7_before_scan/vision_nav_node.py src/wall_e_v7/wall_e_v7/
cp ~/wall_e_ws_backups/v7_before_scan/vision_nav.launch.py src/wall_e_v7/launch/
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wall_e_v7
source install/setup.bash
```
