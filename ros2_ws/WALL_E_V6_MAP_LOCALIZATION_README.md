# WALL-E V6: camera-derived trash *position estimates* in the Nav2 map frame

## What this does

Keeps **V4 Nav2 collection mission and V5 camera colour detector unchanged in purpose**. Adds a **read-only** map-localizer that takes the V5 coloured bounding boxes, estimates their contact with the Gazebo floor from the calibrated camera rays, transforms image observations to the `map` frame using timestamp-matched TF, and publishes approximate `(x, y)` coordinates.

**Important:** It does not replace the successful V4 mission, does not send movement commands, and does not use ML. There are still six known-coordinate navigation goals from the V4 mission. The new estimated coordinates are diagnostic observations for future integration, not evidence of independent object discovery/navigation yet.

**No changes to WALL-E robot geometry, URDF, STL meshes, Nav2 parameters, controllers, map, or Gazebo world.** Changes only the existing V5 package (`wall_e_vision`) and adds one observer launch + pure geometry helper.

## Requirements

- Already installed V5 vision observer (`wall_e_vision` package) and a working V4 Nav2 launch.
- ROS 2 Jazzy, `ros-jazzy-tf2-ros`, `ros-jazzy-visualization-msgs`, `ros-jazzy-geometry-msgs`, Python OpenCV+NumPy.
- Gazebo robot camera must use the **existing `camera_optical_frame`** TF and a rectified `CameraInfo` camera matrix. Flat floor at z=0 m. The bottom pixel of the colour blob is assumed to touch that floor. This can be biased by reflections, occlusion, segmentation and target shape.

## Install (close Gazebo first)

```bash
cd ~/wall_e_ws
mkdir -p ~/wall_e_ws_backups/v5_before_v6
cp src/wall_e_vision/setup.py src/wall_e_vision/package.xml \
  src/wall_e_vision/wall_e_vision/color_vision_node.py ~/wall_e_ws_backups/v5_before_v6/
unzip -o ~/Downloads/wall_e_v6_map_projection.zip -d .
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wall_e_vision
source install/setup.bash
ros2 launch wall_e_vision vision_localize.launch.py
```

> The ZIP contains only V5 files and V6 additions. `unzip -o` overwrites the **three listed V5 package files**. Backup is recommended first. All V4 Nav2 and robot files remain unchanged.

## Monitor in another terminal

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
ros2 topic echo /trash/vision/map_targets
```

When the camera sees an object, output should include entries such as (illustrative only):

```json
{"frame_id":"map","drive_enabled":false,"targets":[{"color":"blue","map_xy":[1.75,0.08],"range_m":1.8,"approximate":true}]}
```

Also inspect `/trash/vision/map_target_poses` (PoseArray) or `/trash/vision/markers` (MarkerArray) in RViz (`Fixed Frame: map`, add a MarkerArray display). The example coordinates above are not verified results.

This node uses **image capture time** to query map->camera optical TF, not the latest robot transform. It waits briefly for late TF (up to 0.8 sec), otherwise drops a frame instead of pretending localization succeeded. Do not interpret no detections while objects are outside the camera field of view as a failure.

## Verification targets

1. Existing V4 mission still collects all six objects.
2. `/trash/vision/map_targets` publishes estimates with `drive_enabled:false` for objects visible to the camera.
3. For each visible litter object, compare the map estimate to a known Gazebo position before allowing a future robot mission to use it. A realistic next-step acceptance target is typical Euclidean position error below ~0.25 m in this simple arena, but not guaranteed.
4. Do not change to vision-goal mode until localization, contact-pixel reliability, and stable Nav2 navigation have been checked together.

## Rollback

Stop simulation, then restore the backed up files and rebuild `wall_e_vision`, or simply launch the V4 baseline with:

```bash
ros2 launch wall_e_description trash_nav2.launch.py
```

The V4 baseline does not start the V6 observer.
