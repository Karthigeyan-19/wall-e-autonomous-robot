# WALL-E V9 — closer approach, animated existing arms, bin sorting

## Purpose and limitations

This is a **new experimental V9 launch**, not a replacement for V8. The existing
STL meshes and original `wall_e.urdf.xacro` are not changed. V9 copies their
visuals into `wall_e_v9.urdf.xacro` and animates the two original arms via
shoulder revolute joints. At zero joint angles the visual mesh positions match
V8. No new gripper fingers or robot body parts are added.

**Not a physics grasp:** The arms move, but holding/releasing the item is
emulated by calling Gazebo `/world/trash_collection/set_pose` while the robot
travels. The object stays visible and is placed in a category bin. A true
contact-force grip would require a functional gripper, gripper collisions,
contact sensing, grasp constraints and manipulation planning.

**Not real material-AI:** Six known colourful demo objects are assigned known
categories from the colour labels produced by the V5 camera detector:
blue/cyan = plastic; red = metal; green/yellow/orange = paper/cardboard.
Real trash-material detection requires an image model trained/validated on
varied objects and conditions. The V9 mission does not use known trash XY
coordinates; it receives positions from V6 camera projections.

**Approach gates:** Goal standoff is 0.46 m (V8: 0.65 m), and no pickup starts
unless the current map-frame robot pose is within 0.58 m and faces the
estimated object within ~17°. After reaching the goal, the controller checks
its stable target estimate plus a recent camera sample (not necessarily
post-arrival: WALL-E's horizontally-mounted camera can lose ground-level
objects when very close). No item is counted until Gazebo acknowledges the
final pose update into the corresponding bin.

## Prerequisites

- Existing V4–V8 workspace with working V5 camera detector and V6 localizer.
- ROS 2 Jazzy, Gazebo Harmonic, Nav2, gz_ros2_control.
- `ros-jazzy-forward-command-controller` for `arm_controller`.
- `gz service` available in PATH.

## Install

Stop previous Gazebo launch first; avoid simultaneously running V8 and V9.
Download ZIP, then from Ubuntu:

```bash
cd ~/wall_e_ws
mkdir -p ~/wall_e_ws_backups
# Original code is preserved in-place; extra safety archive:
tar -czf ~/wall_e_ws_backups/wall_e_before_v9_$(date +%Y%m%d_%H%M%S).tar.gz src
unzip -n ~/Downloads/wall_e_v9_pick_sort.zip -d .
python3 v9_preflight.py
source /opt/ros/jazzy/setup.bash
sudo apt install -y ros-jazzy-forward-command-controller
colcon build --symlink-install --packages-select wall_e_description wall_e_v9
source install/setup.bash
```

## Preview only (no moving or sorting)

```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch wall_e_v9 vision_sort.launch.py
```

In a second terminal (with the same ROS environment), verify:

```bash
ros2 control list_controllers
ros2 topic info /trash/vision/map_targets
ros2 topic echo /trash/v9/status
```

`arm_controller` must show `active`. Confirm three neutral-coloured bins
appear in Gazebo, and that camera projections look sensible.

## Experimental pickup & delivery mode

Stop preview with Ctrl+C, then:

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch wall_e_v9 vision_sort.launch.py enable_motion:=true enable_sorting:=true
```

Monitoring terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /trash/v9/status
# separate monitoring command:
ros2 topic echo /trash/v9/sorted_count
```

Possible messages: `APPROACHING`, `VERIFYING_PICKUP_RANGE`, `GRASPING`,
`CARRYING`, `TO_BIN`, `AT_BIN`, `DEPOSITING`, `SORTED`, `COMPLETE`.

Stop immediately if a bin approach risks a collision or the robot model falls.
Because V9 introduces new moving joints and bins, its Gazebo physics, arm
travel and bin path clearance **must be checked on the Ubuntu host**.

## What to send for debugging

- Terminal 1 launch logs around `arm_controller` initialization.
- `ros2 control list_controllers`.
- `/trash/v9/status` and `/trash/v9/sorted_count`.
- Video of one full pickup and bin deposition.

## Rollback

V9 **does not overwrite** original URDF/STL/world/launch/config or V8 node.
Simply stop V9 and run the known good:

```bash
ros2 launch wall_e_v8 vision_collect.launch.py enable_motion:=true enable_collection:=true
```

The archive created above is an additional backup, not normally needed.
