# WALL-E V7 experimental camera-to-Nav2 goals (ROS 2 Jazzy)

**Does not modify the WALL-E model, acceleration settings, collision footprint, V4 collection mission, or existing launch files.**

## What this does

- Uses the V6 `/trash/vision/map_targets` output from camera colour detections.
- Filters positions for stability: at least four fresh, mutually consistent observations.
- Estimates an approach pose 0.65 m before the visible object.
- With explicit movement permission, sends a `NavigateToPose` action goal.
- Only calls an object "reached" after Nav2 success and a map-frame position/heading check.
- Publishes `/trash/v7/status`, `/trash/v7/candidate`, `/trash/v7/visited_count`.
- **Does not collect/delete simulated trash.** Visited != collected.
- **Does not implement searching/patrol**; it only navigates to currently visible, stable objects.
- Object colours are assumed unique in this six-item simulated world; this is not learned AI.

## Install (after downloading the ZIP into ~/Downloads)

Close any existing WALL-E launch first; do not run the V4 fixed-goal mission simultaneously.

```bash
cd ~/wall_e_ws
unzip -n ~/Downloads/wall_e_v7_vision_nav.zip -d .
python3 prepare_v7_base.py --dry-run
python3 prepare_v7_base.py
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wall_e_description wall_e_v7
source install/setup.bash
ros2 pkg executables wall_e_v7
```

If `prepare_v7_base.py` says the mission stanza does not match, **do not force-edit**. Share the message and existing `trash_nav2.launch.py`.

## Safe preview run (no new camera-based motion)

```bash
ros2 launch wall_e_v7 vision_nav.launch.py
```

The V7 fixed-goal-free base starts Gazebo and Nav2, then camera/map-localizer, then V7's preview node. `/trash/v7/status` reports `PREVIEW_ONLY` when a target stabilizes.

In another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/wall_e_ws/install/setup.bash
ros2 topic echo /trash/v7/status
```

## Opt-in motion run (only after validating preview targets)

Stop the preview launch using Ctrl+C, then:

```bash
ros2 launch wall_e_v7 vision_nav.launch.py enable_motion:=true
```

No trash will disappear in V7. **This is intentional:** first validate that the robot navigates to camera-estimated targets, not six known coordinates. V8 can add safe model removal and exploration once map localization error is measured.

## Known limitations

- Camera floor-ray projection is approximate; can produce false positives or projection bias.
- This uses unique colour per object, so multiple items with the same colour are not distinguishable.
- If no target is visible, V7 waits; it does not patrol the room.
- Nav2 AMCL must provide a valid `map -> base_link` transform.
- Running on the actual laptop/Gazebo environment has **not yet** been verified.
