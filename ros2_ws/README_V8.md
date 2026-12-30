# WALL-E V8 — Camera-directed Nav2 collection, virtual removal, bounded patrol

V8 is a **new, independent ROS 2 Jazzy package**. It does not overwrite any existing source files. **No changes** to the original robot model, six meshes, Nav2 costmaps, acceleration configuration, V4 fixed-point collection mission, V5 detector, V6 projection, or V7 navigation node.

## Exactly what is new

- Reuses the existing V7 fixed-target-free Nav2 base, V5 `color_vision` detector, and V6 `map_localizer`.
- Receives only fresh, colour-segmented, timestamped camera-to-map estimates on `/trash/vision/map_targets`.
- Demands 4 consistent estimates within 20 cm over 2.5 seconds, then navigates via Nav2 `NavigateToPose` to a camera-derived standoff goal.
- After Nav2 success, checks localized pose and demands a **new camera observation** at the reached position within a positional and orientation tolerance.
- Only then calls Gazebo `/world/trash_collection/remove` with a known **model name** for that uniquely coloured object. Model names identify objects for deletion **only**; no model coordinates are used to navigate.
- Reports a collection **only after** Gazebo's `data: true` acknowledgement; on failure, it retries and never inflates the count.
- Uses Nav2's collision-checked `Spin` for 30-degree search steps. After each full turn, navigates to a bounded set of safe interior **observation waypoints** and repeats the scan.
- Stops on failed spin, missing camera feed, repeated target errors, exhausted patrol, or six confirmed removals. Never assumes scan exhaustion means collection succeeded.
- Existing `/trash/status` and `/trash/collected_count` are published for monitoring; V8-specific versions are published too.

**Limitations:** This is a controlled six-colour simulated demonstration, not a trained neural trash detector. The six colour-to-Gazebo model-name associations remain known for virtual removal. The camera-ground position estimates are approximate; valid vision-to-nav position, post-arrival camera visibility and Gazebo response can all limit the collection count. Fixed patrol waypoints are permitted and are not trash target positions. A successful Nav2 goal alone does not count as collection. No physical gripper or new robot design is involved.

## Preconditions

You already have the **working V7 stack** on this machine, including the corrected `vision_core.py` file from V5, and the V7 base launcher in `wall_e_description`.

Stop any previous Gazebo or V7 launch with Ctrl+C (do not run two autonomous missions at once).

## Installation (download ZIP to ~/Downloads)

```bash
cd ~/wall_e_ws
unzip -n ~/Downloads/wall_e_v8_vision_collection.zip -d .
python3 v8_preflight.py
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select wall_e_v8
source install/setup.bash
ros2 pkg executables wall_e_v8
```

Expect `wall_e_v8 vision_collect`. Preflight intentionally stops if an earlier V5/V6 dependency is missing rather than allowing ROS launch to fail unpredictably.

## Safe read-only preview (recommended first)

```bash
cd ~/wall_e_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch wall_e_v8 vision_collect.launch.py
```

The robot does **not** move or delete models in preview mode. In a second terminal (source and exports as above):

```bash
ros2 topic info /trash/vision/detections -v
ros2 topic info /trash/vision/map_targets -v
ros2 topic echo /trash/v8/status
```

Ensure the detector and projector each have one publisher, and that map-target detections correspond approximately to actual litter. Cancel this launch with Ctrl+C.

## Full V8 simulation, explicitly enabling movement and collection

```bash
cd ~/wall_e_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch wall_e_v8 vision_collect.launch.py enable_motion:=true enable_collection:=true
```

**Supervise the first run.** Stop if WALL-E approaches a boundary unsafely. During the mission, in another terminal using the same ROS environment:

```bash
ros2 topic echo /trash/v8/status
```

Or in a third terminal:

```bash
ros2 topic echo /trash/v8/collected_count
```

Typical statuses: `WAITING_VISION_FEED`, `WAITING_LOCALIZATION`, `NAVIGATING_VISION`, `VERIFYING_PICKUP`, `COLLECTING`, `COLLECTED`, `SCANNING`, `PATROLLING`, `SEARCH_EXHAUSTED`, `COMPLETE`.

`COMPLETE` is only sent once **all six Gazebo removal requests were positively acknowledged**. If it stops earlier, the status explains the reason, including targets skipped for repeated verification failure. This should be evaluated in live Gazebo before calling the simulation complete.

## Automated pure-Python checks

```bash
cd ~/wall_e_ws
source install/setup.bash
python3 -m pytest -q src/wall_e_v8/test/test_mission_core.py
```

**Not yet tested:** full Gazebo run on your laptop, live camera-map matching, timing/collision behaviour at each target. Offline tests and Python syntax checks cannot replace this runtime validation.

## Rollback

Stop V8 with Ctrl+C and relaunch your last proven V4/V7 simulation; none of those files were modified. To uninstall the V8 source package, remove `src/wall_e_v8` and rebuild your workspace **only if you want to remove it**.
