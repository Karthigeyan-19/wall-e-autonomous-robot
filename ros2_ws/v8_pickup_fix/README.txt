WALL-E V8 — Ground-truth pickup guard (simulation-only)

Problem found in original source:
- A Nav2 target goal stopped 0.65 m from the camera estimate.
- Virtual collection was allowed up to 1.08 m away from a camera estimate.
- The model named by the colour was deleted without checking its real Gazebo location.

Corrections:
- 0.50 m camera-derived standoff; stricter visual post-arrival check.
- BEFORE any Gazebo remove request, read both the real `wall_e` pose and the
  intended litter model pose via Gazebo Sim 8's `gz model -m NAME --pose`.
- Reject virtual collection unless that exact litter model is within 0.62 m
  of WALL-E, and within 0.35 rad of the robot's forward direction.
- If pose query fails or the object is too far, DO NOT DELETE the object.
- Detecting all 6 colours still depends on camera views, ROS TF, and Nav2.
  This patch prevents false removals; it does not guarantee 6/6 completion.
- This remains VIRTUAL collection; it is not physical grasping.

INSTALL
1. Stop Gazebo with Ctrl+C.
2. Download this ZIP to Downloads.
3. Run:
  cd ~/wall_e_ws
  unzip -o ~/Downloads/WALL_E_V8_SAFE_PICKUP_FIX.zip -d v8_pickup_fix
  python3 v8_pickup_fix/install_v8_pickup_guard.py
  source /opt/ros/jazzy/setup.bash
  colcon build --symlink-install --packages-select wall_e_v8
  source install/setup.bash
  export ROS_DOMAIN_ID=0
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  ros2 launch wall_e_v8 vision_collect.launch.py enable_motion:=true enable_collection:=true

MONITOR (separate terminal, same environment):
  ros2 topic echo /trash/v8/status

EXPECTED: `PICKUP_GROUND_TRUTH` appears in Terminal 1 when an object is checked.
`PICKUP_BLOCKED` / `RETRY_TARGET` may occur if the actual litter model is too far.
No object should be removed purely because its colour was seen in the camera.

ROLLBACK:
  cd ~/wall_e_ws
  python3 v8_pickup_fix/install_v8_pickup_guard.py --restore
  colcon build --symlink-install --packages-select wall_e_v8

Note: Does not change fast-acceleration YAML. If WALL-E loses targets during
rapid motion, test with the previously known working V8 acceleration config.
