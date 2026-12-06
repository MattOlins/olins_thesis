# Dynamic navigation trials

Run these commands from `~/vfh_adaptive`, with the ROS 2 Jazzy environment active.
Both modes use the same 120-degree LiDAR, local controller, geometry, and speed
limits. `vfh_astar` adds a static-map A* route; it does not predict moving objects.

| Test | Scenario argument | Moving obstacle | Saved graph prefix |
|---|---|---|---|
| D1 | `dynamic_crossing` | A box repeatedly crosses the robot's route | `maps/dynamic_crossing_v1` |
| D2 | `dynamic_head_on` | A box approaches head-on, then moves aside | `maps/dynamic_head_on_v1` |
| D3 | `dynamic_blocker` | A panel enters, holds for three seconds, then clears | `maps/dynamic_blocker_v1` |

All three have the same static arena as `open_field`, start `(0, 0, 0)`, and goal
`(4, 0)`. Collidable moving boxes start parked outside the arena. They enter their
initial scenario pose only after navigation has scan, odometry, map, and TF ready.
The motion schedule then uses elapsed simulation time continuously, including
replanning and local stops. It restarts for each fresh episode. Motions are
kinematically commanded through Gazebo pose services, not force-driven actors.
They follow their schedules independently of the robot and do not yield on contact.

## Build once

```bash
cd ~/vfh_adaptive
conda activate olins_ros
source "$CONDA_PREFIX/setup.bash"
colcon build --symlink-install --packages-up-to thesis_test &&
source install/setup.bash
mkdir -p maps results
```

Source `install/setup.bash` in every additional terminal after activating ROS.
Stop previous simulator, navigation, and teleoperation processes before a trial.

## Premap the static background

Use the November 24 corrected SLAM configuration when preparing new comparisons.
Recreate any previously distorted graph from scans or fresh premapping before
using it again; changing startup parameters does not repair stored scan poses.

Prepare the static map with movers disabled. Run one scenario at a time:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_crossing navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping
```

In another sourced terminal, teleoperate and observe `/map` in RViz:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Map the full route, both sides for passing, and the safe footprint around start
and goal. Observe the starting footprint from translated viewpoints as well as
turning in place through the physical 120-degree scan. Unknown cells remain
blocked; a narrow strip or stationary rotation can leave holes that block A*.
Check that the saved map's coordinates agree with the scenario start and goal.
`start_unknown`, `start_insufficient_clearance`, and `goal_unknown` indicate map
preparation problems to resolve before interpreting a navigation comparison. Return
to the manifest's starting pose, release the teleoperation controls, then save:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/dynamic_crossing_v1'}"
```

Stop mapping and teleoperation. Repeat the mapping launch and serialization for
`dynamic_head_on` / `dynamic_head_on_v1`, then `dynamic_blocker` /
`dynamic_blocker_v1`. Each prefix needs both `.posegraph` and `.data` files.
Because their static backgrounds are identical, a verified complete static graph
with matching coordinates may also be reused under the three prefixes. Do not
serialize movers into the static map. A PGM/YAML map is not a serialized SLAM graph.

## Run and log each mode

The comparison runner launches the simulator, SLAM localization, navigation,
moving obstacles, and rosbag recorder, then closes the episode on success,
failure, or timeout. Each command below runs **both modes** from fresh starts.

```bash
# D1: crossing obstacle — VFH and VFH+A*
ros2 run thesis_test compare_navigation \
  --scenarios dynamic_crossing --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$PWD/results/d1_$(date +%Y%m%d_%H%M%S)"

# D2: head-on obstacle — VFH and VFH+A*
ros2 run thesis_test compare_navigation \
  --scenarios dynamic_head_on --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$PWD/results/d2_$(date +%Y%m%d_%H%M%S)"

# D3: temporary blocker — VFH and VFH+A*
ros2 run thesis_test compare_navigation \
  --scenarios dynamic_blocker --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$PWD/results/d3_$(date +%Y%m%d_%H%M%S)"
```

For one episode of one controller, use `--modes vfh --trials 1` or
`--modes vfh_astar --trials 1`. For all three dynamic environments:

```bash
ros2 run thesis_test compare_navigation --suite dynamic \
  --modes vfh vfh_astar --trials 3 --maps-dir "$PWD" \
  --output "$PWD/results/dynamic_$(date +%Y%m%d_%H%M%S)"
```

`--suite all` selects S1–S4 followed by D1–D3, requiring all seven premaps.
The default suite remains static. Explicit `--scenarios` takes precedence over
`--suite`. The runner defaults to headless simulation; add `--no-headless` to see
Gazebo. Use a new output directory for every batch; existing trials are not
overwritten. Repeated deterministic runs check repeatability, not generalization
to different trajectories or random seeds.

## Interactive inspection

These launch commands do **not** start recording; use the runner above for logged
trials. Replace `vfh` with `vfh_astar` to inspect the other mode.

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_crossing navigation_mode:=vfh slam_mode:=localization \
  saved_pose_graph:="$PWD/maps/dynamic_crossing_v1" dynamic_obstacles_enabled:=true

ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_head_on navigation_mode:=vfh slam_mode:=localization \
  saved_pose_graph:="$PWD/maps/dynamic_head_on_v1" dynamic_obstacles_enabled:=true

ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_blocker navigation_mode:=vfh slam_mode:=localization \
  saved_pose_graph:="$PWD/maps/dynamic_blocker_v1" dynamic_obstacles_enabled:=true
```

`dynamic_obstacles_enabled:=auto` is the default: enable for dynamic scenarios
when navigation is enabled, disable for premapping. Static scenarios do not start
a mover. A missing, failed, disabled, or stale mover stops dynamic navigation.
The launch still waits for real sensor/map/TF readiness instead of a fixed delay.

```bash
ros2 topic echo /dynamic_obstacle_state
ros2 topic echo /navigation_state
```

## Recorded outputs

Each `SCENARIO/MODE/trial_NNN` directory contains configuration copies and hashes,
`metadata.json`, `summary.json`, `trajectory.csv`, `navigation.csv`,
`dynamic_obstacles.csv`, launch/recorder logs, and a rosbag. The bag includes `/clock`, `/scan`,
`/odom`, `/cmd_vel`, `/map`, `/tf`, `/tf_static`, `/goal_pose`, `/global_path`,
`/local_goal`, `/navigation_state`, and `/dynamic_obstacle_state`.

Motion diagnostics identify the schedule phase and service-acknowledged pose
commands. They are not measured obstacle ground truth. The runner checks motion
health and retains failures instead of accepting a silent static trial. Results
include time, trajectory length, turn reversals, stuck events, and minimum
observed scan clearance. Collision annotations remain separate and unset until
independently assessed. Clearance alone does not establish collision-free travel.
`SUCCEEDED` records final-goal arrival; contact-free navigation requires separate
collision evidence. Review negative observed clearance explicitly when assessing
the head-on scenario.

A temporary obstacle can still trigger the shared stuck detector, particularly
because occupied-only local memory retains recent hits for five seconds. Preserve
those failures when comparing modes. Do not change the LiDAR FOV, footprint,
local parameters, or obstacle schedule between the paired controllers.
