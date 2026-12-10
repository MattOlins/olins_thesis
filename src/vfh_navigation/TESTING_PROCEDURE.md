# Running the complete navigation test suite

This guide takes you from building the workspace to saving a complete set of
navigation results. It covers the four static environments, the three dynamic
environments, and both controllers: `vfh` and `vfh_astar`.

Start by mapping the environments with autonomous navigation switched off. Once
the maps are ready, use saved-map localization for both controllers. The
comparison runner will start each episode from a fresh simulator, record the
data, and close the episode when navigation finishes or the timeout is reached.

Run the commands from `~/vfh_adaptive`. Commands in separate code blocks are
separate steps; finish the instructions for the current step before continuing.

## 1. Set up the workspace

Open a terminal and activate the ROS environment you normally use on the thesis
machine:

```bash
cd ~/vfh_adaptive
conda activate olins_ros
source "$CONDA_PREFIX/setup.bash"
```

Build the packages and source the resulting installation:

```bash
colcon build --symlink-install --packages-up-to thesis_test &&
source install/setup.bash &&
mkdir -p maps results
```

If the build fails, resolve that error before launching a test. Sourcing an older
installation after a failed build can make it look as though the new code is running.

For every additional terminal used below, run this setup first. You only need to
build once, but each terminal needs its own environment:

```bash
cd ~/vfh_adaptive
conda activate olins_ros
source "$CONDA_PREFIX/setup.bash"
source install/setup.bash
```

Keep the LiDAR at its physical 120-degree field of view. Both controllers should
use the same `src/vfh_navigation/config/vfh_params.yaml`, robot geometry, safety
margin, and speed limits throughout a comparison.

## 2. Run the code checks

Run these checks after a code or configuration change and before collecting a
new baseline. They check the navigation core, ROS adapter, scenario fixtures,
moving-obstacle schedules, and recording code. They do not replace simulator
testing.

The commands below save the test output in a new results folder. Each package is
tested from its own directory so its lint configuration and test filenames are
handled correctly.

```bash
CHECK_DIR="$PWD/results/checks_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$CHECK_DIR"
set -o pipefail

(cd src/vfh_navigation &&
  ROS_LOG_DIR="$CHECK_DIR/ros" PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q test
) 2>&1 | tee "$CHECK_DIR/vfh_navigation.log" &&
(cd src/my_robot_bringup &&
  ROS_LOG_DIR="$CHECK_DIR/ros" PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q test
) 2>&1 | tee "$CHECK_DIR/my_robot_bringup.log" &&
(cd src/thesis_test &&
  ROS_LOG_DIR="$CHECK_DIR/ros" PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q test
) 2>&1 | tee "$CHECK_DIR/thesis_test.log"
```

The existing copyright-template skips are expected. ROS adapter tests should
actually run in this environment; a skip because ROS modules are unavailable
means that part of the code has not been checked. Investigate failed tests
before collecting results.

## 3. Know which environment you are testing

Use the scenario names exactly as written here. In particular, the launch
argument is `u_world`, even though the environment is often called U-world.
Angles are in radians, and final goals are specified in the `map` frame.

| Test | Scenario | Starting pose `(x, y, yaw)` | Final goal `(x, y)` | Saved map prefix | Episode timeout |
|---|---|---|---|---|---|
| S1 | `single_obstacle` | `(0, 0, 0)` | `(4, 0)` | `maps/single_obstacle` | 180 s |
| S2 | `corridor` | `(0, 0, 1.5707963267948966)` | `(3, 6)` | `maps/corridor_v2` | 180 s |
| S3 | `u_world` | `(0, 0, 0)` | `(10, 0)` | `maps/u_world` | 360 s |
| S4 | `obstacle_world` | `(0, 0, 0)` | `(4, 0)` | `maps/obstacle_world_v2` | 180 s |
| D1 | `dynamic_crossing` | `(0, 0, 0)` | `(4, 0)` | `maps/dynamic_crossing_v1` | 180 s |
| D2 | `dynamic_head_on` | `(0, 0, 0)` | `(4, 0)` | `maps/dynamic_head_on_v1` | 180 s |
| D3 | `dynamic_blocker` | `(0, 0, 0)` | `(4, 0)` | `maps/dynamic_blocker_v2` | 180 s |

S2 starts facing north, travels toward `(0, 3)`, then turns right onto the
northeast 45-degree leg toward `(3, 6)`. Leave its initial pose at the scenario
default; overriding its yaw to zero changes the starting conditions.

The current S2 and S4 layouts are version 2. Their older straight-corridor and
aligned-obstacle maps do not match these worlds. D1 has a box crossing the route,
and D2 has an oncoming box that later moves aside. D3 version 2 adds staggered
barriers and islands, plus a second moving box near the goal. Its original panel
enters the route, pauses for three seconds, then withdraws.

`open_field` is also available for a quick commissioning check. Its start is
`(0, 0, 0)`, its goal is `(4, 0)`, and its map prefix is `maps/open_field`. It is
not included in the seven-environment suite.

## 4. Premap an environment

The November 24 SLAM correction preserves scans during turns and limits
ambiguous map corrections. Restart the mapping launch to load the updated
configuration. If an older graph has rotated or shifted walls, preserve it with
the earlier results and create a fresh map using this procedure. A localization
restart with that old graph will retain its distorted scan poses. Both scan
matching and loop closing should remain enabled in the supplied configuration.

Use separate terminals for the mapping launch, keyboard driving, and recording
or saving. Prepare each terminal using the setup commands in step 1.

### Start mapping in Terminal 1

Choose one launch command from the list below. Navigation is disabled, so the
robot waits for your keyboard commands. Dynamic obstacles are disabled as well;
their models stay parked outside the arena while you map the static background.
The launch output is saved alongside the other results.

For S1:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=single_obstacle navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping \
  2>&1 | tee "$PWD/results/premap_single_obstacle_$(date +%Y%m%d_%H%M%S).log"
```

For S2:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=corridor navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping \
  2>&1 | tee "$PWD/results/premap_corridor_$(date +%Y%m%d_%H%M%S).log"
```

For S3:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=u_world navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping \
  2>&1 | tee "$PWD/results/premap_u_world_$(date +%Y%m%d_%H%M%S).log"
```

For S4:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=obstacle_world navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping \
  2>&1 | tee "$PWD/results/premap_obstacle_world_$(date +%Y%m%d_%H%M%S).log"
```

For D1:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_crossing navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping \
  2>&1 | tee "$PWD/results/premap_dynamic_crossing_$(date +%Y%m%d_%H%M%S).log"
```

For D2:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_head_on navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping \
  2>&1 | tee "$PWD/results/premap_dynamic_head_on_$(date +%Y%m%d_%H%M%S).log"
```

For D3:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_blocker navigation_enabled:=false \
  dynamic_obstacles_enabled:=false slam_mode:=mapping \
  2>&1 | tee "$PWD/results/premap_dynamic_blocker_$(date +%Y%m%d_%H%M%S).log"
```

Wait for Gazebo, RViz, the scan, and the map to appear. Keep Terminal 1 running
until the map has been saved.

### Start a premapping recording in Terminal 3

Set `SCENARIO` to the environment currently running in Terminal 1. This variable
is local to this terminal; setting it elsewhere does not set it here.

```bash
SCENARIO=single_obstacle
ros2 bag record --use-sim-time \
  -o "$PWD/results/premap_${SCENARIO}_$(date +%Y%m%d_%H%M%S)" \
  /clock /scan /odom /cmd_vel /map /tf /tf_static /dynamic_obstacle_state
```

Start driving after the recorder has subscribed to the live topics. This bag
preserves the scans and motion used to create the map. Static scenarios do not
publish `/dynamic_obstacle_state`; that topic can remain absent in their bags.

### Drive the robot in Terminal 2

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keep focus on the keyboard terminal when driving. Follow the controls printed by
the program: `i` drives forward, `j` and `l` turn, and `k` stops. Use the printed
speed controls to drive slowly through tight passages.

Map enough space for the whole robot to pass, including its safety margin. Turn
the robot to look around with its 120-degree sensor, and observe the starting
area from translated viewpoints as well as rotating in place. A stationary spin
or a single narrow out-and-back route can leave unknown holes inside the starting
footprint or beside the route. Those holes correctly block A*.

In S1 and S4, observe both sides of the obstacles. In S2, map the northbound leg,
the bend, and the entire diagonal approach. In S3, drive around the U-shaped
obstacle far enough to observe a connected route to the goal. For D1 and D2,
cover the passing areas on both sides of the direct route. In D3, map both ways
around the interior obstacles and the space between the exit barrier and the
east wall.

Watch the map in RViz as you go. Make sure its coordinates agree with the
scenario's starting pose and final goal. An arbitrarily shifted or rotated SLAM
map does not automatically share Gazebo's world coordinates. If they do not
agree, resolve the map/scenario alignment before collecting comparisons.

When coverage looks complete, return the robot near its original position and
heading. Press `k`, then stop the keyboard node with `Ctrl+C`. Give SLAM time to
process the final scans. Stop the bag recorder in Terminal 3 with `Ctrl+C` and
wait for it to finish writing. Leave the mapping launch in Terminal 1 running.

### Save the map in Terminal 3

Run only the save command that matches the environment currently running.
The filename is an absolute prefix without an extension.

For S1:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/single_obstacle'}"
```

For S2:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/corridor_v2'}"
```

For S3:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/u_world'}"
```

For S4:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/obstacle_world_v2'}"
```

For D1:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/dynamic_crossing_v1'}"
```

For D2:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/dynamic_head_on_v1'}"
```

For D3:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/maps/dynamic_blocker_v2'}"
```

A successful service response has `result: 0`. Each saved prefix needs both a
`.posegraph` file and a `.data` file. A PGM/YAML occupancy map alone cannot start
SLAM Toolbox localization. Keep the two files together.

After saving, stop Terminal 1 with `Ctrl+C` and wait for its processes to exit.
Repeat this procedure for the next environment. Preserve a copy of an existing
map before saving a replacement under the same prefix.

D1 and D2 share the static geometry, starting pose, and goal. You can reuse a
complete D1 graph for D2. D3 needs a dedicated graph for its interior obstacles.
Copy into an empty D2 prefix so both files come from the same mapping session.

```bash
cp -n maps/dynamic_crossing_v1.posegraph maps/dynamic_head_on_v1.posegraph
cp -n maps/dynamic_crossing_v1.data maps/dynamic_head_on_v1.data
```

That reuse applies to the current shared static background. A changed world,
starting coordinate system, or goal needs a matching map and scenario definition.

## 5. Check the maps before starting a batch

This command checks that all fourteen required files are present:

```bash
python - <<'PY'
from pathlib import Path

prefixes = [
    'single_obstacle', 'corridor_v2', 'u_world', 'obstacle_world_v2',
    'dynamic_crossing_v1', 'dynamic_head_on_v1', 'dynamic_blocker_v2',
]
missing = [str(Path('maps') / (name + suffix))
           for name in prefixes for suffix in ('.posegraph', '.data')
           if not (Path('maps') / (name + suffix)).is_file()]
if missing:
    raise SystemExit('Missing map files:\n' + '\n'.join(missing))
print('All seven serialized map pairs are present.')
PY
```

File presence does not establish route coverage. Before a long batch, inspect
each environment in localization mode. For example, check S1 with A*:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=single_obstacle navigation_mode:=vfh_astar \
  slam_mode:=localization saved_pose_graph:="$PWD/maps/single_obstacle"
```

For a dynamic environment, first check its static background with the mover off:

```bash
ros2 launch my_robot_bringup navigation.launch.py \
  scenario:=dynamic_crossing navigation_mode:=vfh_astar \
  slam_mode:=localization saved_pose_graph:="$PWD/maps/dynamic_crossing_v1" \
  dynamic_obstacles_enabled:=false
```

These interactive launches show Gazebo and RViz but do not start a recorder.
Run them one at a time, and stop the launch before moving on. Use the other
scenario names and their matching map prefixes from the table to inspect the
remaining maps. Leave `initial_pose` unset so the scenario supplies it, especially
for the north-facing S2 start.

Look for a valid `/global_path` and a transition into `TRACKING`. If the node
reports `start_unknown`, `goal_unknown`, `*_insufficient_clearance`, or
`unreachable`, inspect map coverage, coordinate alignment, and passage width.
Additional real scan viewpoints may be needed. Keep the configured safety radius
and unknown-cell policy when investigating these failures.

For a quick look at live state, use another prepared terminal:

```bash
ros2 topic echo /navigation_state
```

Stop that echo with `Ctrl+C`. To inspect the map-to-robot transform:

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

The required chain is `map -> odom -> base_footprint -> base_link -> lidar`.
The interactive checks are preparation runs; use the recorder in the next step
for the formal comparisons.

## 6. Run the recorded comparisons

Close the interactive launch, keyboard driver, and any separate recorder first.
The comparison runner will own the simulator, localization, navigation, movers,
and recorder for each episode. Run one batch at a time in the same ROS/Gazebo
domain.

Leave the maps, scenario files, local controller settings, and motion schedules
unchanged until the batch finishes. The episode metadata records their hashes.

The examples below run three episodes of each controller per environment. A
new output folder is created for every batch. Existing episode directories are
not overwritten. `--maps-dir "$PWD"` means the workspace root containing the
`maps` directory; passing `--maps-dir "$PWD/maps"` would add an extra `maps`
component when resolving the manifest paths.

### Start with one environment

Run S1 first to check the whole process before committing to a larger batch:

```bash
RUN_DIR="$PWD/results/s1_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --scenarios single_obstacle --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

For the other environments, use the corresponding command below. Run only the
batches you intend to collect; the full-suite command later in this guide is an
alternative to running all seven individually.

```bash
RUN_DIR="$PWD/results/s2_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --scenarios corridor --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

```bash
RUN_DIR="$PWD/results/s3_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --scenarios u_world --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

```bash
RUN_DIR="$PWD/results/s4_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --scenarios obstacle_world --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

```bash
RUN_DIR="$PWD/results/d1_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --scenarios dynamic_crossing --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

```bash
RUN_DIR="$PWD/results/d2_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --scenarios dynamic_head_on --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

```bash
RUN_DIR="$PWD/results/d3_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --scenarios dynamic_blocker --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

### Run a complete suite

For the four static environments together, run:

```bash
RUN_DIR="$PWD/results/static_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --suite static --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

That batch contains 24 episodes. For the three dynamic environments together:

```bash
RUN_DIR="$PWD/results/dynamic_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --suite dynamic --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

That batch contains 18 episodes. To run all seven environments in order, use:

```bash
RUN_DIR="$PWD/results/all_$(date +%Y%m%d_%H%M%S)"
ros2 run thesis_test compare_navigation \
  --suite all --modes vfh vfh_astar --trials 3 \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

The full batch contains 42 episodes: seven environments, two controllers, and
three trials. The runner alternates controller order between trials. The three
dynamic schedules restart for each fresh episode after navigation readiness.
They continue through later stops and replanning. Their poses are commanded
kinematically; the movers follow their schedules independently of the robot.

The runner defaults to headless simulation. Add `--no-headless` to one of these
commands to see Gazebo. It still disables RViz for batch trials. For a quick
single-episode check, use `--trials 1` and either `--modes vfh` or
`--modes vfh_astar`. Explicit `--scenarios` overrides `--suite`.

The runner uses saved-map localization for both controllers. VFH receives the
same localization setup but uses its final goal directly; A* supplies local
waypoints from the map. Dynamic trials also require fresh `ACTIVE` mover
diagnostics. Missing, failed, disabled, or stale motion cannot silently pass as
a static trial.

### Compare recovery on and off

Both controllers use the same recovery policy. Recovery starts after a stall
in the progress monitor or when A* rejects the robot's current pose for
insufficient clearance. An attempt turns in place toward an alternate heading,
then uses the usual LiDAR clearance checks to drive forward. The three headings
are a quarter turn to each side and a half turn, relative to the stall heading.
Each maneuver has 12 active simulation seconds to advance 0.30 m along its
escape heading. It holds position while the footprint is obstructed or usable
clearance evidence is unavailable. The controller then resumes navigation and
requests a fresh route in A* mode. A recovery succeeds when the robot makes
the configured minimum normal progress and translates that distance after the
maneuver, or reaches the final goal.

Obstacle IDs are assigned within each episode. A nearby blocking LiDAR hit is
transformed into odometry coordinates and matched to a previous surface
location within the inflated robot radius (0.43 m with the shared settings).
This is a spatial estimate. A moving obstacle can receive multiple IDs and
surfaces close together can share an ID. A failed maneuver counts against its
associated obstacle. After an escape, a renewed stall counts against the
previous obstacle only if the current scan matches that obstacle. The third
failed attempt attributed to one obstacle ends the episode with
`FAILED / recovery_failed_same_obstacle`. Unassociated failures contribute to
the total recovery failure count. Startup errors, loss of dynamic obstacle
diagnostics, and the normal scenario time limits retain their own outcomes.

`recovery_enabled` defaults to `false` in `vfh_params.yaml`. Pass
`--recovery` or `--no-recovery` to set the parameter in the snapshot for
each episode. With neither flag, the runner uses the YAML setting. Use the
same maps, scenario files, and base parameter file in both conditions.

Run the control batch first:

```bash
STAMP=$(date +%Y%m%d_%H%M%S)
RUN_DIR="$PWD/results/recovery_off_$STAMP"
ros2 run thesis_test compare_navigation \
  --suite all --modes vfh vfh_astar --trials 10 --no-recovery \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

When that batch finishes, run the recovery batch in the same terminal:

```bash
RUN_DIR="$PWD/results/recovery_on_$STAMP"
ros2 run thesis_test compare_navigation \
  --suite all --modes vfh vfh_astar --trials 10 --recovery \
  --maps-dir "$PWD" --output "$RUN_DIR"
```

Each batch records 140 episodes. Compare the two `summary.csv` files by
`scenario`, `mode`, and `recovery_enabled`. For each group, count successes,
failures, and timeouts. Compare time to goal and trajectory length among
successful trials, with the success count alongside those metrics. Recovery
attempts, successes, failures, and the last associated obstacle and its failure
count are also in the summary. Use each episode's `navigation.csv` to see
when those counters changed. An episode can end while an attempt is in progress
or awaiting confirmation, so attempts can exceed successes plus failures.
Recovery motion contributes to the trial's elapsed time and trajectory length.
The steering reversal count measures normal tracking.

Let a batch finish normally when possible. `Ctrl+C` stops the current episode
and writes its available per-episode data. An interrupted episode may be absent
from the aggregate `summary.csv`, so check its own `summary.json` as well.
Use a fresh output directory when starting another batch.

## 7. Check the saved results

Keep using the terminal that ran the batch so `RUN_DIR` still names that batch.
If you open another terminal, set `RUN_DIR` to the absolute folder you want to
review; shell variables are not shared between terminals.

The results are organized like this:

```text
RUN_DIR/
  summary.csv
  single_obstacle/
    vfh/
      trial_001/
        summary.json
        metadata.json
        trajectory.csv
        navigation.csv
        dynamic_obstacles.csv
        scenario.yaml
        vfh_params.yaml
        launch.log
        recorder.log
        bag/
    vfh_astar/
      trial_001/
        ...
```

Other scenarios use the same layout. Dynamic episodes also contain
`dynamic_obstacles.yaml` and `scenario_source.yaml`. Their copied motion schedule
is the one used for that episode. The motion CSV can be empty in static trials.

Read the batch summary and one episode's detailed summary:

```bash
cat "$RUN_DIR/summary.csv"
python -m json.tool "$RUN_DIR/single_obstacle/vfh/trial_001/summary.json"
```

Change the scenario, controller, and trial number in the second path when
reviewing a different episode. To inspect all episode summaries in any batch:

```bash
python - "$RUN_DIR" <<'PY'
import json
from pathlib import Path
import sys

for path in sorted(Path(sys.argv[1]).glob('*/*/trial_*/summary.json')):
    row = json.loads(path.read_text())
    print(row['scenario'], row['mode'], row['trial'], row['outcome'],
          row['reason'], 'seconds=', row['elapsed_sim_seconds'],
          'path_m=', row['trajectory_length_m'],
          'clearance_m=', row['minimum_observed_clearance_m'])
PY
```

Check `ready`, the outcome and reason, elapsed simulation time, trajectory
length, turn reversals, stuck events, and observed clearance. For dynamic trials,
also check that motion was enabled, its final state was `ACTIVE`, and diagnostic
samples were collected. Use `launch.log` and `recorder.log` to investigate a
startup, localization, or recording failure.

`SUCCEEDED` means the final position goal was reached. Collision annotations
remain unset until assessed independently. Observed scan clearance is a sensor
estimate, and negative values need review; both head-on smoke runs previously
recorded negative clearance. Goal arrival alone does not establish contact-free
navigation. Keep failed and timed-out episodes when reporting the baseline.

The bag contains `/clock`, `/scan`, `/odom`, `/cmd_vel`, `/map`, `/tf`,
`/tf_static`, `/goal_pose`, `/global_path`, `/local_goal`, `/navigation_state`,
and `/dynamic_obstacle_state` when those topics publish. No received goal
replacement means `/goal_pose` may have no messages. VFH-only paths remain empty,
and static episodes do not have moving-obstacle diagnostics.

Inspect a bag by pointing to its directory, rather than an individual storage file:

```bash
BAG_DIR="$RUN_DIR/single_obstacle/vfh/trial_001/bag"
ros2 bag info "$BAG_DIR"
```

Adjust `BAG_DIR` to the episode you are reviewing. Check that the expected live
topics and messages were recorded. Moving-obstacle diagnostics contain
service-acknowledged pose commands; they are not measured obstacle ground truth.
Repeated runs with an unchanged schedule check repeatability, not generalization
to different obstacle motions.

## 8. Replay a recording

Close live Gazebo, navigation, SLAM, teleoperation, and mover processes before
replaying. To review the map, scan, TF, route, and local target, first start RViz
in another prepared terminal:

```bash
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true
```

Set the fixed frame to `map`. Add Map on `/map`, LaserScan on `/scan`, TF, Path
on `/global_path`, and Pose on `/local_goal`. Set the LaserScan reliability to
Best Effort to match the sensor topic. The bags do not record
`/robot_description`, so the RobotModel display requires a separate robot
description publisher; it can stay disabled for this review.

Return to the terminal where `BAG_DIR` is set and start playback. This command
excludes velocity commands and uses the bag's recorded `/clock` messages:

```bash
ros2 bag play "$BAG_DIR" --exclude-topics /cmd_vel
```

The current comparison recorder stores messages using bag storage timestamps
that differ from the simulation timestamps in message headers. Keep the recorded
`/clock` topic during playback. Adding `--clock` would synthesize a different
clock from those storage timestamps and misalign it with the recorded TF data.
Stop playback and RViz with `Ctrl+C` when finished.

## 9. Archive the batch and its maps

The runner saves configuration copies and artifact hashes. It does not copy the
serialized map files into the result folder. After a batch finishes, preserve
the actual maps along with the results, before replacing or remapping them:

```bash
cp -a "$PWD/maps" "$RUN_DIR/maps"
```

Run that copy once for a fresh batch folder. It preserves the map set under
`RUN_DIR/maps`, allowing the archived batch directory to serve as `--maps-dir`
for a later reproduction. The map snapshot must be the same map set used by
the batch; compare its hashes with `metadata.json` if files changed during testing.

The runner also leaves the Python source in the workspace. Record the revision
and save a copy of the three source packages so uncommitted and untracked code
is preserved with the data:

```bash
git rev-parse HEAD > "$RUN_DIR/code_revision.txt"
git status --short > "$RUN_DIR/worktree_status.txt"
git diff -- src/vfh_navigation src/my_robot_bringup src/thesis_test \
  > "$RUN_DIR/workspace_changes.patch"
tar --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.egg-info' \
  -czf "$RUN_DIR/source_snapshot.tar.gz" -C "$PWD/src" \
  vfh_navigation my_robot_bringup thesis_test
```

Those commands assume the workspace contains the repository whose `src` directory
holds these packages. The patch records tracked edits, while the source snapshot
also includes files that have not been committed. Save this snapshot before
editing the code for your next experiment.

After all recorders and simulation processes have stopped, create one archive of
the batch to copy to backup storage:

```bash
tar -czf "${RUN_DIR}.tar.gz" \
  -C "$(dirname "$RUN_DIR")" "$(basename "$RUN_DIR")"
```

Premapping bags, mapping launch logs, and code-check logs are separate entries
under `results`. You can back up the entire collection, including those files and
the finished trial batches, with:

```bash
tar -czf "$PWD/navigation_testing_$(date +%Y%m%d_%H%M%S).tar.gz" \
  -C "$PWD" maps results
```

That archive can be large because it includes the raw bags and any batch archives
already stored under `results`. Keep it outside `results` as shown, so the
archive is not included in its own input.

For later testing sessions, source the workspace, use the same saved maps and
local settings, choose a new `RUN_DIR`, and repeat the recorded comparisons.
If you change the worlds, robot geometry, controller settings, or motion
schedules, treat the resulting data as a new configuration and retain the
earlier results for comparison.
