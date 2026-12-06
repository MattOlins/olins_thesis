# Navigation development log

This is the running record of changes to the thesis navigation workspace. Add
new entries at the top, using `YYYY-MM-DD` dates in America/New_York time. Keep
earlier entries intact. Each entry should describe what changed, the evidence
available, and any work still needed. Record test execution dates separately
when they differ from the entry date.

## 2026-11-24 — Correct SLAM drift during turns and revisits

Investigated the translating and rotated maps using the two recorded U-world
premapping sessions from this morning. Raw LiDAR points and the odometry/TF
chain agree with the Gazebo collision surfaces. The generated SDF sensor pose
also matches the ROS mounting transform, so the robot geometry, TF chain,
RViz fixed frame, and 120-degree sensor were retained.

Two SLAM settings contributed to the problem. In the installed SLAM Toolbox
2.8.5, the legacy movement gate can discard scans during a pure turn until the
base translates. Rotation-aware gating now accepts either sufficient translation
or heading change. The broad matching windows also allowed ambiguous constraints
to slide the graph in repeated geometry. The profile now uses smaller coarse
search windows, stronger sequential odometry penalties, stricter nearby graph
links, and centered angular grids. Scan matching, loop closing, and graph
optimization remain active. These settings use the simulator's existing accurate
odometry; hardware or wheel odometry will need separate calibration.

Compared fresh SLAM runs using identical recorded scans, odometry, and static
TF. The earlier mapper's `map -> odom` corrections were excluded from replay.
In the longer recording, maximum correction dropped from 0.955 m to 0.157 m,
maximum yaw correction from 11.62 degrees to 0.75 degrees, and mapped-surface
error at the 95th percentile from 0.519 m to 0.106 m. In the shorter recording,
the corresponding surface error fell from 0.926 m to 0.065 m. Turning-scan
acceptance alone improved the short recording but did not stabilize the longer
one; that finding motivated the bounded matching profile.

The corrected long-recording map supports A* from `(0, 0)` to `(10, 0)` with the
full 0.43 m safe radius. An independent continuous check against the actual
Gazebo collision boxes found at least 0.444 m center-to-obstacle clearance along
that route, or 0.448 m after the final map-to-odom transform. This is a map/route
check, rather than a live U-world path-following result.

A fresh headless Gazebo U-world full-turn test completed with approximately
0.022 m mapped-surface error at the 95th percentile and no measurable map-frame
jump. Bringup checks passed: 25 tests and one existing copyright skip. Added an
actual-SLAM regression for processing scans during zero-translation rotation,
plus a check that the coarse and fine angular grids contain zero correction.

Updated the testing guides to require restarting mapping and recreating
previously distorted graphs. Existing pose graphs retain their old scan poses;
the new parameters do not automatically repair them. Results are recorded in
`thesis_test/validation/slam_mapping_fix_results.json`; detailed replay inputs,
profile snapshots, maps, plots, and audits are under `/tmp/vfh_slam_debug`.

## 2026-11-24 — Weekly summary

This entry covers the week of November 23–29 through November 24, 2026. The main
change was turning the existing navigation stack into a seven-environment
testing setup with repeatable runs and saved evidence. The modular VFH and
SLAM-assisted A* foundation was already present before this week; the work below
extends that foundation.

### Static environments

The static suite now runs in the requested order: S1 `single_obstacle`, S2
`corridor`, S3 `u_world`, and S4 `obstacle_world`. Scenario IDs and world versions
are included in the experiment records. `open_field` remains available for
commissioning checks.

S2 was rebuilt so the robot starts facing north, follows the corridor from
`(0, 0)` toward `(0, 3)`, then turns right onto a northeast 45-degree leg to
`(3, 6)`. Both legs have a 1.50 m clear width, and the walls prevent a direct
shortcut. It uses the new `maps/corridor_v2` graph prefix. Geometry checks found
a route for the full safe footprint, and a live VFH run reached the goal at
simulation time 47.0 s, including startup.

In S4, the third obstacle moved from `(2, -1)` to `(3, -1)`. All three boxes,
their dimensions, the arena, starting pose, and `(4, 0)` goal were retained.
The direct approach is still blocked. The input layout produced a stuck VFH
run at 20.203 s; the revised layout reached the goal at 58.2 s, including startup.
The revised world uses `maps/obstacle_world_v2`. This shows reachability in one
run; equal difficulty and repeatable performance have not been established.

### Dynamic environments and navigation readiness

Three dynamic environments were added: D1 `dynamic_crossing`, D2
`dynamic_head_on`, and D3 `dynamic_blocker`. They use collidable boxes or a panel
with repeatable motion schedules based on elapsed simulation time. The current
fixtures share the `open_field` static background, start at `(0, 0, 0)`, and
finish at `(4, 0)`.

The moving models stay outside the arena during premapping. Once navigation has
the required scan, odometry, map, and TF inputs, a Gazebo pose-service adapter
starts their schedules. Motion diagnostics report the schedule phase and
service-acknowledged pose commands. Those commands are not measured obstacle
ground truth. The navigation adapter stops robot motion if the mover is missing,
stale, disabled, or failed.

Both navigation modes continue to share the local VFH controller. The
120-degree LiDAR, 0.33 m robot radius, 0.10 m safety margin, and experimental
speed limits of 0.20 m/s and 0.60 rad/s were retained.

### Repeatable runs and saved data

The comparison runner now supports `--suite static`, `--suite dynamic`, and
`--suite all`, as well as individual scenario selections. The default remains
the four static environments. A full batch of three trials per controller
contains 42 episodes across all seven environments.

Dynamic episodes require a healthy mover and record `/dynamic_obstacle_state`
alongside the existing navigation topics. Each episode saves rosbag data,
trajectory and diagnostic CSVs, summaries, process logs, configuration copies,
and artifact hashes. The copied motion schedule is the one used for the run.
Failures are retained, and both controllers use the same saved-map localization
setup and local parameters.

### Validation recorded on 2026-11-23

All three packages built successfully in a temporary installation. The checks
passed with 70 navigation tests, 23 bringup tests, and 11 runner tests: 104 in
total, with three existing copyright-template skips.

Initial mapping attempts left unknown space beside the route or inside the
starting footprint. Those failures were retained. A further premapping pass used
real scans from translated viewpoints with the movers disabled. Its actual SLAM
map supported the start-to-goal route and all 15 passing-area probes using the
unchanged 0.43 m safe radius. No occupancy cells were artificially cleared.

Six fresh, recorded dynamic episodes were then run, using the same verified
static graph for both controllers:

| Environment | VFH | VFH+A* |
|---|---|---|
| D1 crossing | Stuck after 13.104 s | Goal reached after 65.1 s |
| D2 head-on | Stuck after 15.901 s | Goal reached after 45.1 s |
| D3 temporary blocker | Stuck after 17.101 s | Goal reached after 37.8 s |

These times measure active navigation. The bag audit confirmed the required
published interfaces, changing mover commands, LiDAR returns consistent with
the commanded obstacle surfaces, and matching configuration, world, robot,
SLAM, map, and schedule hashes within every controller pair.

Both head-on runs recorded negative observed scan clearance, approximately
`-0.144 m`. Collision annotations remain unset. Goal arrival therefore does not
establish contact-free navigation, and these single runs do not establish
success rates or statistical superiority.

### Testing documentation

The workspace now has a complete [testing procedure](TESTING_PROCEDURE.md)
covering all seven environments. It explains environment setup, code checks,
premapping, pose-graph serialization, localization checks, individual and full
batches, log inspection, replay, and archiving maps and source code. A separate
[dynamic testing guide](DYNAMIC_TESTING.md) provides the shorter D1–D3 workflow.

The complete procedure's 45 Bash blocks passed syntax checks, and the packaging
and lint checks passed after the guide was added. The instructions preserve the
recorded simulation clock during bag replay and explain that actual serialized
maps must be archived separately from the runner's configuration snapshots.

### Work still needed

Collect repeated, controlled trials across all seven environments before drawing
thesis conclusions. Review the head-on bags and obtain independent collision
annotations before interpreting goal-reaching outcomes as successful navigation.
Keep the recorded VFH failures in the baseline comparison.

U-world also needs a map that preserves a connected route for the full footprint.
The existing `unreachable` SLAM-map result is an earlier limitation documented in
the validation record, rather than a new result from this week's dynamic runs.
DRL, automated contact-based collision scoring, and hardware transfer remain
outside the work completed here.

### Supporting records

Detailed outcomes and qualifications are in [VALIDATION.md](VALIDATION.md).
The compact dynamic results are stored in
`thesis_test/validation/dynamic_smoke_results.json`. The detailed dynamic bags,
pose graphs, occupancy data, and audits from this week's checks are under
`/tmp/vfh_dynamic_validation_uCGcZi`; archive those artifacts if they are needed
for longer-term reporting.
