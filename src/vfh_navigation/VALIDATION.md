# Validation record — November 3, 2026

The modular stack was built and exercised in the installed ROS 2 Jazzy / Gazebo
Harmonic environment. All trials preserved the original 720-ray, 120-degree
LiDAR, 0.33 m robot radius, and 0.10 m safety margin. No original-controller
comparison or DRL improvement is claimed.

## Automated checks

- Navigation: 56 tests passed, including pure-controller/planner tests, actual ROS
  message/TF2 adapter tests, and package lint/docstring checks.
- Bringup: 8 tests passed, including scenario/goal consistency and unchanged FOV.
- Comparison runner: 6 tests passed, including measurements and shutdown cleanup.
- Three existing template copyright checks remain skipped.
- All three packages built successfully using colcon in a temporary install.

Tests include captured pre-refactor histogram/steering outputs, invalid and partial
scans, sensor offset, motion-compensated acquisition timestamps, occupied-only
memory, goal replacement, stale data, clock resets, frame handling, diagonal corner
cutting, continuous footprint clearance, route following, detours, and stale
asynchronous search results. Closed-loop synthetic scans reproduce single-obstacle
avoidance and verify the full 0.43 m clearance from the obstacle surface to the
robot center. This does not establish hardware safety or contact ground truth.

## Live headless runs

| Scenario | Mode / map setup | Outcome | Simulation time | Trajectory |
|---|---|---|---:|---:|
| Open field | VFH / saved SLAM graph localization | Goal reached | 21.1 s active navigation | 3.807 m |
| Open field | VFH + A* / same saved graph and local settings | Goal reached | 21.2 s active navigation | 3.806 m |
| Single obstacle | VFH / online SLAM | Goal reached | 36.3 s including startup | 4.347 m |
| Corridor | VFH / online SLAM | Goal reached | 24.1 s including startup | 3.802 m |
| U-world | VFH + A* / saved SLAM graph localization | Timeout: `unreachable`; remained stopped | 180 s active trial | approximately zero |

The paired open-field run used the final runtime changes, including occupied-only
memory and scan motion compensation. The corridor run preceded those final
changes; it is a smoke check, not a paired comparison. The U-world map rejection
occurred before local path following, so it does not establish U-route tracking.

The corridor row describes the original straight world (version 1). S2 was revised
on November 23, 2026 to a northbound leg and 45-degree northeast leg ending at
`(3, 6)`; it uses a new `maps/corridor_v2` SLAM graph. The historical corridor run
is not evidence of live performance in that revised geometry.

## S2 version 2 check — November 23, 2026

The revised static suite is S1 `single_obstacle`, S2 `corridor`, S3 `u_world`,
and S4 `obstacle_world`; the runner uses that order and records test IDs and
world versions. Open space remains a commissioning fixture.

The corridor begins at `(0, 0)` facing north, bends at `(0, 3)`, and continues
northeast at 45 degrees to `(3, 6)`. Its clear width is 1.50 m. Geometry tests
using the actual wall collision boxes verify a route for the 0.43 m safe radius,
rejection of a direct start-to-goal shortcut, and closed outside bypasses.

A headless VFH run with online SLAM reached the goal at simulation time 47.0 s
(including startup), with a 6.892 m odometry trajectory. The initial yaw was
`pi/2`; recorded positions traversed both corridor legs. The final world position
was approximately `(2.935, 5.822)`, 0.190 m from the intended goal.

All three packages built in a temporary install. Package checks passed: 62 for
navigation, 8 for bringup, and 7 for the runner; the three existing template
copyright checks remain skipped. The live result and log are stored at
`/tmp/vfh_s2_live_result.json` and `/tmp/vfh_s2_live_check.log`.

This is a single VFH geometry/integration smoke check, without contact-based
collision scoring. Offline A* route feasibility is tested, but paired live
VFH+A* trials still require a newly premapped `maps/corridor_v2` pose graph.

ROS interfaces `/map`, TF, `/global_path`, `/local_goal`, `/navigation_state`, and
`/cmd_vel` were exercised. Rosbag recording, fresh simulation launches, SLAM
serialization/localization, structured results, and teardown were exercised through
the actual comparison runner. An interrupted-run shutdown race found during
validation was fixed and covered by a regression test.

## S4 version 2 check — November 23, 2026

The input layout placed the first and third boxes at `(2, 0)` and `(2, -1)`.
Their 0.50 m surface-to-surface slot is narrower than the 0.86 m safe diameter.
A headless VFH run with online SLAM stopped with `stuck_without_global_planner`
at simulation time 20.203 s, near odometry position `(1.199, -0.875)`.
The world already had a geometric route around the cluster; this failure was
local navigation, not proof that the goal was physically unreachable.

Only the third box moves, to `(3, -1)`. All three box dimensions, arena, spawn,
goal, sensor geometry, safety radius, and controller parameters are retained.
Geometry tests confirm a footprint-safe A* detour and reject the direct route.
The scenario is version 2 and uses a fresh `maps/obstacle_world_v2` map prefix.

One headless VFH smoke run with online SLAM reached `SUCCEEDED` at simulation
time 58.2 s (including startup), with a 6.146 m odometry trajectory. Its final
odometry position was approximately `(4.022, 0.062)`, 0.066 m from the nominal
goal. This is evidence of reachability in a live run, not a success-rate estimate
or a claim of contact-free travel. No live A* tracking result is claimed here.
The before/after results and logs are under `/tmp/vfh_s4_original*` and
`/tmp/vfh_s4_live*`. Both layouts retain a blocked direct approach; equal task
difficulty is not established by preserving obstacle counts and dimensions.
All package checks passed after this change: 64 navigation, 8 bringup, and
7 runner tests; the three existing template copyright skips remain.

## Version 1 dynamic integration checks — November 23, 2026

D1 `dynamic_crossing`, D2 `dynamic_head_on`, and D3 `dynamic_blocker` now have
collidable moving-box fixtures, deterministic simulation-time schedules, a
Gazebo pose-service adapter, readiness/fault diagnostics, and paired-trial
logging. All three preserve the exact `open_field` static geometry, spawn,
and final goal. Motion diagnostics contain acknowledged commands, not measured
obstacle ground truth. Missing, stale, disabled, or failed motion stops navigation.

All three packages built in a temporary install. Checks passed: 70 navigation,
23 bringup, and 11 runner tests; the three existing copyright skips remain.

An older straight-route map left unknown detour space, and a stationary-spin /
out-and-back premapping attempt still left unknown cells at the starting
footprint. Those failures were retained. A second real premapping pass observed
the arena from translated viewpoints `(2.5, 0)`, `(-1, -1.5)`, and `(1, -2)`,
with movers disabled. The actual SLAM occupancy supports a start-to-goal route
and all 15 probes at `x = 0..4`, `y = -1.5, 0, 1.5`, using the full 0.43 m
safe radius. No occupancy cells or experimental footprint were changed. The
same serialized static graph was used for both modes in all three scenarios.

The actual comparison runner launched six fresh, headless localization episodes
with rosbag recording and copied schedules/configurations:

| Scenario | VFH outcome / active time | VFH+A* outcome / active time |
|---|---|---|
| D1 crossing | Stuck, 13.104 s | Goal reached, 65.1 s |
| D2 head-on | Stuck, 15.901 s | Goal reached, 45.1 s |
| D3 temporary blocker | Stuck, 17.101 s | Goal reached, 37.8 s |

Every episode reached sensor/map/TF and dynamic-motion readiness, retained an
ACTIVE motion runtime, and wrote summaries, CSVs, configuration snapshots,
hashes, and rosbags. Goal arrival does not establish contact-free success.
Both head-on runs recorded negative minimum observed scan clearance (about
`-0.144 m`); collision annotations remain null pending independent assessment.
These are single integration runs, not success-rate estimates or evidence of
generalization. VFH-only failures remain part of the baseline record.

Compact results are in `thesis_test/validation/dynamic_smoke_results.json`.
Detailed artifacts, pose graphs, actual occupancy, and map/bag audits are under
`/tmp/vfh_dynamic_validation_uCGcZi`. Commands, premapping requirements, and
output descriptions are in [DYNAMIC_TESTING.md](DYNAMIC_TESTING.md).

## SLAM drift correction — November 24, 2026

The user's recorded U-world sessions reproduced both rotated walls and large
map-frame corrections. The raw scans agree with Gazebo's collision geometry,
and the sensor mounting TF agrees with the generated SDF. No sensor-FOV,
mounting, robot-physics, TF-source, or RViz-frame change was needed.

SLAM Toolbox 2.8.5's legacy translation gate was discarding turning scans.
`check_min_dist_and_heading_precisely` now enables translation-or-heading
acceptance. Further replay exposed ambiguous graph corrections in repeated
geometry. The selected profile also tightens nearby-link acceptance, strengthens
the odometry preference, and reduces coarse spatial/angular searches while
keeping zero correction in both angular grids. Automatic angular expansion is
disabled. Scan matching, loop closing, and Ceres graph optimization remain active.
The profile assumes the existing accurate Gazebo odometry.

Each replay used a fresh mapper, original scan/odometry headers, and recorded
static TF. The replay generated only the odometry transform, excluding the old
mapper's corrections. The captured clock was thinned to 50 Hz and replayed at
three times speed. All captured scans were published. Occupancy cells were not
edited. SDF collision geometry was used for scoring and route checks only.

| Recorded session | Measure | Original profile | Corrected profile |
|---|---|---:|---:|
| `premap_u_world_20261124_104158` | Accepted pose updates | 74 | 148 |
| Same | Maximum map-to-odom translation | 0.801 m | 0.072 m |
| Same | Maximum absolute yaw correction | 11.60 degrees | 0.60 degrees |
| Same | Mapped-surface error, 95th percentile | 0.926 m | 0.065 m |
| `premap_u_world_20261124_103707` | Accepted pose updates | 879 | 1,401 |
| Same | Maximum map-to-odom translation | 0.955 m | 0.157 m |
| Same | Maximum absolute yaw correction | 11.62 degrees | 0.75 degrees |
| Same | Mapped-surface error, 95th percentile | 0.519 m | 0.106 m |

Surface error measures the distance from occupied cell centers to the nearest
actual SDF collision-box boundary. It measures alignment of mapped surfaces,
rather than completeness of unobserved space. The values above compare fresh
mapping replays; they do not alter the user's saved bags or maps.

Turning-scan acceptance alone improved the short session but still allowed
large graph corrections in the longer session. Adding either disabled response
expansion or a stricter nearby-link threshold to that profile also failed to
stabilize the session. The final configuration matches the tested bounded,
centered profile.

The corrected long-session occupancy supports a footprint-checked A* route from
`(0, 0)` to `(10, 0)`. Its continuous center-to-physical-obstacle distance is at
least 0.444 m, or 0.448 m after applying the final map-to-odom transform, exceeding
the unchanged 0.43 m safe radius. Live tracking of this U-world route remains a
separate acceptance step.

A fresh headless Gazebo full-turn test in U-world completed at simulation time
24.564 s. Its mapped-surface error at the 95th percentile was 0.0225 m, with
map-to-odom translation/yaw changes at numerical noise levels. The test maps the
surfaces visible from the starting area; it does not establish full-world
coverage. All 25 bringup tests passed, with one existing copyright skip. The new
actual-SLAM regression requires fresh pose updates while the base rotates with
exactly zero translation; a second regression checks centered search grids.
The original profile failed the rotation regression with only one accepted scan,
confirming that the test detects the reported defect.

The scan gate and matcher semantics were checked against the installed version's
[SLAM wrapper](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/src/slam_toolbox_common.cpp#L702-L757)
and [Karto matcher](https://github.com/SteveMacenski/slam_toolbox/blob/2.8.5/lib/karto_sdk/src/Mapper.cpp).
Compact evidence is in `thesis_test/validation/slam_mapping_fix_results.json`.
Detailed data and the before/after plot are under `/tmp/vfh_slam_debug`.
Previously distorted pose graphs require remapping or regeneration from scans.

## Historical U-world map limitation (before November 24, 2026)

The following observations describe the earlier experimental graph. The
November 24 correction above establishes a viable route on a newly reconstructed
SLAM map; the earlier graph and failed trials were retained.

A conservative 0.05 m raster of the actual U-world SDF supports a collision-checked
13.44 m route with the full 0.43 m safe radius. The saved SLAM map from the
experimental premapping pass does not: replaying its first recorded map finds a
point-robot path but no route even at radius 0.33 m. The runtime correctly reports
`unreachable` and keeps zero velocity. The experimental footprint was not reduced.

This identifies a remaining map/clearance integration issue: the observed SLAM map
does not preserve a robot-width connected corridor in this trial. Review its
coverage, wall reconstruction, and localization before claiming that A* improves
U-world success. Additional premapping viewpoints or SLAM tuning may be needed;
this is not resolved by the offline world-grid result. Every scenario need not
succeed for the runner to record a valid failure.

## Artifacts and reproduction

Commands are in [README.md](README.md). Compact machine-readable results are in
`thesis_test/validation/smoke_results.json` in the workspace. Detailed temporary
artifacts remain under `/tmp/vfh_validation`:

- `run_05/open_field`: paired run, copied configurations, hashes, CSVs, and rosbags.
- `u_run_01/u_world`: the retained U-world failure with map, TF, paths, and states.
- `maps`: the experimentally collected SLAM pose graphs; these are not packaged
  canonical scenario maps and should not be used for thesis statistics without
  inspecting their coverage and alignment.

Earlier temporary runs retain the failures that motivated the fixes. Collision
annotations are null; minimum observed clearance is not collision truth. These
smoke runs establish execution and failure reporting, not statistically reliable
navigation performance or generalization.
