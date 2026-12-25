# Development status

Audit date: 4 December 2026  
Verified environment: MATLAB R2026a Update 3 on Windows

| Subsystem | Implemented | Working | Tested | Missing | Recommended next action |
|---|---|---|---|---|---|
| Budapest environment | Yes | Yes | Live scene with terrain geometry and OSM content checks | Scene setup still runs on cache hits | Profile scene setup separately from the survey |
| Fixed single-UAV mission | Yes | Yes | Completed 160.00 s headlessly | Mission metrics and automated assertions | Record final position and trajectory-continuity checks |
| Interactive logistics mission | Partial | Unverified | Static analysis only because four `ginput` selections are required | Reproducible route input and automated completion check | Accept saved waypoints as an optional input |
| LiDAR mapping | Yes | Yes | Both planners share an inflated map across sessions | Accuracy and self-return analysis | Compare scanned surfaces with the original meshes |
| Autonomous RRT* planner | Yes | Yes | Seeded full run completed; endpoints and all route segments now validated | Dynamic-feasibility checks and structured result output | Add curvature, speed, and acceleration feasibility checks |
| GNSS experiment | Yes | Yes | Completed 160.00 s headlessly | Quantitative logged metrics and routing integration | Export visibility and multipath statistics |
| Two-UAV planning | Partial | Multi-leg RRT* scheduling and synchronized playback | Seeds 1 and 8 needed a 3 s delay to meet the 10 m threshold | Acceleration and turn constraints | Check feasible turn profiles against the map and separation threshold |
| Three-UAV scheduling | Working in simulation | Joint departure search and synchronized playback | Seeds 1, 8 and 24 met 10 m separation with one second of total waiting | Fixed speed and instantaneous turns | Test with constrained turn profiles |
| Unreal/Simulink visualization | Partial | Unverified | Model loads; four top-level blocks inspected | Execution verification and documented startup data | Simulate separately and document required Unreal setup |
| Automated tests | Partial | Yes | Five cache, four route, eight crossing and four fleet tests pass | Automated full mission checks | Add a repeatable delivery mission input |

## Three-UAV experiment

The three independent RRT* routes measured 329.26, 365.35 and 312.70 m.
All passed the existing state and motion checks on the inflated map.
`scheduleThreeUAVs` searches whole-second departures in order of total wait
(default budget 15 s across the fleet). It breaks ties by earliest last
arrival, then by departure order in the search. A common shift of all three
departures only adds an initial hold, so at least one drone leaves at zero.
An empty `After` means the search exhausted its budget.

`evaluateFlightSchedule` splits time at every waypoint event and evaluates
each pair continuously through the final arrival. Durations below threshold
are per pair and can overlap. At 8 m/s with a 10 m threshold, departures
[1, 0, 0] s gave a minimum of 12.716 m and zero conflict time for every pair.
A separate 0.1 ms sampling check confirmed distances and durations for five
schedules, including the previous two-drone decision [0, 3, 0] s.

## Shared Budapest survey

`budapestSurvey.m` builds the live scene, platform and sensor for each run.
It seeds the survey independently and restores the caller's random state.
The saved map already includes obstacle inflation. Only a fresh survey calls
`inflate`. The two planners use the same local MAT file and cache key.

The key includes a schema version, MATLAB version, the OSM and builder file
digests, the terrain mesh vertices and faces, origin height, resolution and
inflation radius. Changes to the survey path, frames, bounds, mesh, mounting
or LiDAR settings in the builder invalidate the file. The loader also checks
the map class and resolution. A failed survey leaves the last file intact.
New files are saved in the cache directory and renamed after the save completes.

### MATLAB R2026a Update 3 benchmark

Wall time in seconds, with hidden figures and playback enabled. Full script
times include scene and map preparation and exclude MATLAB startup.

| Planner | Fresh scene + map | Cached scene + map | Full fresh run | Full cached run |
|---|---:|---:|---:|---:|
| Autonomous | 162.916 | 7.654 | 249.765 | 98.906 |
| Multi-UAV | 189.359 | 7.317 | 253.072 | 52.902 |

These are individual runs in separate MATLAB sessions. Some benchmarks
overlapped. An additional cached multi-UAV run during overlap took 136.658 s,
including 81.847 s for scene and map preparation. The table uses the isolated
multi-UAV repeat. Timing varies with workload and live scene setup.

The multi-UAV planner built the first cache. The single-UAV planner reused it,
then rebuilt it with `ForceRebuild=true` for the reverse check. MATLAB
`isequal` confirmed matching single-flight waypoints, arrival times and last
playback position. All three multi-UAV waypoint arrays, the original sampled
separation curve, the straight crossing results and the multi-leg before/after
schedules matched exactly. The fast tests cover cache reuse, changed inputs,
forced refresh, invalid payloads, interrupted builds and truncated files.

## Multi-leg coordination

The scheduler tries whole-second delays for UAV 2, starting at zero. Both
vehicles hold their endpoints outside flight time. Once UAV 1 has finished,
waiting longer only extends the same hold. An empty `After` means that no
tested delay worked. Each trial uses the same validated ENU polylines.

The closest distance and total time below threshold come from linear relative
motion on each interval between waypoint times. Playback samples are for
display. A separate 0.1 ms numerical sweep confirmed the first passing delay
of 3 s on the Budapest routes (seeds 1 and 8). The minimum increased from
6.979 to 12.459 m and time below 10 m fell from 1.403 s to zero.

## Implemented milestone

Added `validatePlannedPath.m` and integrated it into both RRT* scripts. Planning
now stops with a specific error if no route is returned, a state is non-finite
or invalid, an endpoint is outside tolerance, or any path segment fails the
occupancy validator. The function also returns route length and validation
metrics used by the scripts.

The validation is intentionally geometric. It does not claim that a collision-
free RRT* path is dynamically flyable by a physical UAV.

## Test evidence

- 12 December 2026: `runtests("tests")` ran eight tests, all passed.
- The controlled crossing used two 68 m ENU legs through the Budapest scene
  origin in plan view, at 40 m above the terrain height at that origin. Both
  legs passed the 0.5 m motion check on the 3 m inflated map. Delaying UAV 2
  by 2 s raised minimum separation from 0 to 11.31 m. The 10 m threshold is
  an experiment parameter for vehicle-center distance.
- `Autonomous_Planner.m` after integration: completed; 329.26 m across six
  segments, all validated, with a 41.16 s trajectory duration.
- `Multi_UAV_Planner.m` after integration: completed; both routes passed state
  and segment validation.
- `single_Uav_mission.m`: completed 160.00 s.
- `GNSS_Multipath_Effect.m`: completed 160.00 s.
- MATLAB Code Analyzer: no findings in the new validator or its tests; nine
  existing low-severity findings remain in legacy scripts.

## Engineering decisions

- Preserve the current OSM and terrain environment rather than substituting a
  synthetic world.
- Preserve subsystem separation between GNSS, LiDAR mapping, mission execution,
  and multi-UAV experiments.
- Validate with the same occupancy validator and `ValidationDistance` used by
  planning, one segment at a time for R2026a compatibility.
- Use a 3 m goal tolerance because the planners' `GoalReachedFcn` uses the same
  positional threshold.
- Do not infer a conflict from crossing geometry; use time-aligned separation.

## Review points

Before changing the validation code, review the distinction between state
validity and motion validity in `validatePlannedPath.m`. Before using the current
paths for vehicle-control work, independently review the 3 m inflation radius,
8 m/s cruise speed, and missing acceleration and turn-rate constraints.
