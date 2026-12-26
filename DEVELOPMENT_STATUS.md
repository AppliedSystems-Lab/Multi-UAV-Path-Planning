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
| Two-UAV planning | Partial | Multi-leg RRT* scheduling and synchronized playback | Seeds 1 and 8 needed a 3 s delay at constant speed | Two-UAV delay search still assumes instant turns | Compare with the constrained evaluator |
| Three-UAV scheduling | Yes | Nominal and uncertainty-aware departures | 0 of 100 matched trials below 10 m with departures [6, 0, 3] s | Scheduling assumes exact tracking and a fixed speed cap per flight | Evaluate pairwise margins under larger gusts |
| Wind and position tracking | Yes | Feedback simulation with matched disturbances | 33 original warnings, 32 with extra scans, zero after route adjustment | Synthetic wind and no actuator limits | Test offset controller saturation |
| Tracking-aware obstacle avoidance | Yes | Static route adjustment and conservative map fusion | All revised legs cleared the 4 m margin | Fixed endpoints and bounded waypoint search | Try additional delivery locations |
| Unreal/Simulink visualization | Partial | Unverified | Model loads; four top-level blocks inspected | Execution verification and documented startup data | Simulate separately and document required Unreal setup |
| Automated tests | Partial | Yes | All 43 tests pass, including five corridor and replay tests | Automated full mission checks | Add a repeatable delivery mission input |

## Tracking-aware route comparison

The supplemental survey uses three 2 Hz north–south passes at eastings
−88, −64 and 60 m, with 1° vertical LiDAR resolution. The two surveys
use separate caches and each receives 3 m obstacle inflation once.
`combineSurveyMaps` merges their classifications in a copy of the first
map. Occupied takes priority over free, and free over unknown. A layer
by layer comparison verified that rule on all 9,201,600 planning voxels.
Unknown cells fell from 4,109,440 to 3,889,231. The new survey also marked
2,134 previously free voxels occupied.

`trackingAwareRoute` checks the entire straight segment against voxel
centers within the tracking margin plus half a voxel diagonal. This
conservative bound includes every voxel the 4 m corridor could touch.
On the original corridors, 575 of 74,247 distinct cells were unknown.
Extra scans lowered that count to 500. The revised corridors contain
only cells classified as free.

Each interior waypoint can stay put or move up to 8 m along one ENU
axis in 1 m steps. Dynamic programming minimizes total displacement across
the route. A final motion check validates each chosen leg. The search
reports failure if no candidate clears the margin or the fleet has no
schedule within its 15 s wait budget. This is offline route planning.

The 4 m design margin was selected using the earlier 3.67 m peak error.
The first comparison holds the routes fixed and changes only the survey.
The second runs the revised routes on the merged map with the same speed
caps, launch errors and per-aircraft noise histories. Revised durations
can change the sizes of the random matrices. `ReferenceDurations_s`
preserves the original draws and a separate stream extends longer runs.
A 1 ms replay confirmed matching offsets during the common time spans,
zero invalid samples and continuous minima within 0.000002 m of the
sampled values. Separation is checked continuously. Map warnings in
the CSV use 0.01 s samples.

The extra 100 trials used independent uniform launch and speed errors
from `2*rand(stream,100,6)-1` with local MT19937 seed 314159. Columns 1–3
shift the planned departures and columns 4–6 shift the 8 m/s speed caps.
Wind seeds were 10101 through 10200. The closest pass was 15.99 m, peak
sampled tracking error was 3.18 m and no map samples were invalid.

```matlab
Multi_UAV_Planner
writetable(tracking.Trials,"Results/Budapest_Tracking_Trials.csv")
exportgraphics(trackingFigure,"Results/figures/Budapest_Tracking_Trials.png",Resolution=130)
```

## Wind and tracking experiment

`runWindTrials` reuses each row's actual departures and speed caps. It checks
the reference minimum against the timing trial before adding disturbances.
The schedule stays fixed. Seed 10000 plus the trial number selects a local
MT19937 stream, so rerunning an individual trial gives the same inputs.

Each flight shares a horizontal wind with uniform direction and uniform
speed from 0 to 5 m/s. Each drone has independent horizontal gusts with
1 m/s standard deviation per axis and a 2 s correlation time. A 3D position
measurement bias has 0.5 m standard deviation per axis and a 3 s correlation
time. Both processes are Gaussian with exponential autocorrelation.
These are synthetic test settings.

For position error `e = actual - reference`, velocity error `v`, local
wind velocity `w` and measurement bias `b`, the offset acceleration is
`0.6*(w - v) - 1.4*v - 2*(e + b)` in SI units. The controller holds this
acceleration for 0.1 s at a time from launch through the last scheduled
arrival, including turns and destination hover. Linearity allows the two
responses to be added with the same wind and bias samples. The 2 m/s²
limit belongs to the reference trajectory. This controller has no saturation.

The continuous separation check splits time at every control update and
reference phase boundary. A separate 1 ms replay agreed on all 300 threshold
decisions and gave minima within 0.000002 m. Position error statistics and
map checks use a 0.01 s grid plus the final instant. RMS pools all samples
after each launch. The median combined RMS was 1.10 m.

The map validator rejected 0 reference, 36 wind-only, 18 tracking-only and
33 combined trials. A 1 ms replay gave the same counts. Wind and bias can
push in opposite directions. Compared with wind alone, the combined run
cleared ten warnings and added seven. The warnings were in unknown cells.
No sampled positions were classified as occupied. Sampling can miss short
excursions. The first invalid leg refers to the reference leg at that time.
Missing warning times and legs are recorded as NaN.

Regenerate both wind artifacts from the project root.

```matlab
Multi_UAV_Planner
writetable(windTrials,"Results/Budapest_Wind_Trials.csv")
exportgraphics(windFigure,"Results/figures/Budapest_Wind_Trials.png",Resolution=130)
```

## Scheduling with bounded uncertainty

The two schedules use the same validated routes, motion limits and 15 s
total wait budget. Both are selected before generating trial errors.

```matlab
robustFleet = scheduleThreeUAVs(fleetRoutes,8,10,15, ...
    Acceleration=2,TurnRate=60,DepartureError=1,SpeedError=1);
```

For each straight leg, `private/allowedDepartureOffsets.m` divides the
path into pieces at most 0.1 m long. Each piece fits inside a sphere with
radius half its length. The fastest early flight sets the earliest entry
time and the slowest late flight sets the latest exit time. This ordering
follows from the symmetric acceleration and braking profiles with fixed
turn times. The windows include turns and indefinite endpoint holds.

For every pair of pieces that could be closer than the threshold, the
code excludes relative departure offsets that allow their windows to
overlap. The whole-second search uses the remaining offsets for all three
pairs. This conservative check can reject a feasible schedule. An empty
`After` means no candidate passed within the budget. The values in
`After.PairMinimum` are nominal distances, not uncertainty bounds.

The selected departures [6, 0, 3] s gave a nominal minimum of 25.739 m
and a last arrival at 78.482 s. In the 100 matched rows the closest pass
was 13.607 m. All original CSV columns were reproduced within 1e-10.
The new `Robust` columns give the aligned launch times and measured results.

Two additional checks used the same schedule. The minimum over 64 extreme
combinations was 10.28 m. A fresh set of 100 trials gave 15.07 m.
Run these checks after `Multi_UAV_Planner`.

```matlab
stream = RandStream('mt19937ar','Seed',314159);
corners = 2*(dec2bin(0:63,6)-'0')-1;
draws = [corners; 2*rand(stream,100,6)-1];
minimum = zeros(size(draws,1),1);
for k = 1:size(draws,1)
    d = robustFleet.After.Delays + draws(k,1:3);
    f = evaluateConstrainedSchedule(fleetRoutes,d-min(d),8+draws(k,4:6),2,60);
    minimum(k) = f.Minimum;
end
disp([min(minimum(1:64)),min(minimum(65:end))])
assert(all(minimum >= separationThreshold))
```

## Timing robustness and motion limits

`runTimingTrials` uses a local MT19937 stream with seed 42. Each row has
three independent uniform departure errors in [−1, 1] s and three independent
uniform speeds in [7, 9] m/s. Each speed applies throughout that flight as
either a constant speed or a cap. Subtracting the earliest actual launch
keeps relative starts intact. Finish times use this same origin. A violation
means at least one pair was strictly below 10 m during the trial.

The 100 baseline rows were saved before implementing the motion limits.
The integrated planner reproduced them exactly. With the original [1, 0, 0] s
schedule, both models recorded 57 violations, with 47 trials in common.
Searching again at 8 m/s with motion limits gave [2, 0, 0] s. That fixed 15
constrained cases and introduced no new violations in this sample. Of the
42 remaining cases, the closest pair was 1 and 2 in 34 and 2 and 3 in eight.
This comparison uses the nominal speed to choose departures.

`evaluateConstrainedSchedule` accelerates and brakes at 2 m/s² in this
experiment. Each leg starts and ends at rest. The peak speed is the smaller
of the cap and the square root of acceleration times leg length. At a corner
the vehicle waits for the angle between successive 3D legs divided by 60°/s.
The vehicle stays on the validated polyline throughout. This approximates a
multirotor turn in place and leaves attitude and tracking dynamics unmodeled.

For each pair the code checks every phase boundary and all interior stationary
points of squared separation, including endpoint holds. Relative position is
quadratic in time on each interval, so its squared norm has a cubic derivative.
An independent 1 ms replay agreed on all 300 threshold decisions. Including
the exact instantaneous turns in the constant-speed replay put all minimum
distances within 0.000006 m of the continuous results.

Regenerate the checked-in data and plot from the repository root.

```matlab
Multi_UAV_Planner
writetable(timingTrials,"Results/Budapest_Timing_Trials.csv")
exportgraphics(timingFigure,"Results/figures/Budapest_Timing_Trials.png",Resolution=130)
```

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
8 m/s cruise speed, 2 m/s² acceleration and 60°/s turn-rate assumptions.
