# Urban UAV Logistics Simulation

This MATLAB project investigates UAV navigation and logistics missions in an
urban environment generated from Budapest OpenStreetMap buildings and GMTED
terrain. The current repository contains single-UAV missions, LiDAR occupancy
mapping, seeded RRT* path planning, a two-UAV separation experiment, a GNSS
multipath experiment, and an early Unreal visualization model.

The project is an engineering simulation and learning environment. It does not
yet model a complete logistics fleet, closed-loop vehicle dynamics, or a
physically validated battery system.

## Requirements

The current MATLAB sources were verified with:

- MATLAB R2026a Update 3
- UAV Toolbox
- Navigation Toolbox
- Simulink for `models/single_uav_unreal.slx`

Static dependency analysis of the MATLAB sources reports MATLAB, UAV Toolbox,
and Navigation Toolbox. The included `Geo_data/budapest.osm` file is required
by the current scripts. Terrain loading uses the `gmted2010` data source
supported by `uavScenario`.

Earlier MATLAB releases have not been tested. The interactive mission uses
`uavMission` APIs, and the Simulink model contains a Read UAV Trajectory block,
so verify API and block availability before using an older release.

## Getting started

1. Open MATLAB in the repository root or open `MATLAB.prj`.
2. Confirm that `Geo_data/budapest.osm` is present.
3. Run one experiment at a time.

```matlab
run("single_Uav_mission.m")     % Fixed NED trajectory with LiDAR
run("mission.m")               % Interactive logistics mission
run("Autonomous_Planner.m")    % Mapping, RRT*, validation, and playback
run("Multi_UAV_Planner.m")     % Two routes and separation analysis
run("GNSS_Multipath_Effect.m") % GNSS visibility and multipath
```

`mission.m` opens a top-down figure and requires four mouse-selected route
points. Choose open terrain rather than building footprints.

Run the fast route-validation tests with:

```matlab
results = runtests("tests");
assertSuccess(results);
```

## Architecture and coordinate conventions

- `Create_Scenario_Cuboid.m` builds the reusable Budapest terrain and building
  scenario.
- `single_Uav_mission.m` uses NED waypoints and an NED `uavPlatform`. Its route
  is converted to ENU only for `show3D`, using `[East, North, Up] =
  [NED(:,2), NED(:,1), -NED(:,3)]`.
- `mission.m` defines mission points in Local ENU. The parsed trajectory state
  is NED when used for camera tracking, so the visualization target applies the
  NED-to-ENU conversion explicitly.
- `Autonomous_Planner.m` and `Multi_UAV_Planner.m` use ENU consistently for
  LiDAR mapping, occupancy validation, planning, and trajectory generation.
- `validatePlannedPath.m` rejects missing or non-finite paths, invalid endpoint
  states, endpoint mismatches, and any segment that fails occupancy-map motion
  validation.

Do not pass NED positions directly to ENU visualization or planning code.

## Verified status

The following checks were run headlessly in MATLAB R2026a on 4 December 2026:

- Budapest scenario construction succeeded with a 10 Hz update rate and 160 s
  stop time.
- The fixed single-UAV LiDAR mission completed 160.00 s of simulation.
- The GNSS multipath experiment completed 160.00 s of simulation.
- The autonomous planner validated a 329.26 m, six-segment route, produced a
  41.16 s trajectory at 8 m/s, and completed trajectory playback.
- The two-UAV planner validated every route segment. UAV 1 produced a 329.26 m
  route with six segments and a 41.16 s duration. UAV 2 produced a 467.15 m
  route with ten segments and a 58.39 s duration.
- The two-UAV example's minimum time-aligned separation was 50.41 m at 18.00 s.
  This seeded run therefore demonstrates separation measurement, not a
  near-collision.
- All four synthetic route-validation tests passed.
- The Unreal Simulink model loaded successfully in R2026a. It contains four
  top-level blocks and was inspected but not simulated.

Existing images are stored under `Results/figures`.

## Known limitations

- LiDAR mapping is rebuilt on every autonomous-planner run and is the dominant
  runtime cost; no validated occupancy-map cache exists yet.
- The RRT* result is a geometric path. The current `waypointTrajectory` does not
  prove vehicle dynamic feasibility, controller stability, acceleration limits,
  or turn-rate limits.
- Obstacle clearance is represented by 3 m occupancy inflation. This is an
  experimental value, not a certified operational safety margin.
- Multi-UAV planning is independent. Separation is checked after planning, but
  there is no separation threshold, conflict resolution, replanning, task
  allocation, or fleet scheduling.
- The interactive logistics mission is not reproducible until its selected
  points are saved or supplied as inputs.
- The GNSS and LiDAR experiments remain separate from mission routing.
- The Unreal model is a visualization prototype, not a UAV dynamics or control
  model.
- There is no automated continuous-integration workflow.

## Next milestone

The highest-value next step is to make the single autonomous-planner baseline
faster and reproducible by separating occupancy-map generation from route
planning and adding a versioned cache with environment metadata. The cache must
be invalidated when the OSM data, scenario bounds, LiDAR configuration, map
resolution, or inflation radius changes.

See `DEVELOPMENT_STATUS.md` for the audit matrix and engineering decisions.
