# Urban UAV Logistics Simulation

I started this project with the [MathWorks multi-UAV path planning challenge](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Multi-UAV%20Path%20Planning%20for%20Urban%20Air%20Mobility). I wanted to see how a drone could find its way through Budapest. Adding a second drone raised a different question. If two deliveries need the same airspace, how much difference can a later departure make?

![Budapest buildings and terrain in the MATLAB UAV scenario](Results/figures/Budapest_urban_scenario.png)

The buildings come from OpenStreetMap. The grey surface is the terrain. Together they give the simulated LiDAR something to measure as the drone flies over the city.

## From a survey flight to a route

The survey drone flies back and forth over the scene. MATLAB combines its LiDAR scans into a 3D occupancy map, expands the mapped obstacles by 3 m, then runs RRT* to find a route. The planner checks the waypoints and the segments between them against that map before playback.

![LiDAR occupancy map with individual buildings and terrain visible](Results/figures/LIDAR_Occupancy_Map.png)

In the two-drone run below, the routes measured **329.26 m** and **467.15 m**. The lines look close from this angle. When I compared the drones’ positions every half second, the smallest sampled distance was **50.41 m at 18 s**.

![Two independently planned RRT* routes through the Budapest occupancy map](Results/figures/TwoUAVs_RRT.png)

## What happens if both drones reach a crossing together?

To isolate the effect of departure time, I used two straight 68 m routes across the same point on the Budapest map. Both drones travel at 8 m/s. If they leave together, they meet at the crossing after 4.25 s. I kept both routes fixed and delayed the second departure one second at a time.

| UAV 2 departure delay | Closest distance | UAV 2 arrival |
|---:|---:|---:|
| 0 s | 0.00 m | 8.50 s |
| 1 s | 5.66 m | 9.50 s |
| 2 s | 11.31 m | 10.50 s |

![Distance between the drones over time for simultaneous departures and a two-second delay](Results/figures/Budapest_Crossing_Delay.png)

**Two seconds was the first delay that met the 10 m threshold** I chose for this experiment. UAV 1 still arrived at 8.50 s. For these straight legs the code calculates closest approach between samples and includes the time each drone spends waiting at its start or destination.

## What changes when the drones turn?

I kept the same Budapest delivery locations and used RRT* seeds 1 and 8 to get a pair of routes that pass close together. The first drone follows six segments and the second follows seven. Both change altitude along the way.

The surprising part was that **waiting one second made the conflict worse**. It put the second drone closer to the first one as their routes converged.

| UAV 2 delay | Closest distance | Time below 10 m | Both deliveries complete |
|---:|---:|---:|---:|
| 0 s | 6.98 m | 1.40 s | 45.67 s |
| 1 s | 2.88 m | 1.88 s | 46.67 s |
| 2 s | 6.62 m | 1.47 s | 47.67 s |
| 3 s | 12.46 m | 0 s | 48.67 s |

![Budapest RRT* routes and both drones at their closest approach after a three second delay](Results/figures/Budapest_RRT_Coordination.png)

For this comparison each drone flies at 8 m/s along the validated line segments and changes direction instantly at each waypoint. The scheduler checks the entire time between consecutive turns, departures and arrivals. The moving markers follow that same model. The earlier 50.41 m result uses a different second route (seed 2) and sampled `waypointTrajectory` positions.

## What happens when a third drone joins?

I added a third delivery across Budapest and tried the same three-second delay that worked for the first two drones. It brought UAVs 2 and 3 within **0.39 m** of each other.

I kept all three routes fixed and let the scheduler choose which drone should wait. Delaying UAV 1 by just one second kept every pair above 10 m. UAV 2 had the longest flight and still finished at 45.67 s, so that one second of waiting cost us nothing on the final delivery time.

| Departures for UAVs 1, 2, 3 | Closest 1 and 2 | Closest 1 and 3 | Closest 2 and 3 | Last arrival |
|---|---:|---:|---:|---:|
| Together | 6.98 m | 25.38 m | 12.72 m | 45.67 s |
| UAV 2 waits 3 s | 12.46 m | 25.38 m | 0.39 m | 48.67 s |
| UAV 1 waits 1 s | 12.85 m | 26.56 m | 12.72 m | 45.67 s |

![Three Budapest routes with synchronized positions and closest pair distances for three departure schedules](Results/figures/Budapest_Three_UAVs.png)

The chart follows whichever pair is closest at each instant. The map shows the chosen schedule at 17.23 s, when UAVs 2 and 3 are closest. The 10 m threshold is a simulation setting. The drones hold their positions before departure and after arrival.

## Run it in MATLAB

I tested the scripts with **MATLAB R2026a Update 3**, **UAV Toolbox**, and **Navigation Toolbox**. Open `MATLAB.prj` or start MATLAB in the repository root. The scripts use the included `Geo_data/budapest.osm` and the `gmted2010` terrain source.

```matlab
Multi_UAV_Planner
```

This loads or builds the Budapest map, runs the earlier two-drone experiments and finishes with the three-drone replay at four times simulation speed. The console prints the minimum distance, closest approach time and time below the threshold for each pair. You can replay the flights or try a different threshold without repeating the survey.

```matlab
showCoordinatedFlights(map3D, fleet, 1)         % three drones at real time
trialFleet = scheduleThreeUAVs(fleetRoutes, cruiseSpeed, 15);
showCoordinatedFlights(map3D, trialFleet, 0)    % inspect closest approach
showCoordinatedFlights(map3D, coordination, 1)  % original two-drone replay
trial = resolveCrossingDelay(waypoints1, alternateWaypoints, cruiseSpeed, 15);
showCoordinatedFlights(map3D, trial, 0)         % static closest approach
```

| To explore | Run |
|---|---|
| A single drone following a fixed route with LiDAR | `single_Uav_mission` |
| One RRT* route from survey to playback | `Autonomous_Planner` |
| Takeoff, delivery hover, return and landing | `mission` (click four points in open terrain) |
| Satellite visibility and multipath along a flight | `GNSS_Multipath_Effect` |

## Reusing the LiDAR survey

The first time you run `Autonomous_Planner` or `Multi_UAV_Planner`, MATLAB flies the survey and saves the inflated occupancy map in `cache/budapest/occupancy.mat`. Both scripts use that file, even after you restart MATLAB. You can change delivery points, RRT* seeds or departure times without flying the survey again.

Each run still creates the Budapest scene for visualization and checks the terrain geometry and OpenStreetMap file. Changes to either, the MATLAB version, the survey code (including sensor settings), map resolution or inflation radius trigger a fresh survey. Keep survey settings in `budapestSurvey.m`. Even a comment edit in that file triggers a rebuild.

```matlab
disp(cacheInfo)                       % after either planner, see Hit, File and Seconds
budapestSurvey(ForceRebuild=true);    % refresh the shared map for the next run
```

The timing covers scene preparation and map loading or generation. Planning and playback take additional time. The cache is local and Git ignores it. A damaged or missing file can be rebuilt from the original inputs.

Run the cache, route and crossing tests from the project root.

```matlab
results = runtests("tests");
assertSuccess(results);
```

## Notes for changing the simulation

The planners use **East, North, Up** coordinates in metres. The fixed single-drone mission uses **North, East, Down**. To plot one of its waypoints in the scene, convert it with `enu = [ned(2), ned(1), -ned(3)]`.

The RRT* experiments check route geometry against a simulated map. Testing acceleration, turning limits and closed-loop tracking is still ahead. The Simulink model in `models/single_uav_unreal.slx` is an early visualization experiment. It was checked to load in R2026a and still needs a simulation run.

The [development notes](DEVELOPMENT_STATUS.md) include the timing comparison and the checks I used to verify that loading the map gives the same results.
