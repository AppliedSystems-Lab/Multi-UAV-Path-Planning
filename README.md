# Urban UAV Logistics Simulation

How many deliveries can a fleet make when drones share airspace, pickup hubs and chargers? I built this MATLAB and Simulink project to study how a decision as small as delaying one departure changes the rest of a delivery day.

The planner takes its geography from a local survey. You can [configure another city](#use-another-city) with terrain, building data and virtual service sites. Budapest and Pécs are the two examples I tested. Each covers 0.18 km² and uses synthetic demand.

[Watch the MATLAB replay](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/releases/download/v1.0.0/Fleet_peak.mp4) · [Engineering report](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/releases/download/v1.0.0/Urban_UAV_Report.pdf) · [Run the project](#run-the-project) · [Experiment guide](EXPERIMENTS.md)

## Mathematics and algorithms

### 1. Find a path and check its clearance

The [survey](citySurvey.m) combines simulated LiDAR scans in a local east, north, up frame. Each voxel is 1 m wide. MATLAB inflates occupied cells by 3 m. Unknown space also blocks a delivery route.

The [RRT* experiment](Autonomous_Planner.m) samples poses in SE(3), extends the tree through valid motions and rewires nearby nodes when a lower-cost connection becomes available. It uses a 0.1 goal bias, a 60 m maximum connection distance and up to 3,000 iterations. The daily scheduler uses a separate [catalogue of 15 validated round trips](cityDayNetwork.m) so thousands of requests can reuse the same geometry.

Checking only the waypoints can miss an obstacle between them. For a voxel centre $q$ and segment from $a$ to $b$, let $d=b-a$. The closest point on the segment is

$$
u=\min\left(1,\max\left(0,\frac{(q-a)\cdot d}{d\cdot d}\right)\right),\qquad p=a+ud.
$$

A blocked voxel rejects the segment when $\lVert q-p\rVert_2 \le m+\sqrt{3}/(2r)$. Here $m$ is the tracking allowance (4 m for delivery flights) and $r$ is the number of voxels per metre. Half a voxel diagonal accounts for corner contact. The [route adjustment algorithm](trackingAwareRoute.m) uses dynamic programming to minimise the total displacement of interior waypoints while keeping valid connections. The [fixed delivery mission](runDeliveryMission.m) sets the allowed shift to zero, so a failed route sends the site layout back for review.

[Point-to-segment distance](private/segmentDistanceSquared.m) · [Swept volume](private/legVoxels.m) · [Path validation](validatePlannedPath.m)

### 2. Turn distance into flight time

The [motion planner](private/buildMotionProfile.m) starts and ends each leg at rest. For length $L$, acceleration magnitude $a$ and speed limit $v_{\max}$, it uses

$$
v_p=\min(v_{\max},\sqrt{aL}),\qquad
T_{\mathrm{leg}}=\frac{2v_p}{a}+\frac{\max(0,L-v_p^2/a)}{v_p}.
$$

Short legs have a triangular speed profile. Longer legs include a constant-speed interval. A turn through angle $\theta$ adds $\theta/\omega$ seconds at rest. The delivery defaults are 8 m/s in cruise, 2 m/s vertically, 2 m/s² for acceleration and 60°/s for turning. An 80 m horizontal leg takes 14 seconds, plus 1.5 seconds for a right-angle turn. Pickup takes 10 seconds and drop-off takes 15.

### 3. Check separation between samples

Two aircraft can pass closest between animation frames. The [continuous separation solver](private/closestApproach.m) splits their overlapping trajectories at every change of acceleration. Within a shared interval of length $\Delta t$, let $u$ run from 0 to 1, $r$ be the initial relative position, $b=\Delta v\,\Delta t$ and $c=\tfrac12\Delta a\,\Delta t^2$.

$$
s(u)=r+bu+cu^2,\qquad d_{\min}=\min_{0\le u\le1}\lVert s(u)\rVert_2.
$$

The minimum lies at an endpoint or a real interior root of $s(u)\cdot s'(u)=0$. Expanding gives the cubic

$$
2(c\cdot c)u^3+3(b\cdot c)u^2+(b\cdot b+2r\cdot c)u+r\cdot b=0.
$$

The [daily planner](private/daySeparation.m) stores these minima by route pair and departure offset. It blocks slots below **18 m**. The separate violation threshold is **10 m**. The video displays the instantaneous gap, which can be larger than the minimum over a whole flight.

### 4. Choose when to launch

**Three-aircraft uncertainty experiment.** The [scheduler](scheduleThreeUAVs.m) minimises total whole-second delay, breaking ties by earliest fleet finish. It splits each route into pieces at most 10 cm long and bounds when each piece can be occupied. For two pieces close enough to conflict, with time windows $[a_0,a_1]$ and $[b_0,b_1]$, it rejects relative departure offsets in

$$
a_0-b_1 \le \delta_B-\delta_A \le a_1-b_0.
$$

With ±1 s launch error and 7–9 m/s speed caps, the [bounded schedule](private/allowedDepartureOffsets.m) chose delays of 6, 0 and 3 seconds. On [100 matched trials](Results/Budapest_Timing_Trials.csv), passes below 10 m fell from 42 with the nominal schedule to zero. The closest observed pass was 13.61 m.

**Daily fleet experiment.** The [dispatcher](runBudapestDay.m) considers only orders that have arrived, with urgent orders first. Every 10 seconds it checks the deadline, aircraft availability, energy reserve and blocked launch slots. A successful booking reserves the route through landing. After a 30-second turnaround the aircraft takes the first available charger at its hub. A separate audit checks overlapping bookings and [replays the closest pair](replayBudapestDay.m) through the detailed mission planner.

### 5. Account for energy and score fleet designs

The [energy model](estimateDeliveryEnergy.m) adds a payload term to the empty-aircraft power for each phase. With mass $m_k$ in kilograms, phase power in watts and duration in seconds,

$$
E_{\mathrm{Wh}}=\frac{1}{3600}\sum_k\left(P_{\mathrm{phase},k}+70m_k\right)\Delta t_k.
$$

A trip must fit within 96 Wh of a 120 Wh battery to leave a 24 Wh reserve. At an ideal 600 W port, replacing 18 Wh takes 108 seconds. The [battery parameters](deliveryBattery.m) are assumptions that can be changed for a different aircraft.

To compare designs I assigned daily costs to hubs $H$, aircraft $A$ and ports $P$, plus handling per launch $N$ and electricity per kWh $E$. The [comparison](compareBudapestInfrastructure.m) scores service separately using unserved orders $U$ and late deliveries $L$.

$$
C=100H+8A+3P+0.30N+0.25E,\qquad S=C+10U+2.50L.
$$

These illustrative euro values explain why the lowest cost per parcel and the lowest overall score can favour different fleets. The [sensitivity analysis](infrastructureSensitivity.m) varies the penalty for missed orders.

## MATLAB fleet replay

[![A frame captured in MATLAB at the peak of 12 overlapping bookings, with live 3D separations and the traffic timeline](Results/figures/Fleet_peak.png)](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/releases/download/v1.0.0/Fleet_peak.mp4)

The [32-second recording](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/releases/download/v1.0.0/Fleet_peak.mp4) shows 160 seconds of simulated operations at 5× speed. I chose seed **24064** because it had the busiest moment in the [100-day benchmark](Results/Budapest_Days.csv). At 18:19:30, 12 bookings overlapped out of 100 aircraft available. Bookings include service stops. The fleet completed 1,987 of 2,000 requests that day.

[`replayFleetPeak.m`](replayFleetPeak.m) reruns the day, evaluates the motion profiles and records the MATLAB figure with `getframe` and `VideoWriter`. The aircraft symbols are enlarged for visibility. The [order ledger](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/releases/download/v1.0.0/Fleet_orders.csv) and [frame measurements](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/releases/download/v1.0.0/Fleet_peak.csv) come from that same run.

## Run the project

Open `MATLAB.prj` or start MATLAB in the repository root. I tested with MATLAB R2026a Update 3 on Windows, UAV Toolbox, Navigation Toolbox and Robotics System Toolbox. The surveys use MATLAB's `gmted2010` terrain. The first scan can take several minutes. The closed-loop flight experiment also uses Simulink.

```matlab
urbanFleetDemo                       % interactive recorded encounter, no survey needed
replayFleetPeak()                    % simulate one day and replay the peak
replayFleetPeak(Record=true)         % export MP4, PNG and CSV files under output/
[summary,daily] = compareCities(1);   % one day per design and example
assertSuccess(runtests("tests"))
```

The interactive replay follows two aircraft on a different day, seed 24001. Use the slider or **Closest approach** to inspect their 18 m gap. For the full studies, run `benchmarkBudapestDay()`, `compareBudapestInfrastructure()` or `compareCities()`. See the [experiment guide](EXPERIMENTS.md) for individual scenarios, figures and cache settings.

## Use another city

Start with terrain coverage and an OpenStreetMap building extract whose declared bounds cover your survey. The example below runs with bundled inputs. Replace the origin, file, survey edges, hub and pad coordinates, and destination assignments with your own data. The [configuration builder](configureCity.m) accepts a local name without changing the planner.

```matlab
example = logisticsCity("Pecs");
region = surveyRegion(Origin=example.Region.Origin, ...
    Buildings=example.Region.Buildings,EastEdges_m=[-150 150 450]);
c = configureCity("Example",region,example.Hubs,example.Pads,example.Destination);
[net,info] = cityDayNetwork(c);
[day,orders] = runBudapestDay(net,25001,AircraftPerHub=5,PortsPerHub=2);
disp(day)
replayFleetPeak(City=c,Seed=25001)
```

- **Coordinates.** Use a WGS84 origin in latitude, longitude and altitude. Each site row gives east, north and up in metres. Site heights are offsets from terrain at the origin. Check local terrain at each site.
- **Workload.** The default generator assumes five pickup hubs and three distinct destination choices per hub. Each row of `Destination` holds three pad indices. Both examples use eight pads. Changing the network size also requires adapting [order generation](budapestDayOrders.m).
- **Validation.** Save the configuration with `save("myCity.mat","c")` to preserve the building checksum and terrain measurements. [Network construction](cityDayNetwork.m) checks those inputs, coordinate round trips, boundaries and flight corridors. A rejected route needs revised sites or better survey coverage. Changing the city name alone does not move the network.

## What the examples showed

| Experiment | Finding | Evidence |
|---|---|---|
| 100 simulated days | 197,857 of 200,000 requests delivered by midnight. 195,356 met their deadlines. | [Daily results](Results/Budapest_Days.csv) |
| 26 infrastructure designs | On fresh demand, 25 drones and 10 ports delivered 0.52 fewer parcels per day than 100 drones and 20 ports. Estimated cost per completion fell 32%. | [Fleet comparison](Results/Budapest_Infrastructure.csv) |
| Two local layouts | With 25 drones, Budapest averaged 1,978.58 deliveries per day and Pécs averaged 1,975.67. Mean round trips differed by about 10 m. | [Matched demand](Results/City_transfer.csv) |
| Three-aircraft recovery | Combined disruptions reduced completions from 32 to 27 across 39 orders. Peak drift reached 8.21 m against a 4 m allowance. | [Recovery logs](Results/Budapest_Fleet_Recovery.csv) |

The daily benchmark uses nominal paths. Wind, sensing delays, obstacle motion and actuator limits were tested separately. The results apply to the surveyed layouts and model assumptions. Obstacle clearance under severe drift and real aircraft performance still need validation.

[All experiments and figures](EXPERIMENTS.md) · [Engineering notes](DEVELOPMENT_STATUS.md) · [Project roadmap](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/issues/27)

## Project background and AI assistance

I started this work with the [MathWorks multi-UAV path planning challenge](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Multi-UAV%20Path%20Planning%20for%20Urban%20Air%20Mobility). I used AI assistance to develop and test some scenarios, speed up the implementation of my ideas, and help with documentation and replay code. MATLAB generated the simulation results and the frames in the release video. The flights are simulated.

Building data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), under the Open Database License.
