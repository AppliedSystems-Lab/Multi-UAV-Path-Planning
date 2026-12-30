# Development status

Audit date: 4 December 2026  
Verified environment: MATLAB R2026a Update 3 on Windows

| Subsystem | Implemented | Working | Tested | Missing | Recommended next action |
|---|---|---|---|---|---|
| Budapest environment | Yes | Connected survey tiles and source checks | 240 m crossing, blocked and unknown crossings, original delivery replay | Scene setup still runs on cache hits | Profile scene setup separately from the survey |
| Fixed single-UAV mission | Yes | Yes | Completed 160.00 s headlessly | Mission metrics and automated assertions | Record final position and trajectory-continuity checks |
| Single-UAV logistics mission | Yes | Headless round trip | Two identical Budapest logs, invalid destination and interrupted handoffs | Terrain contact | Compare simulated and measured service times |
| Delivery requests | Yes | Fixed and seeded arrivals | Six pad pairs, separate queue replays, malformed orders and release boundaries | Field demand data | Compare longer shifts |
| Fleet scheduling | Yes | Configurable IDs, routes, launch windows, speed caps and priorities | 24 Budapest shifts with 1, 3, 5 and 10 aircraft plus independent crossing replays | Larger workloads | Increase concurrent demand |
| Full-day benchmark | Yes | Fixed routes, shared hub pads, charging and resumable days | 100 days, 200,000 orders and 100 detailed encounter replays | Ground movements and field demand | Compare with measured arrival patterns |
| City comparison | Yes | Shared survey, routing and dispatch in Budapest and Pécs | 600 days, 30 routes and six closest encounter replays | Measured building heights and local demand | Repeat with several site layouts in each city |
| Infrastructure comparison | Yes | Hub placement, available charging ports and fleet size | 26 designs, fresh workloads and a hub outage | Measured costs and transfer between hubs | Check sensitivity to different demand patterns |
| Event mode | Yes | Reuse validated flights and skip distant parked peers | Detailed replays and process peaks for 10, 25 and 50 available aircraft | Sustained high traffic | Repeat under disruptions |
| Shared flight corridors | Yes | Exclusive segment bookings, closures and priority changes | Six matched Budapest replays including opposing traffic and an airborne hold | Detours when no stop is available | Compare multiple connected crossings |
| Shared charging | Yes | Mapped pads, compatible ports and turnaround | One port, two ports, individual port failure and station outage | Charging taper and battery losses | Compare partial charging strategies |
| Dispatch policies | Yes | Urgent first and deadline first | 100 paired shifts with one added urgent order and a hub outage | Broader outage patterns and fleet sizes | Repeat the comparison as the fleet grows |
| Delivery energy | Yes | Configurable phase and payload model | Constant power, four Budapest trips, interrupted hold and payload limit | Aircraft calibration | Compare against measured battery use |
| Dispatch and diversion | Yes | Reserve checks at stops | Nine Budapest cases including a deliberately low reading | Continuous monitoring between stops | Test disruptions during a fleet shift |
| Interactive logistics demo | Yes | Unverified | Static analysis only | Manual check of the four map selections | Use `mission` for interactive flights |
| LiDAR mapping | Yes | Yes | Both planners share an inflated map across sessions | Accuracy and self-return analysis | Compare scanned surfaces with the original meshes |
| Autonomous RRT* planner | Yes | Yes | Seeded full run completed; endpoints and all route segments now validated | Dynamic-feasibility checks and structured result output | Add curvature, speed, and acceleration feasibility checks |
| GNSS experiment | Yes | Yes | Completed 160.00 s headlessly | Quantitative logged metrics and routing integration | Export visibility and multipath statistics |
| Two-UAV planning | Partial | Multi-leg RRT* scheduling and synchronized playback | Seeds 1 and 8 needed a 3 s delay at constant speed | Two-UAV delay search still assumes instant turns | Compare with the constrained evaluator |
| Three-UAV scheduling | Yes | Nominal and uncertainty-aware departures | 0 of 100 matched trials below 10 m with departures [6, 0, 3] s | Scheduling assumes exact tracking and a fixed speed cap per flight | Evaluate pairwise margins under larger gusts |
| Wind and position tracking | Yes | Feedback simulation with matched disturbances | 33 original warnings, 32 with extra scans, zero after route adjustment | Synthetic wind and no actuator limits | Test offset controller saturation |
| Tracking-aware obstacle avoidance | Yes | Static route adjustment and conservative map fusion | All revised legs cleared the 4 m margin | Fixed endpoints and bounded waypoint search | Try additional delivery locations |
| Moving obstacle | Yes | Event-triggered holds and detours | 100 matched straight crossings, 63 holds and 37 detours | Single crossing location | Vary the encounter geometry |
| Delayed and noisy obstacle reports | Yes | Repeated checks at the last stop and an in-flight monitor | 82, 86 and 82 passes per 100 | 40 first reports arrived too late across the three sets | Explore earlier detection |
| In-flight braking and diversion | Experimental | Optional response to the first warning | 81, 84 and 82 passes per 100 | Four previously successful flights became unresolved | Investigate earlier responses on short warnings |
| Closed-loop flight replay | Yes | Scripted Simulink model and MATLAB equivalent | Four matched maneuvers in each of four load, wind and force cases | Aircraft calibration and attitude dynamics | Check available control force before accepting a tracking margin |
| Outage recovery | Experimental | Bounded holds and return to a mapped hover site | 236 deliveries and 14 controlled aborts in 300 five-second outages | One recovery attempt, no landing or battery model | Model the complete delivery and return |
| Fleet recovery | Experimental | Local launch restrictions and loaded returns to home | 18 matched shifts, 234 order outcomes and two detailed replays | Continuous rerouting and obstacle checks on disturbed paths | Test independent seeds with heavier traffic |
| Unreal/Simulink visualization | Partial | Unverified | Model loads; four top-level blocks inspected | Execution verification and documented startup data | Simulate separately and document required Unreal setup |
| Automated tests | Partial | Yes | 172 passed, including custom city configuration and boundary checks | Braking missed the 500 ms budget on two earlier cold starts | Measure start-up latency separately from steady operation |

## Release replay

Run `replayFleetPeak(Record=true)` from the project root to write the video, peak frame, 2,000 order records and 640 frame measurements to `output`. The default seed 24064 had the highest simultaneous booking count in the 100-day study. The busiest instant was 18:19:30, with 12 active bookings and 1,484 deliveries completed so far. The fleet finished with 1,987 deliveries, including 1,972 on time.

The replay evaluates the same piecewise acceleration profiles used by the scheduler every 0.25 simulated seconds and encodes 20 frames per second. It shows the first peak with 80 seconds of context on each side. The nearest pair in the peak frame was 26.51 m apart. The full-day continuous audit found a minimum of 18 m earlier in the day. The two measurements refer to different times. The flight symbols are enlarged for visibility.

The release check compared all 32 deterministic daily fields with the [archived row](Results/Budapest_Days.csv), decoded the full recording and reconciled active bookings and completed deliveries at each frame against the exported order ledger. The custom configuration example also reproduced 1,977 deliveries and 1,960 on time for the five-aircraft-per-hub run of seed 25001 in Pécs.

## Budapest and Pécs

Run these commands from the project root in MATLAB R2026a with UAV Toolbox, Navigation Toolbox and access to the `gmted2010` terrain data.

```matlab
c = logisticsCity("Pecs");                 % inspect the version 1 inputs
[net,info] = cityDayNetwork(c);            % validate one network
[summary,daily,coverage,sites] = compareCities();
assertSuccess(runtests("tests"))
```

`compareCities()` builds both networks itself. Pass a count between 1 and 99 to run fewer days without writing the tables or figure. Each city has its own survey and day results under `cache/budapest` or `cache/pecs`. To rescan a city, run `citySurvey(c.Region,ExpectedSHA256=c.BuildingSHA256,ForceRebuild=true)` before the comparison.

### Survey and coordinate checks

[Both configurations](logisticsCity.m) use two adjoining tiles from −150 to 450 m east and −150 to 150 m north. The WGS84 origins are 47.507014315° N, 19.047183801° E in Budapest and 46.0725° N, 18.2110° E in Pécs, both at altitude zero. Site offsets and the 40 m cruise offset are relative to terrain at each origin. The [site export](Results/City_sites.csv) gives ENU positions, local terrain and converted geographic coordinates. These are virtual service points.

The builder checks extract bounds and SHA-256, imports building meshes and samples terrain every 50 m at 91 grid points. The origin and sampled elevation extremes must match the configuration within 5 cm. Round trips through geographic coordinates for sites, motion knots and survey corners had errors below 0.00001 m. That measures numerical consistency only. The site and flight checks include a 4 m margin inside the planning volume. The mission planner also checks the swept corridor against the inflated map, treating unknown space as blocked.

| Survey | Sampled terrain (m up) | Building meshes | Cruise layer (m up) | Free (m²) | Occupied (m²) | Unknown (m²) |
|---|---:|---:|---:|---:|---:|---:|
| Budapest | 147.92–160.94 | 58 | 196.5 | 158,292 | 2,226 | 19,482 |
| Pécs | 175.74–190.74 | 130 | 224.5 | 161,823 | 0 | 18,177 |

The [survey results](Results/City_surveys.csv) count free and occupied cells as known in the 1 m layer containing cruise altitude. Buildings below that layer can still block approaches. In Pécs the first candidate for hub 3 at (140, −40) m failed clearance on the route to pad 2. Moving the hub 20 m north cleared all three routes without changing the margin.

The [Budapest](Geo_data/budapest.osm) and [Pécs](Geo_data/Pecs.osm) extracts are © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), under the Open Database License. Across the complete extracts, 479 of 962 Budapest ways tagged `building` had a `height` or `building:levels` tag, compared with 139 of 2,695 in Pécs. Those counts include areas beyond the surveys and exclude relations. MATLAB imports heights in automatic mode. Missing tags, terrain interpolation and differences in survey visibility limit comparisons of real obstacle density.

### Matched workloads

Each city used seeds 25001–25100 for 20 drones with 10 ports, 25 with 10 and 30 with 15. The existing `runBudapestDay` scheduler takes all flight geometry from the supplied network. Every day uses 2,000 identical requests across designs, including 100 urgent requests. The comparison checks IDs, arrival times, deadlines, priority, mass, hub and route against the seeded generator. The five hubs have the same assignments to eight pads. Each city uses the same slot duration, priority rules, reserve and charging policy. There are no outages, wind or tracking disturbances in this experiment.

All 600 days passed the map, separation and reserve checks. The minimum nominal separation was 18 m. The detailed planner replayed the closest pair for each city and design. All 300 Budapest days matched the corresponding fresh reference days in the [infrastructure experiment](Results/Budapest_Infrastructure_Days.csv) across all 16 shared daily fields within 0.0000001.

For 25 drones and 10 ports, Budapest completed 197,858 of 200,000 orders and Pécs completed 197,567. The mean paired difference was 2.91 deliveries per day in favour of Budapest. An approximate 95% interval using 1.96 standard errors of the 100 daily differences runs from 2.20 to 3.62. This captures variation across demand seeds only. The 15 round trips averaged 282.73 m in Budapest and 292.66 m in Pécs with equal weight per route. Site placement changes both length and crossing conflicts, so the gap cannot be attributed to terrain alone.

The [summary](Results/City_transfer.csv) reports daily means, pooled delivery coverage, minimum separation and mean route length. The [daily table](Results/City_transfer_days.csv) retains each seed for paired comparisons.

## Infrastructure comparison

Run `[summary,bands,daily] = compareBudapestInfrastructure()` to reproduce the tables and figure. Pass a smaller count such as `compareBudapestInfrastructure(3)` for a quick check without replacing the published results. Each finished design is cached under `cache/budapest/infrastructure` with its layout, seed list, outage, network, simulation source and MATLAB version. Repricing uses the saved flight results.

### Matched demand and service rules

Each design receives the same 2,000 orders per seed. The code checks request IDs, arrival times, deadlines, priority, mass, hub assignments and routes against the generator. Destination coordinates, route-to-pad assignments and hub elevations stay fixed. Only the horizontal pickup locations change between layouts. Each of the 15 routes per layout passes the same mapped clearance checks. The experiment assumes goods are already at the assigned hub. It excludes upstream costs of moving inventory and cannot send an order to a different hub during an outage.

| Screen | What changes | What stays fixed |
|---|---|---|
| Placement | Reference, Central and Offset hub coordinates | 100 aircraft, 20 ports |
| Fleet | 10, 15, 20, 25, 30, 40, 50, 75 or 100 aircraft | Reference locations, 20 ports |
| Charging | 5, 10, 15 or 20 ports | Reference locations, 100 aircraft |
| Combined | 15 aircraft with 5 ports, 20 with 10, 25 with 10 or 30 with 15 | Repeat all four choices at each layout |

Aircraft and ports are split equally across five hubs. The three single-factor comparisons share the same reference row. The 26 distinct designs use seeds 24001–24100. For each layout, retain the least expensive design including penalties at €1, €10 and €100 per unserved order. Keep the original 100-aircraft reference as well. Freeze this shortlist before running seeds 25001–25100 twice, once in normal operation and once with a hub outage.

Hub 3 stops launches and charging from 17:00 inclusive until 19:00 exclusive. Committed aircraft can still land. A flight returning during the outage can start charging only after reopening, and a session already underway pauses without gaining energy. The queue clock ends at the first connection to a port. Time spent paused while connected extends aircraft unavailability, outside that queue measure.

### Cost model and interpretation

The prices are illustrative scenario inputs in euros. They include daily equipment allowances of €100 per hub, €8 per aircraft and €3 per charging port, plus €0.30 per launched trip for handling and €0.25 per kWh at the battery. Installed capacity costs the same during an outage. These figures exclude taxes, financing, land acquisition and grid losses.

* **Cost per completed delivery** divides total operating cost across all days by all deliveries completed by midnight. It includes the cost of late returns. It excludes penalties.
* **Coverage** is the percentage of requests delivered by midnight. The worst-pad measure averages the lowest daily percentage across the eight delivery pads. **Urgent response** measures arrival to drop-off for completed urgent requests. Read it alongside urgent completions and urgent orders delivered on time, since missing orders have no response time.
* **Score** adds a penalty to daily operating cost. An unserved order costs the full penalty and a late delivery costs one quarter of it. The daily loss column counts unserved orders plus one quarter of late deliveries. The default score uses €10 per unserved order. The paired difference and approximate 95% confidence interval use the same seed against the original 100-aircraft reference in each stage, with 1.96 sample standard errors across days.
* **Sensitivity** compares the mean cost lines for every shortlisted design. Each line starts at its operating cost and rises by its loss count per euro of penalty. The table keeps only intersections where the lowest-cost choice changes. A boundary is a tie. These thresholds apply to the tested shortlist and price assumptions.

The [daily data](Results/Budapest_Infrastructure_Days.csv) retain seed-level outcomes. The [summary](Results/Budapest_Infrastructure.csv) reports daily means except for pooled cost per completion, overall coverage and minimum separation. The [penalty ranges](Results/Budapest_Infrastructure_Sensitivity.csv) use the fresh workloads only.

## Full-day Budapest benchmark

Run `[days,intervals,example] = benchmarkBudapestDay()` from the repository root. The [scenario record](Results/Budapest_Day.json) includes coordinates, battery settings, seeds, workstation, toolboxes and pilot results. The connected survey spans east −150 to 450 m and north −150 to 150 m in the original Budapest ENU frame. It covers 0.18 km². The experiment scales the number of orders within that footprint.

### Pilot, runtime and restart

The one-hour pilot uses seed 9000, 100 requests, ten aircraft and one charging port at each hub. The dispatcher delivered 87 orders, 77 on time. Thirteen expired and six aircraft visits incurred 3.73 minutes of total charger waiting. The pilot compresses the demand curve into one hour. Its fleet and workload differ from the 24-hour study.

The published run used MATLAB R2026a Update 3 on Windows with an Intel Core 7 240H, 16 logical processors and 31.7 GiB of visible RAM. With the survey cached, setup took 7.02 s. From setup through the pilot, 100 new days, detailed replays and checkpoint writes, the study took 15.68 s. This excludes MATLAB startup and final figure and CSV export. The process peaked at 2,249 MiB through that point. Scheduling and auditing the 100 days took 4.34 s in total and replaying the closest encounters took 1.82 s. The [daily rows](Results/Budapest_Days.csv) record these stages separately. Windows peak memory includes earlier work in that MATLAB process.

Each completed day saves its order ledger, summary and replay under `cache/budapest/days`. The runner writes a temporary file before replacing a checkpoint. It checks the network, model sources and environment before reuse. Repeating the command resumes missing days. Use `benchmarkBudapestDay(24001:24100,Resume=false)` to recompute the full study. A failed day is logged in the cache and prevents replacement of the published study. All 100 days completed. A repeat produced the same daily outcomes and closest pairs, and a three-day restart reused all three checkpoints.

### Workload and decisions

* Each day starts empty with 20 fully charged aircraft and four independent 600 W ports at each of five hubs. A single shared pad per hub serves pickup and landing. Ground storage, tow time and transfers between pads and chargers are outside the geometry model.
* `budapestDayOrders` uses an independent seeded stream, a fixed hourly demand curve and uniform arrivals within each selected hour. It draws one of 15 routes uniformly and a payload from 0.2 to 2 kg in 0.1 kg increments. Exactly 100 requests per day have a 180 s deadline. The other 1,900 have 480 s.
* Each hub serves three destinations. `runDeliveryMission` validates every round trip on the inflated map with 4 m of additional clearance. The cruise speed cap is 8 m/s, vertical speed is 2 m/s, acceleration is 2 m/s² and turns take 1 s per 60°. Pickup takes 10 s and handoff takes 15 s. Aircraft return to their own hub.
* Every 10 s the dispatcher considers released orders in urgent-first order, breaking ties by arrival and ID. It chooses the longest available aircraft at the pickup hub. An unlaunched order expires at its deadline. A blocked request can retry at the next slot. Separation rejections count attempts, including retries.
* All routes have fixed geometry and timing. For each pair and possible relative launch slot, the model minimizes continuous 3D distance over overlapping motion phases. A booking blocks subsequent slots below 18 m. A separate pass checks the accepted log against those minima and counts gaps below 10 m. Each day's closest pair is rebuilt with the actual payloads in the detailed planner. This checks map validity, timing, energy, continuous separation and a 10 Hz trace with the exact closest instant.
* Flights require a 24 Wh reserve from a 120 Wh battery. After a 30 s turnaround, each aircraft fully recharges in landing order. Checks prevent double booking a port or aircraft. Energy and charger waits cover all committed round trips, including returns after midnight. An aircraft becomes available only after charging.

### Interpreting the results

The midnight ledger reconciles deliveries, expired requests, active trips, pending requests and rejections. An on-time delivery must reach the customer by both the deadline and midnight. Waiting time runs from arrival to the start of pickup for launched trips. The [confidence intervals](Results/Budapest_Day_Intervals.csv) use the daily mean plus or minus 1.96 sample standard errors across 100 independent days. They quantify variation in generated demand under fixed assumptions. The model omits weather, equipment failures and airborne recovery, so zero aborts and zero nominal clearance violations do not estimate operational risk.

The [example ledger](Results/Budapest_Day_Orders.csv) uses the first day tied for the smallest gap, seed 24001. Orders 184 and 188 share hub 3. The [replay](Results/Budapest_Day_Encounter.csv) starts when the second booking begins, at 26,160 s. The 18 m gap is vertical. All 100 aircraft were used each day through rotation, with 9 to 12 concurrent bookings at each day's peak.

## Fleet recovery under disruption

Run `[runs,orders,replay] = verifyFleetRecovery([42 48 49],SaveResults=true)` from the repository root. Each 2,500 s shift uses three Budapest pads, a shared 900 W charging port, a 30 s turnaround, 120 Wh batteries and a 24 Wh reserve. Each seed supplies the same 12 requests to all six scenarios. Order URG-001 adds a 0.5 kg parcel from P1 to D3 at 1,080 s with a 1,260 s deadline. The comparison also checks each clean shift against the original dispatcher with monitoring disabled.

### What the dispatcher sees

The simulator keeps the event schedule. Pass only the first output of `[observe,events] = fleetDisruptions("Combined")` as `Observe=observe` to `runDeliveryShift`. The dispatcher gets the latest observed horizontal disk, report age and availability at the decision time. It cannot see future positions or end times. The tests compare dispatch attempts up to the first observable warning. Times below include the start and exclude the end. Centres use local east and north in metres and the disks span the full flight column.

| Disruption | Start to end (s) | Initial centre (m) | Radius (m) | Simulation rule |
|---|---:|---|---:|---|
| Wind | 630–765 | (44, 3) | 21 | A 12 m/s south wind inside a disk moving 0.15 m/s west and 0.5 m/s south |
| Position | 690–860 | (30, −5) | 32 | The sensor reads 7 m too far east |
| Reports | 720–930 | (20, 18) | 25 | The regional obstacle monitor stops reporting. The last clear sweep is usable for one missed packet |
| Link | 995–1,175 | (−15, −55) | 60 | Loss of the regional command link blocks launches on affected routes |

Weather and position reports arrive one 5 s sample late. A missing heartbeat is observable when due. Missing obstacle reports block routes after two missed sweeps. This scenario tests loss of information without inserting a physical obstacle. Every new booking tests its straight segments against the current disks. An affected order can use another aircraft or retry after 5 s or at an earlier dispatch event.

The airborne check happens once, at rest above pickup. When the loaded leg crosses a blocked disk, the aircraft can return home carrying the parcel. The new path must clear the observed disks, mapped corridor, 18 m nominal peer margin and battery reserve. The dispatcher replaces the remaining booking, energy log and landing time. It retains the original plan if it cannot send a command or find a clear return. Four such return attempts had no clear route across the 18 shifts. Each is recorded separately from successful diversions. Stale decisions count launches or airborne checks with missing reports or a lost link, excluding rejected launch proposals.

### How results are scored

The scorer applies the hidden wind and sensor history after scheduling. It samples disk membership at the reference position above home elevation every 0.1 s and integrates the existing wind trial's tracking equations. The audit merges the correction and route knots and minimizes 3D separation continuously over each quadratic interval. A violation counts a pair whose minimum fell below 10 m at any time, including on the ground. The energy audit counts booked returns below 24 Wh separately from rejected recovery plans. It uses phase power and payload, without adding the cost of fighting wind.

An order is delayed if both runs deliver it and the disrupted drop-off is later. Added delay sums positive differences only. Queue recovery starts at the end of the last disruption and ends when the last order held by a warning launches, expires or fails. It is zero when no such orders remain. A short recovery can coexist with lost deliveries.

The detailed dispatcher reruns the closest overlapping flights during any disruption and the closest pair over any disrupted shift. It checks every attempt, order, energy interval and recovery action against event mode. The [trace](Results/Budapest_Closest_Encounter.csv) includes both ENU positions, planned and disturbed distances, tracking errors and the exact closest instant in each 30 s window. Blank encounter metrics in the [summary](Results/Budapest_Fleet_Recovery.csv) appear as `NaN` when two flights never overlap during an event. These three workloads test the response logic. They do not establish population failure rates or validate clearance from buildings under drift.

## Closed-loop flight replay

Run `[summary,traces] = verifyFlightReplay(SaveResults=true)` from the repository root with MATLAB and Simulink R2026a. This regenerates the [comparison](Results/Flight_replay.csv) and [figure](Results/figures/Flight_replay.png). The script creates a temporary block diagram, runs each case and closes its own model. Use `open_system(buildFlightReplayModel())` to explore the loaded gust case. The model workspace contains its inputs in `flight`.

For a MATLAB-only run, use `verifyFlightReplay(UseSimulink=false)` and `assertSuccess(runtests('tests/testFlightReplay.m'))`. These exercise the same cases without loading a diagram. In the Simulink run the script checks every position, velocity, actuator output and requested acceleration against a separate MATLAB implementation of the feedback equations. All four runs agreed within an absolute tolerance of 1e-8 in the respective SI units. This checks the implementation. The prediction columns use the original, simpler planner models.

### Reference and disturbances

The local axes are east, north and up in metres. The aircraft starts at rest at the origin. `buildMotionProfile` limits the climb to 2 m/s, horizontal speed to 8 m/s and acceleration to 2 m/s². Each 90° turn reserves 1.5 s at 60°/s while stationary. The climb ends at 12 m after 7 s and eastbound travel starts at 9 s. An alert arrives at 15.5 s. After a fixed 0.5 s command delay, `spliceStop` replaces the rest of the 120 m eastbound leg. The reference brakes from east 40 m to 56 m by 20 s, turns and waits until 25 s, then flies 40 m north and 40 m east. A final 5 s hover brings the run to 49.5 s.

The empty and 1.5 kg flights start in still air. The two remaining flights both carry 1.5 kg and see 8 m/s northward wind from 15 s inclusive to 19 s exclusive. Only the last flight has reduced control force, applied throughout the run. There is no sensor bias. The planner uses the same held wind correction as `evaluateWindTrial`, with acceleration offset `0.6 wind − 2 velocity_offset − 2 position_offset`. Payload changes the planner's energy estimate only.

### Feedback and measurements

Simulink runs in normal mode with the fixed-step discrete solver, a 0.1 s step and zero-order held inputs. Position, velocity and actuator states start at zero. The requested acceleration is the reference acceleration plus position error times 2 s⁻² and velocity error times 1.4 s⁻¹. Both errors use reference minus actual. The controller clips each axis to ±36 N or ±8.1 N divided by the combined mass of the 3 kg aircraft and its payload. The actuator follows this command with a 0.2 s time constant.

```text
alpha = exp(-step / 0.2)
u_next = alpha u + (1 - alpha) clipped_command
a = u + 0.6 (wind + reference_velocity - velocity)
position_next = position + step velocity + 0.5 step² a
velocity_next = velocity + step a
```

Here `u` is net control acceleration in m/s² after trim. The 0.6 s⁻¹ term models drag relative to the still-air reference. The point mass assumes gravity compensation, perfect state feedback and independent axes. A stationary turn changes the next travel direction without modelling aircraft attitude.

* **Tracking** uses the largest sampled 3D distance from the reference at the same time. Saturation time counts intervals when any requested axis exceeds its limit.
* **Delay** starts at the alert and ends at the first sample after or at the command with east acceleration at or below −1 m/s². The extra 0.2 s comes from the simulated response. The fixed command delay is separate from measured MATLAB planning time.
* **Braking distance** measures eastward displacement from the command to the first east velocity at or below 0.1 m/s. The aircraft may still be moving north. A missing response or stop before the new leg fails the replay.
* **Energy** starts with `estimateDeliveryEnergy` over the same climb, cruise, turn and hover intervals. For each interval, add the change in positive translational power, `mass × (max(0, u · velocity) − max(0, reference_acceleration · reference_velocity)) / 0.75` watts. Integrate left samples in seconds and divide by 3,600 for Wh. This assumes 75% efficiency and no regeneration. Both estimates share the baseline phase loads. Neither measures rotor power or battery losses.

The limited case saturated for 36.1 s. The planner predicted 2.50 m peak error and the replay reached 16.80 m. The 4 m tracking allowance used for both map clearance and fleet separation needs a check against wind and available force. Braking forecasts also need to include actuator response. The largest energy difference was 0.101 Wh over this short flight. Calibrate power under load and in wind before changing reserves. These tests leave dispatch rules and reserve settings unchanged.

## Event mode validation

The original shift clock already advances to the next release, landing, depot change, retry or deadline. MATLAB profiling on the original ten-pad seed 42 workload attributed 9.90 of 15.85 seconds to route validation and 1.78 seconds to checking proposed flights against peers. These inclusive profiler timings guided the changes. The [runtime comparison](Results/Budapest_Fleet_Performance.csv) uses separate runs with the profiler and graphics disabled.

With `Mode="events"`, the first request for a given aircraft, pickup and destination goes through the detailed mission planner. The shift retains its validated stops and motion phases. Every later request on that route still gets a payload check, phase energy calculation and reserve check against the current charge. Reuse depends on a fixed map, fixed per-aircraft speeds and service times, and the current model in which mass changes power draw only. The cache ends with the shift.

Each flight phase is straight or stationary. The scheduler computes the shortest distance from every home pad to each segment. Only parked aircraft farther than the 18 m threshold on every segment can be skipped. All moving peers, borderline cases and parked peers close to the route still receive continuous closest-approach checks. The final audit checks every pair through the last booked landing, including returns after the cutoff.

The acceptance limits were set before the comparison. The largest errors allowed are 0.001 s for launch, drop-off and landing times, 0.001 Wh for energy and 0.001 m for every pair's minimum separation. A single missed separation rejection fails the run. The comparison also requires identical order, attempt, energy and aircraft logs. A conflict is one launch proposal rejected for separation, including retries.

`replayFleetEvents` reruns the original inputs in detailed mode. Pass the original shift options, including any charging hubs, except for `Mode`. The replay includes the detailed profiles, pairs that came within 2 m of the threshold, orders still undelivered at cutoff and their dispatch attempts. This includes parked pairs and orders still in flight. The [small cases](Results/Budapest_Fleet_Accuracy.csv) include the published three-aircraft seed 42, seed 48 with five aircraft, and seed 49 with different speeds, deadline-first dispatch and a two-port outage from 600 to 900 seconds.

Run `./benchmarkFleet.ps1` from PowerShell in the repository root. Each fleet size starts in a separate MATLAB process, loads the original map and warms each mode on one independent order. The first timed run uses event mode. Its Windows peak working set includes MATLAB, scene setup and warm-up. The CSV also records the earlier process peak and the size of the returned shift. The subsequent detailed run uses the same inputs. Single-run timings vary with machine load and run order.

Planning includes mission validation and energy checks. Separation includes the final audit. Logging covers assignment and attempt recording, ground energy updates and final log assembly. Sensor replay is a separate timed diagnostic on the first flight. It supplies 40 synthetic observations with a quarter-second delay to `monitorFinalLeg` near drop-off. Neither shift timer includes that diagnostic. The shift benchmark assumes static obstacles and reference trajectories. It measures the cost of choosing among aircraft under fixed demand, without modeling sensor-driven rerouting during dispatch.

All six matched shifts had zero observed timing, energy and minimum separation differences. Both modes rejected the same 5,809 launch proposals for separation. In the 50-aircraft comparison, planning fell from 21.06 to 17.24 s and separation checks from 8.26 to 2.33 s. Event mode spent 0.35 s on logging. The separate 40-report sensor replay took 0.054 s.

The existing `testAlertResponse/testBrakeAndResume` check exceeded its 500 ms deadline on two fresh suite runs (583 and 645 ms). A separate sequence of four identical calls to `respondToAlert` measured 510, 64, 24 and 50 ms. The first call returned unresolved. The subsequent three chose braking. Neither the response code nor its deadline changed for this comparison. The shift speedup does not establish real-time response at startup.

```matlab
assertSuccess(runtests("tests"))
checks = verifyFleetEvents();
[row,replay] = measureFleetSimulation(25);
disp(replay.Close)
disp(replay.Attempts)
```

## Connected Budapest surveys

The original area runs from −150 to 150 m east and north. The adjacent area continues to 450 m east. These tiles follow a square grid independent of administrative boundaries. Both use a single WGS84 reference at 47.507014314851375° N, 19.04718380067424° E, altitude 0 m. All map coordinates are east, north and up in metres relative to that reference.

`surveyRegion` accepts strictly increasing `EastEdges_m` and `NorthEdges_m` spanning the origin. Alternatively, `GeoBounds=[south north west east]` converts the four geographic corners to the enclosing local rectangle using the WGS84 ellipsoid. The surface model extends 50 m beyond the outer edges. The simulated LiDAR flies 70 m above the terrain height at the origin, with a 30 m inset, at most 60 m between passes and a 2 Hz scan rate. The default flight reproduces the original ten waypoints and times. The wider flight lengthens the east–west passes and keeps the 15 s turns.

The default building source is the bundled [Budapest OpenStreetMap extract](Geo_data/budapest.osm), © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), under the Open Database License. Its declared limits are 47.49875–47.51165° N and 19.03491–19.06323° E. The builder requires a bounds declaration covering the survey. This checks geographic extent only. Missing building detail and terrain interpolation can still affect the simulation. The terrain source is MATLAB's `gmted2010`.

All scans enter one 1 m voxel grid before a single 3 m inflation pass. No internal tile edge clips a ray or an obstacle. A route must pass both the motion validator and the swept-volume check, which treats unknown cells as blocked. Survey footprints alone do not establish free space.

The cache records the full region configuration, computed trajectory, source file digest, terrain vertices and faces, ground height, MATLAB version, schema, resolution, inflation radius and hashes of both survey files. Custom regions with the same tile count share a cache filename. The full key must match before the map can be reused. Supplemental north–south passes remain specific to the original Budapest scene.

Run `./benchmarkDistricts.ps1` from PowerShell on Windows to measure the original and connected maps. It starts a fresh MATLAB process for each forced build and each cache hit. Preparation includes the live scene and cache read or survey and save. Peak working set comes from the Windows process counter after preparation and includes MATLAB startup. The verification and plotting run separately. Without matching measurement files in the local cache, `verifyDistricts` leaves those timing and memory fields empty as NaN.

The [survey measurements](Results/Budapest_Districts.csv) describe each independent scan before the optional merge. At 196.5 m up the unknown area increased from 4,917 to 19,482 m². The expanded flight missed parts of the original pickup approach. To preserve earlier coverage, `verifyDistricts` combines the two inflated surveys in a copy of the larger map over the original flight volume. The merge and subsequent route checks are outside the preparation timings.

An occupied observation wins. Where one survey is free and the other is unknown, the merge keeps the cell unknown within three voxels of an occupied observation in either map. This conservative cube covers the inflation radius. The mask reads a halo across the edge of the merge area. Unknown voxels in the overlap fell from 2,783,381 to 2,342,921. The retained map reproduced every event in the original [delivery log](Results/Budapest_Delivery_Events.csv) and the original energy total.

The crossing runs from [30, 0] to [270, 0] at 40 m above the reference ground. It clears a 4 m margin both before and after the merge. The checks also reject a copy with a blocked voxel at east 150 m and an unsurveyed crossing 75 m above the reference ground.

```matlab
assertSuccess(runtests("tests"))
region = surveyRegion(EastEdges_m=[-150 150 450]);
[map,h,~,~,info] = budapestSurvey(Region=region);  % wider survey alone
[report,fig,route,validator] = verifyDistricts(); % retains earlier coverage
```

## Shared flight corridors

Pass `Corridors=flightCorridors(sv,bounds)` to `scheduleFleet`. Each row of `bounds` defines a controlled segment in ENU metres as `[west east south north minUp maxUp]`. The row number is its ID. Routes must start and finish outside these footprints. The scheduler checks every connecting leg and crossing against the inflated map with the requested `Margin_m`. Altitude limits apply throughout each footprint, including on diagonal approaches.

For each visit the scheduler clips the motion phases to the footprint and converts the entry and exit distances to times using the acceleration, cruise and braking profiles. Turns and holds inside the segment extend the visit. Occupancy starts at entry and ends at exit, so the next booking can start exactly at release. The scheduler checks continuous pairwise distance independently across the full routes. A takeoff must pass both checks.

Use `Closures_s=[segment start_s end_s]` for one closure or stack rows for several. Supply the complete known closure list at each update. Replan with `Previous=plan`, `Now_s` and the updated airspace, starting from `plan.Jobs` to keep past holds. A priority change can reorder pending departures. Airborne flights keep their launch and flown motion. The scheduler tries whole-second holds at the last available stop before the affected crossing, then earlier stops if needed. Each trial must clear all subsequent bookings and other aircraft.

`plan.Crossings` records every visit. `plan.Reservations` keeps only active and future exclusive bookings. Replanning rebuilds these from committed flights and accepted departures. The default `MaxWait_s` limits launch delay to 120 s from the original opening time and bounds total waypoint holds when adding a closure hold. A pending flight that exhausts this budget returns `wait limit`. If an airborne flight has no safe stop in time, `UAV:Corridor:Unresolved` stops the replay. This model does not attempt an emergency detour.

### Budapest replay

The two opposing routes share a 36 m crossing and two 4 m approaches at 50 m above the survey reference ground height. A third route crosses northbound. The map check allows 4 m around each route. All flights use an 8 m/s cap, 2 m/s² ramps, 60°/s turns and an 18 m planned separation. The closure and the priority change become known at 2 s. Each replay starts from the same open schedule for its policy. `Exclusive=false` disables only the exclusive booking rule.

The [six runs](Results/Budapest_Corridors.csv) compare total launch wait, airborne hold time, individual westbound and northbound waits, last arrival and completions by 60 s. Flights per minute divides three completions by elapsed minutes to the last arrival. With the closure and urgent flight this rate fell from 3.12 to 3.02 under exclusive access. These short runs measure the clearance of one group of aircraft. They do not estimate sustained network capacity.

The analytic separation calculation checks every pair between motion changes. A second check replays positions every millisecond and at continuous closest approaches. It compares footprint occupancy with the [logged visits](Results/Budapest_Crossings.csv), checks the closure and verifies exclusive access when enabled.

```matlab
assertSuccess(runtests("tests"))
[summary,events,fig] = verifyCorridors();
writetable(summary,"Results/Budapest_Corridors.csv")
writetable(events,"Results/Budapest_Crossings.csv")
exportgraphics(fig,"Results/figures/Budapest_Corridors.png",Resolution=130)
```

## Configurable fleet scheduling

`scheduleFleet` books one flight per aircraft on routes that have already been checked against the map. This example uses a synthetic crossing in metres. Aircraft 11 stops at the origin after 6 seconds. Aircraft 32 passes through that point at 8.5 seconds.

```matlab
routes = {[-10 0 0;0 0 0;10 0 0];[0 -16 0;0 16 0]};
jobs = table([11;32],routes,[0;0],[0;0],[2;2],[1;2], ...
    VariableNames=["UAV","Route_m","Earliest_s","Latest_s","Speed_mps","Priority"]);
base = scheduleFleet(jobs,1);       % 1 m minimum in this small example
jobs.Holds = {[2 4];[]};           % add four seconds at waypoint 2
blocked = scheduleFleet(jobs,1,Previous=base,Now_s=2);
disp(blocked.Schedule)             % keeps the original flight
jobs.Holds{1} = [2 0.5];
safe = scheduleFleet(jobs,1,Previous=blocked,Now_s=3);
disp(safe.Separation)
```

Higher numeric priority goes first. Ties use the earliest closing time, opening time and positive integer ID. Starting at the later of the opening time and the planning clock, the scheduler tries one-second increments and the exact closing time. A missing launch has a reason in `Schedule`. A deferred aircraft occupies its starting pad. This greedy search can miss a feasible combination that requires moving an earlier booking or trying a finer time step. The original `scheduleThreeUAVs` search remains the reference for minimum total delay and bounded timing errors.

Replanning keeps the same aircraft and starting pads. It checks revisions to airborne flights first, preserving the motion already flown. A conflicting revision leaves the original flight in place and records the rejection. Unlaunched jobs can then be rescheduled. Both the route scheduler and the delivery shift check continuous closest approach between acceleration changes, including stationary periods and returns. The small synthetic tests independently integrate acceleration on a 1 ms grid for every pair and bound the possible gap between samples using both speed limits.

`runDeliveryShift` uses one row of `homes` per aircraft. Pass `AircraftID` for stable numeric IDs and `CruiseSpeed` for horizontal limits in m/s. For speed and initial charge, use one value for everyone or a column with one value per aircraft. Hub pad numbers still index the home rows. Each order uses the mapped route from the selected home through pickup and drop-off and back. Arrival opens the launch window and the deadline closes it. A single aircraft has an empty pair table and an infinite minimum by convention.

### Matched Budapest shifts

The [24 runs](Results/Budapest_Fleet_Scaling.csv) reuse each 12-order workload at all four sizes. Each larger fleet keeps the previous pads and adds surveyed locations. The three-aircraft checks reproduce the published counts, waits, utilization and closest approaches for seeds 42 through 45. Seeds 46 and 47 extend that comparison. All flights kept the 18 m planned margin and 24 Wh reserve. The smallest measured gap was 18.0207 m with ten aircraft on seed 43. These are reference trajectories without wind or moving obstacles.

Five and ten aircraft each scheduled every order. At 30 minutes one parcel was still in flight on each of seeds 42, 44 and 45 for both fleets. An unscheduled order has no assigned aircraft. A conflict rejection counts one candidate departure refused for separation, including retries. Runtime covers one shift from dispatch setup through the final all-pairs check. It excludes scene setup, demand generation, a warm-up mission and plotting. Timings depend on the machine.

```matlab
assertSuccess(runtests("tests"))
baseline = verifyDeliveryShift();
[runs,fig] = verifyFleetScaling();
writetable(runs,"Results/Budapest_Fleet_Scaling.csv")
exportgraphics(fig,"Results/figures/Budapest_Fleet_Scaling.png",Resolution=130)
```

## Dispatch policy comparison

The Budapest experiment uses demand seeds 42 through 141. Each pair starts with the same 12 generated requests, three 120 Wh batteries, mapped home pads, 24 Wh reserves and one 600 W port. The South hub loses charging power from 850 s until 1100 s. At 1080 s the simulator releases one additional 0.5 kg urgent order from P1 to D3, due at 1260 s. Each run continues to 2500 s so the last booking can finish its return. All 1,300 orders per policy either reached drop-off or expired.

`runDeliveryShift` keeps `Policy="urgent-first"` as the default. It ranks the urgent class first and uses the earliest deadline within each class. `Policy="deadline-first"` ranks all deadlines together and uses priority to break ties. Both then use arrival and ID, choose the earliest feasible drop-off and preserve every launched flight through landing. Decisions use released orders only. Each new arrival or change in charger availability causes another review of pending work.

| Metric | Urgent first | Deadline first |
|---|---:|---:|
| Delivered / unserved | 882 / 418 | 883 / 417 |
| Added urgent order delivered / on time | 61 / 6 | 47 / 4 |
| Mean response for the added order (s) | 246.43 | 253.49 |
| Mean response across all urgent deliveries (s) | 190.64 | 187.26 |
| Mean lateness across standard deliveries (s) | 16.52 | 19.33 |
| Unserved urgent / standard orders | 120 / 298 | 151 / 266 |
| Flight energy per completed delivery (Wh) | 27.43 | 27.47 |
| Reserve breaches | 0 | 0 |
| Minimum planned separation (m) | 18.04 | 18.04 |

Response runs from arrival to completed drop-off. Lateness is zero for an on-time delivery and otherwise counts seconds past the deadline. The table averages over delivered orders only. Unserved requests have missing response and lateness. Energy includes the flight home, service stops and turns. Each completed flight's minimum charge occurs at landing, before any recharge.

The paired CSV reports urgent first minus deadline first for each seed. It compares times on shared deliveries using the seed and request ID. Across 194 shared urgent deliveries, mean response was unchanged. For the 656 shared standard deliveries, urgent first reduced mean lateness by 0.07 s. These averages weight each shared delivery equally. The larger differences in the table reflect which orders the fleet served. Both policies delivered the added order in 47 shifts, only urgent first delivered it in 14 and neither did in 39. In 99 of the 100 pairs both rules delivered the same total number of orders.

For the first seed, the experiment also runs each rule without the outage and without the extra request. It checks earlier dispatch attempts and committed trips before each event. The comparison rejects missing pairs, changes to order inputs and inconsistent shift totals. This experiment varies demand while holding the outage and urgent arrival times fixed. It does not estimate reliability under other outage patterns.

```matlab
assertSuccess(runtests("tests"))
[runs,orders] = compareDispatchPolicies();  % use [42 45] for a short replay
[summary,pairs,fig] = summarizeDispatchPolicies(runs,orders);
writetable(runs,"Results/Budapest_Policy_Runs.csv")
writetable(orders,"Results/Budapest_Policy_Orders.csv")
writetable(summary,"Results/Budapest_Policy_Summary.csv")
writetable(pairs,"Results/Budapest_Policy_Pairs.csv")
exportgraphics(fig,"Results/figures/Budapest_Dispatch_Policies.png",Resolution=130)
```

For a quick analysis of the saved runs, load the two input tables with `readtable` and `TextType="string"` before calling `summarizeDispatchPolicies`. Omit the third output to skip the figure.

## Shared charging and turnaround

The South hub serves all three mapped home pads. A port supplies power to one aircraft at its own pad, so the aircraft stay separated and no ground transfer is simulated. The example uses 120 Wh batteries, a 24 Wh flight reserve, 30 seconds of turnaround and a constant 600 W per port at the battery. These are simulation settings. The model omits charging losses, taper and idle power.

```matlab
[s,sv] = budapestDeliveryScenario();
homes = [s.Depot_m;-10 -70 s.Depot_m(3);50 -70 s.Depot_m(3)];
[orders,sites] = budapestDeliveryRequests(s,Seed=42);
hub = chargingHub("South",1:3,1,Power_W=600,Turnaround_s=30,Outages_s=[850 1100 0]);
shift = runDeliveryShift(s,sv,orders,sites,homes,Hubs=hub);
disp(shift.Charging)
disp(shift.Aircraft)
```

- Hub pad IDs index the rows of `homes`. Each pad can belong to one hub. Pass an array of hubs for independent queues. Omit `Hubs` to reproduce the original shift.
- The third argument to `chargingHub` is the port count. `Power_W` accepts a single rate or a rate per port. Each row of the logical `Compatible` matrix represents a pad in the supplied order and each column represents a port. A pad with no compatible port can use only its existing charge.
- After turnaround, the earliest ready aircraft takes the first free compatible port. Lower pad IDs win ties. Aircraft with compatible ports charge to capacity before dispatch, including partially charged aircraft at shift start. The initial queue skips turnaround.
- Each outage row is `[start_s end_s port]`. Port zero takes the entire station offline. The interval includes the start and excludes the end. An affected aircraft keeps its charge and original queue time. It can switch to a free compatible port. Unaffected sessions keep their ports.
- The scheduler reviews pending orders at landing, turnaround completion, charge completion and outage boundaries. `shift.Energy` tracks signed power and battery energy through each flight and ground interval. `shift.Charging` records occupied intervals. The charge at the shift cutoff includes only elapsed time.

In the two-aircraft control, both packs started at 100 Wh. At 600 W, each needed 120 seconds to reach 120 Wh. With one port the second aircraft waited 120 seconds. With two ports both started immediately. In a separate interruption test a 60-second outage delayed launch from 120 to 180 seconds.

| Seed 42 case | UAV 1 queue (s) | UAV 2 queue (s) | UAV 3 queue (s) | Fleet queue (s) | Energy added (Wh) |
|---|---:|---:|---:|---:|---:|
| One port | 125.54 | 240.33 | 319.68 | 685.56 | 197.65 |
| Two ports | 0 | 0 | 0 | 0 | 236.12 |
| One port with outage | 401.68 | 374.19 | 433.31 | 1209.18 | 155.98 |

`Queue_s` sums aircraft time waiting for a port, including interrupted service. It excludes turnaround and time receiving power. `MeanWait_s` measures order wait only for flights that launched. Five orders expired during the outage experiment, so its lower mean order wait reflects fewer launches. Each run ended with one order in flight and maintained at least 18.26 m separation.

`verifyDepotCharging` checks continuous coverage of each aircraft's timeline, energy conservation, battery limits, exclusive port occupancy, outage intervals and dispatch decisions before the interruption. To reproduce the published files, run the following from the repository root.

```matlab
assertSuccess(runtests("tests"))
[report,fig] = verifyDepotCharging();  % omit fig to run without graphics
for name = ["Summary","Aircraft","Orders","Depot"]
    writetable(report.(name),"Results/Budapest_Charging_"+name+".csv")
end
exportgraphics(fig,"Results/figures/Budapest_Depot_Charging.png",Resolution=130)
```

## Three-UAV delivery shift

The simulator releases orders at their arrival times. Under the default policy, urgent orders come first. Earlier deadlines, arrival times and request IDs break ties in that order. For each request, the dispatcher checks every idle aircraft and selects the earliest feasible drop-off. Equal drop-off times favour the lower UAV number. A blocked order can wait while another launches.

Each aircraft starts on its own surveyed pad with 120 Wh and must keep 24 Wh through landing. There is no charging or turnaround delay. The dispatcher checks the entire trip with `dispatchDelivery` before launch. It computes continuous closest approach against the other aircraft, including parked periods and both return flights. The planned minimum is 18 m, allowing 4 m drift on each side of the 10 m threshold. These runs use reference trajectories without wind or moving obstacles.

The queue is reviewed at arrivals, landings and pending deadlines. A separation conflict adds a retry five seconds later. Each booking runs through landing. A waiting order expires at its deadline. A launched order can finish late. Permanent rejections, including insufficient energy once every aircraft has been checked, count as failed. Each candidate decision is in `shift.Attempts`. Invalid inputs retain their reason in `shift.Orders`.

At the cutoff, an order awaiting drop-off in flight counts as active. A completed handoff counts as delivered even during the return. Unassigned and future orders count as pending. The order log includes predicted times for committed flights. Aircraft charge and busy time stop at the cutoff. Utilization divides time booked, including service and return, by available aircraft time. Mean wait covers arrival to launch for dispatched requests. The on-time rate uses all input orders as its denominator.

| Seed | Delivered | Expired | Failed | Pending | Active | On time / 12 | Mean wait (s) | Utilization | Closest pair (m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 42 | 9 | 0 | 3 | 0 | 0 | 7 | 37.96 | 31.5% | 20.90 |
| 43 | 9 | 0 | 3 | 0 | 0 | 9 | 41.62 | 31.6% | 18.26 |
| 44 | 9 | 1 | 2 | 0 | 0 | 9 | 87.52 | 31.9% | 18.74 |
| 45 | 9 | 0 | 3 | 0 | 0 | 9 | 72.32 | 31.3% | 18.91 |

Reversing the input rows reproduced the entire seed 42 result. Each UAV completed three deliveries. No flight in these four workloads overlapped another booking on the same UAV, breached the planned separation or consumed the reserve. The three unserved seed 42 requests were BUD-008, BUD-011 and BUD-012. Two urgent orders, BUD-009 and BUD-010, missed their deadlines by 59.41 s and 1.90 s.

```matlab
assertSuccess(runtests("tests"))
[shift,fig] = verifyDeliveryShift();  % omit fig for a headless run
writetable(shift.Orders,"Results/Budapest_Shift_Orders.csv")
writetable(shift.Aircraft,"Results/Budapest_Shift_Aircraft.csv")
writetable(shift.Attempts,"Results/Budapest_Shift_Attempts.csv")
exportgraphics(fig,"Results/figures/Budapest_Delivery_Shift.png",Resolution=130)

[s,sv] = budapestDeliveryScenario();
for seed = 43:45
    [requests,sites] = budapestDeliveryRequests(s,Seed=seed);
    trial = runDeliveryShift(s,sv,requests,sites,shift.Aircraft.Home_m);
    disp(trial.Summary)
    disp(trial.Separation)
end
```

## Budapest delivery requests

`budapestDeliveryRequests` returns the complete workload for the simulator and a catalogue of mapped pads. Request IDs are unique within each shift. Times are seconds from the start of the shift. A deadline applies to completed drop-off, so a deadline can fall after the arrival period ends. Pickup and destination IDs refer to the catalogue's East, North and Up coordinates in metres.

The fixed workload has five orders, including two arrivals at 45 s and an urgent parcel at 75 s. Supplying a seed selects a synthetic 30-minute shift. Each quiet ten-minute period has two orders and the middle ten minutes have eight. A local MATLAB random stream draws whole seconds uniformly within each period, allowing ties. It samples two pickup sites and three destinations uniformly, payloads from 0.2 to 2.0 kg in 0.1 kg steps, and urgent priority with probability 0.2. Standard orders allow eight minutes and urgent orders allow three. These values are experiment settings.

`deliveryRequestStream` checks each pad once against the inflated map with a 4 m tracking margin. It returns an offline rejection table with the first reason for each invalid order. An ambiguous site catalogue or malformed table raises an input error. The first valid arrival keeps its ID if a later order repeats it. Aircraft payload limits, route feasibility and reserves remain dispatch decisions.

The simulator owns the clock and the complete workload. Each call to `release(t)` returns only arrivals since the previous call, including ties at `t` in request ID order. The returned rows include `Pickup_m` and `Destination_m` for the mission planner. Dispatch receives those rows and retains pending work between calls. Time cannot run backwards.

`verifyDeliveryRequests` replays each workload twice at 120 s intervals. It checks the arrivals at every tick against the original rows before ranking each batch by arrival or deadline. The rankings differed and the inputs matched. Separate tests check that changing a future payload cannot affect earlier releases and that generation leaves MATLAB's global random stream unchanged. All six pickup and destination combinations completed separate 2 kg round trips with the default reserve.

```matlab
assertSuccess(runtests("tests"))
[example,fig] = verifyDeliveryRequests();  % omit fig to run without graphics
writetable(example.Fixed,"Results/Budapest_Requests_Fixed.csv")
writetable(example.Seeded,"Results/Budapest_Requests_Seed42.csv")
writetable(example.Sites,"Results/Budapest_Request_Sites.csv")
exportgraphics(fig,"Results/figures/Budapest_Delivery_Requests.png",Resolution=130)
```

## Dispatch and diversion reserves

`dispatchDelivery` starts with a full battery unless you set `Initial_Wh`. The default reserve is 20% of capacity, an adjustable simulation assumption. Set `Reserve_Wh` to specify another amount. A parcel over the payload limit is rejected. An assignment that needs more charge is deferred. Both outcomes leave the aircraft on the ground.

At each decision, `plan.Checks.Margin_Wh` is available charge minus the remaining demand and reserve. Zero passes, allowing for floating point rounding. Dispatch includes both service stops, any `Hold_s` after pickup and the complete return. The exact starting threshold in this fixture is about 54.950778 Wh. The boundary test uses the unrounded estimate and repeats the check with 0.01 Wh less.

When `DetourEN_m` is supplied, the original loaded leg becomes unavailable above pickup. At that stop the controller checks the replacement route with the energy already spent subtracted. An optional `Measured_Wh` at the first detour stop can reduce the estimated charge. The adjustment appears in `plan.Trace.Correction_Wh` from that time onward. A higher reading cannot add charge. The flight before the decision stays unchanged.

If the delivery cannot continue, the controller tries the authorized ENU pads in `Sites` in order, by default pickup then depot. It uses the same corridor check as the outage experiment. It checks a direct flight at cruise height and vertical landing with the parcel aboard, including the turn from the incoming direction. Only a mapped route with enough energy qualifies. An abort ends at rest on a virtual pad. If no pad qualifies, the log ends at the decision with an unresolved outcome. This single-aircraft experiment has no continuous battery telemetry, moving traffic or emergency landing model.

All 99 MATLAB tests passed. The nine targeted scenarios produced three completed deliveries, two controlled aborts, one deferral, one rejection and two unresolved flights. Only the injected 23 Wh reading fell below the 24 Wh reserve. A negative margin on a declined route does not count as a flown violation. The 30 separate outage replays in `verifyRecovery` also passed their assertions.

```matlab
assertSuccess(runtests("tests"))
verifyRecovery();
[summary,fig] = verifyDeliveryReserves();  % omit fig for a headless run
writetable(summary,"Results/Budapest_Delivery_Reserves.csv")
exportgraphics(fig,"Results/figures/Budapest_Delivery_Reserves.png",Resolution=130)
```

## Delivery energy model

Every value in `deliveryBattery.m` is an illustrative simulation assumption. The model starts with 120 Wh of usable energy and accepts parcels from 0 to 2 kg inclusive. The power values below represent the empty aircraft's electrical draw. Add 70 W per kg from the end of pickup service through the end of drop-off service. The motion profile stays fixed as mass changes.

| Phase | Assumed power (W) | Interval |
|---|---:|---|
| Takeoff | 800 | Initial upward acceleration from the depot |
| Climb | 700 | Remaining ascent from the depot and later ascents |
| Cruise | 460 | Horizontal motion including speed changes |
| Turn | 530 | Stationary changes of direction between legs |
| Hover | 500 | Pickup service, extra holds and drop-off service |
| Descent | 340 | Approaches to pickup and delivery |
| Landing | 420 | Final descent to the depot |

`estimateDeliveryEnergy(trip.Motion,pack)` integrates each interval as `(phase watts + payload kg * watts per kg) * seconds / 3600`. The final row has no duration. A constant 600 W for 60 s therefore costs 10 Wh. The automated test splits that minute at 12 s and starts with 8 Wh. It checks for 2 Wh used at the split, 0 Wh remaining at the end and a 2 Wh shortfall. `Used_Wh` includes the full demand even if the battery runs out. The mission continues for planning purposes. A completed trajectory alone does not establish battery feasibility.

The four Budapest flights use the same pads and 4 m tracking margin. The empty flight keeps both service stops. Loading 1.5 kg adds 105 W for 71.01 s, or 2.07 Wh. `Hold_s=30` adds a 605 W hover immediately after pickup. `ViaEN_m=[30 70]` adds a stop at cruise altitude on the loaded leg. The return still passes above pickup. All four runs used 10.60 Wh between the end of drop-off and landing. Each comparison checks the phase totals, the return cost and the remaining energy trace.

Run the following from the repository root to reproduce the tests and published results. Request only the first output of `compareDeliveryEnergy` to skip graphics.

```matlab
assertSuccess(runtests("tests"))
verifyDeliveryMission()
[summary,fig] = compareDeliveryEnergy();
writetable(summary,"Results/Budapest_Delivery_Energy.csv")
exportgraphics(fig,"Results/figures/Budapest_Delivery_Energy.png",Resolution=130)
```

## Budapest pickup, delivery and return

`verifyDeliveryMission` runs the same trip twice without graphics and compares both event logs and motion tables. The 639.53 m trip took 206.72 simulated seconds. Pickup finished at 60.46 s after 10 s of service. The parcel stayed on board for the full 15 s handoff and counted as delivered at 131.47 s. The drone then returned to the depot and stopped at the starting position.

The fixture uses East, North and Up in metres. The three virtual pads sit 12 m above the reference terrain height and cruise is 40 m above that reference. Supply absolute map Up coordinates for all four heights. Landing means reaching the depot pad at zero speed. The model does not simulate ground contact.

The default speed limits are 8 m/s horizontally and 2 m/s vertically. The drone accelerates at 2 m/s² and turns at stops at 60 degrees/s. Each row of `trip.Motion` gives the initial state, acceleration and payload for the interval up to the next row. `InterruptAt_s` ends the log after any events at that time, without simulating emergency braking. Checks 0.01 s before and after drop-off confirmed that only the second interruption counted as delivered. Neither counted as a completed round trip.

To reproduce the published log and plot, run the following from the repository root.

```matlab
[trip,sv] = verifyDeliveryMission();
writetable(trip.Events,"Results/Budapest_Delivery_Events.csv")
fig = showDeliveryMission(trip,sv);
exportgraphics(fig,"Results/figures/Budapest_Delivery_Mission.png",Resolution=130)
```

The first full test run took 697 ms to plan a braking response in `testBrakeAndResume`, exceeding its 500 ms deadline. A fresh MATLAB session passed the full suite and `verifyAlertResponse` with the same deadline.

## Budapest replanning benchmark v1

`[summary,fig] = benchmarkReplanning()` regenerates only the
`Budapest_Benchmark_v1_*` outputs. The three trial CSVs each contain four
rows per flight. The summary has one row per set and policy. All sets use
flight and wind seeds 10001–10100. Obstacle and measurement seeds are
20001–20100 (primary), 30001–30100 (validation) and 40001–40100 (fresh).
The fresh set changes obstacle and sensor draws on the same routes. The
benchmark checks the original two monitor runs against their saved seeds,
actions, outcomes, finish times and both continuous minima.

| Set | Policy | Delivered | Aborted | Unresolved | Below 10 m | Common deliveries | Mean finish change | Slowest decision |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Primary | Monitor | 82 | 0 | 18 | 0 | 82 | — | — |
| Primary | Response | 81 | 0 | 19 | 0 | 81 | +0.15 s | 70.57 ms |
| Primary | Recovery | 81 | 0 | 19 | 0 | 81 | +0.15 s | 25.09 ms |
| Primary | Outage | 77 | 4 | 19 | 0 | 77 | +4.62 s | 14.83 ms |
| Validation | Monitor | 86 | 0 | 13 | 1 | 86 | — | — |
| Validation | Response | 84 | 0 | 16 | 0 | 83 | +0.20 s | 31.55 ms |
| Validation | Recovery | 84 | 0 | 16 | 0 | 83 | +0.20 s | 24.68 ms |
| Validation | Outage | 80 | 7 | 13 | 0 | 80 | +4.56 s | 6.18 ms |
| Fresh | Monitor | 82 | 0 | 18 | 0 | 82 | — | — |
| Fresh | Response | 82 | 0 | 18 | 0 | 82 | +0.19 s | 27.54 ms |
| Fresh | Recovery | 82 | 0 | 18 | 0 | 82 | +0.19 s | 26.23 ms |
| Fresh | Outage | 79 | 3 | 18 | 0 | 79 | +4.70 s | 6.79 ms |

Monitor keeps the approved plan. Response reacts once to a warning.
Recovery can also hold, resume or abort. Outage runs recovery with
`Outage=[0 5]` after commitment. Its comparison with Monitor includes
both the outage and the policy change. If dispatch failed, all policies
keep that failure. Abort means a controlled hover at a fallback site.
Unresolved paths have no scored finish time, clearance or map result.
The earlier studies retain diagnostic distances for these cases.

Finish changes pair the last arrival of the fleet by trial, flight seed and
obstacle seed, using only deliveries successful under both policies.
Validation 43 went from a 9.63 m violation to a 12.32 m pass, so its
2.30 s increase appears in the plot of accepted maneuvers and is excluded
from the 83 paired deliveries. The 14 other accepted maneuvers also
improved clearance. Primary 32 and validation 52, 63 and 73 became
unresolved because the stop check failed with 0.96–1.79 s of predicted
warning. In the outage run, validation 43 aborted and primary 11 had no
feasible fallback.

On scored paths, the 1 ms check computes obstacle and inter-UAV distances
directly from sampled positions, reusing identical motion profiles within
a trial. The maximum difference from the continuous minima was below
0.0004 m, and every 10 m classification agreed. Map checks sample the
flown paths at 0.01 s. No scored path produced a map violation.

`Reaction_s` is simulated time from trigger to command or the start of
a hold after completing a turn. The median for interventions was 0.50 s
in every set. The longest outage reaction was 2.02 s. `Planning_s` is
local wall time for the slowest in-flight decision per trial. A blocked
alert and its stop check share one budget. Hold reviews have separate
budgets. The slowest decision was the primary trial 16 response at
70.57 ms against 500 ms. No computation deadline expired. These timings
exclude initial scheduling, sensor delivery, monitor playback and scoring.
They depend on machine load. Late first reports are a separate failure
mode and are included in unresolved counts for every policy.

## Recovery after a lost report stream or blocked crossing

Run the selected Budapest cases and inspect the state transitions with

```matlab
cases = verifyRecovery();
writetable(cases,"Results/Budapest_Recovery_Cases.csv")
[row,log] = replayObstacleTrial(1,Recover=true,Outage=[3 Inf],MaxAge=1.5,MaxWait=4);
disp(log.Recovery.History)
```

`Recover=true` includes the first-alert response. The original sensor log,
monitor and baseline columns stay intact for comparison. The recovery
policy uses `log.Recovery.Reports`. Setting `Respond=true` alongside it
also evaluates the earlier response policy on uninterrupted reports.

- `Outage=[start end]` drops receipts from start inclusive to end exclusive,
  measured in seconds after the final decision. The default is no outage.
  Receipts already available at commitment remain intact.
- The timer uses sample age. A newer measurement arriving exactly when the
  previous one expires gets priority. Expired and out-of-order measurements
  cannot refresh the timer. The history records the latest usable sample
  and its receipt time at each transition.
- After a timeout or a blocked maneuver, the simulated command takes
  0.5 s. The drone brakes or completes a turn already in progress. It
  checks the map, the tracking corridor and continuous separation before
  holding. It checks again every 0.5 s for up to `MaxWait` seconds.
- Only fresh measurements can authorize resuming the delivery. If no
  release is possible, the planner checks `Sites` in order. Supply one
  East, North, Up position per row in metres. The defaults are the last
  two interior waypoints, most recent first. A reachable site ends in a
  hover. There is no touchdown simulation.
- When reports are stale, the planner extrapolates the last known movement
  for holding and abort checks. The forecast adds twice the combined
  position and velocity uncertainty at predicted closest approach to
  the 14 m clearance target. This heuristic cannot bound unseen turns.
  The wind replay checks the actual track, map samples and peer separation.
  A violation, a second loss after release or an unavailable fallback
  leaves the case unresolved. Unflown outcomes have no measured minimum.

For primary trial 1, signal loss three seconds after commitment triggered
recovery at 70.35 s. The aircraft returned to the previous waypoint with
26.82 m of obstacle clearance. The same flight with a five-second outage
from commitment finished delivery 3.50 s later than the uninterrupted run.
Primary trial 32 had an unsafe stop with uninterrupted reports. The earlier
stop during the temporary outage allowed a fresh release on that replay.
Trials 5 and 43 had no approved dispatch and never enter recovery.

## Braking and diversion after the last stop

Use the following commands to reproduce the response comparison and figure.

```matlab
[primary,validation] = verifyAlertResponse(true);
writetable(primary,"Results/Budapest_Response_Trials.csv")
writetable(validation,"Results/Budapest_Response_Validation.csv")
[row,log] = replayObstacleTrial(43,SeedBase=30000,Respond=true);
fig = showAlertResponse(row,log);
exportgraphics(fig,"Results/figures/Budapest_Alert_Response.png",Resolution=130)
```

`respondToAlert` uses the first warning on an approved flight, with up to
four measurements delivered by that instant. The aircraft continues on its
original reference for one reporting interval (0.5 s). If the predicted
closest approach comes before or at the command time, or MATLAB takes too
long, the maneuver is rejected. Planning took 12–58 ms across 15 warnings
in the saved runs. These are local timings for the response calculation,
excluding sensing, monitoring, wind replay and plotting.

At the command time, UAV 1 brakes at 2 m/s² along its current velocity.
The stop distance is speed squared divided by twice the braking rate.
The aircraft turns only at rest, at up to 60 degrees/s. It may resume
directly after a 0–12 s wait or fly via a waypoint 12 or 20 m to either
side. The planner selects the earliest feasible arrival. The original
flight and its elapsed motion remain available in `log.Flight`.

The map check covers the braking segment and new legs with 4 m of tracking
allowance. Starting at the warning, the continuous forecast requires 14 m
from the obstacle and 18 m from peers. Actual scoring replays both wind
and tracking errors from the start with the original seeds and checks
10 m separation continuously. Only the reference trajectory is available
to the planner. The true obstacle and drift are used for scoring.

The 200 replays include 31 unresolved dispatches, 154 unchanged clear
flights, 10 straight restarts, one diversion and four rejected responses.
Primary trial 32 and validation trials 52, 63 and 73 had only 0.96–1.79 s
to predicted closest approach. No tested maneuver met the forecast
margin. The original clearances in those rows are diagnostic and all four
count as failures. No second intervention is attempted.

`verifyAlertResponse` checks representative cases by default. The full
run also verifies the unchanged baseline, the motion up to and including
the command, unchanged peer profiles and all accepted clearance minima
against 1 ms samples within 0.005 m. Unit tests cover a blocked bypass,
an alert during final braking, a turn in progress and an expired deadline.

## Delayed detection and changing obstacle motion

### Headless regression cases

`replayObstacleTrial` keeps the map checks and wind model but skips the
route search, graphics and unrelated trials. The saved ENU routes came
from `tracking.Routes` in the full planner. The reference fleet departs
at [6, 0, 3] s with an 8 m/s speed cap, 2 m/s² ramps and 60 degrees/s
turns. The tracking CSV supplies each flight's perturbed launch times,
speeds, wind seed and reference durations. The replay recomputes
separation from obstacle entry through fleet completion.

Run `verifyObstacleReplay` for the clear, late and exhausted cases (primary
1, 5 and 43) and the validation miss (43). Run `verifyObstacleReplay(true)`
for both complete sets. The decision log indexes into the full sensor
table so the delivered window can be checked at each decision. A late
case has an empty decision log and a recorded deadline.

To regenerate the route input after an intentional baseline change, run

```matlab
Multi_UAV_Planner
p = tracking.Routes;
uav = repelem((1:3)',cellfun(@(x) size(x,1),p));
points = array2table([uav vertcat(p{:})],VariableNames=["Vehicle","East_m","North_m","Up_m"]);
writetable(points,"Results/Budapest_Tracking_Routes.csv")
```

### In-flight observations

The replay calls `monitorFinalLeg` after scoring the original flight.
Use `Monitor=false` to skip this step. The monitor receives the nominal
trajectory, report stream, decision time and clearance settings. It
has no access to the realized obstacle path or future tracking errors.
At each receipt after the last decision and through UAV 1's arrival,
it projects up to four observations to the receipt time and checks the
remaining trajectory, including both legs of a detour.

The monitor warns below 14 m and distinguishes a predicted breach below
10 m from entry into the tracking margin. `Lead_s` measures time to the
predicted minimum. `BrakeSlack_s` subtracts the time to brake at 2 m/s²
from the current reference speed. A positive value alone cannot establish
that a stop clears the obstacle. A test with a report arriving at closest
approach gives zero lead and negative braking slack.

| Observations in the frozen runs | Primary | Validation |
|---|---:|---:|
| Warning before actual minimum on a sub-10 m replay | 15/15 | 13/13 |
| Warning on a passing flight | 6/82 | 8/86 |

These are counts of flights. Only validation trial 43 had a sub-10 m
minimum on an accepted plan. The other 27 close encounters use diagnostic
fallback routes. The counts measure warning timing relative to closest
approach, which may be later than the initial 10 m crossing.

### Full experiment

`uncertainObstacleExperiment` reuses all 100 flight, wind and tracking
seeds (10001 through 10100). Obstacle seeds are 20001 through 20100
for the main run and 30001 through 30100 for validation. Only the obstacle
and sensor draws change between sets. To reproduce both from the project root, run

```matlab
Multi_UAV_Planner
writetable(uncertain.Trials,"Results/Budapest_Uncertain_Trials.csv")
exportgraphics(uncertaintyFigure,"Results/figures/Budapest_Uncertain_Obstacle.png",Resolution=130)
validation = uncertainObstacleExperiment(tracking,dynamic,sv.StateSpace,sv.ValidationDistance,SeedBase=30000);
writetable(validation.Trials,"Results/Budapest_Uncertain_Validation.csv")
```

`simulateObstacleReports` starts the obstacle on the original crossing.
It changes course once in each of four time windows, 3–6, 9–12, 15–18
and 21–24 s after entry. Each new heading is within 40 degrees of the
original heading and speed is between 1.25 and 2.75 m/s. These draws are
uniform. Every segment must clear the merged map. After 30 s the obstacle
stays at its final position through fleet completion.

The first sample comes 0–9 s after entry, drawn uniformly. Reports arrive
at 2 Hz with 0.5 s latency. Independent Gaussian errors on each axis have
standard deviations of 1 m and 0.3 m/s. The single-report planner treats
the first measurement as current when received and extrapolates it at
constant velocity. The controls supply an immediate accurate start
(`Turns`) or the accurate first sample with both delays (`Delayed`).
`Single` and `Updated` share the same noisy log.

`guardFinalLeg` projects up to four delivered measurements to decision
time and averages them. It checks a bypass one second before UAV 1 reaches
its final stop, then checks release one second before departure and every
second during a hold of up to 12 s. It can still turn onto a bypass after
the wait. The nominal obstacle clearance target is 10 m plus the 4 m
tracking margin and a sensor allowance of `2*hypot(1,0.3*horizon)` metres.
It also tests headings 30 degrees either side of the estimate against
14 m. These checks are heuristics. The one-second lead is simulated.

| Outcome with updates | First 100 | Validation 100 |
|---|---:|---:|
| Passed | 82 | 86 |
| No report by the release decision deadline | 15 | 12 |
| No acceptable response after 12 s | 3 | 1 |
| Accepted response below 10 m on replay | 0 | 1 |

For trials that passed with both policies, the median of
`UpdatedFinish_s - SingleFinish_s` was 3.89 s (37 matched trials) and
2.47 s (45 validation trials). This excludes unresolved flights and
avoids comparing different groups of successful deliveries.

Scoring starts at physical entry, including time before detection.
The continuous separation check splits at each obstacle turn, flight
phase and tracking update. Map checks sample the flown paths every 0.01 s.
An independent 1 ms check agreed on all 200 primary single-report and
updated clearance classifications, with errors below 0.0004 m.
Unresolved rows always fail. Their distances and finish times describe
diagnostic replays of the original flight or the last hold candidate.

The closest accepted response in the first set cleared 10.12 m.
Validation trial 43 reached 9.63 m at 78.34 s after a course change at
71.79 s, shortly after the release decision at 71.09 s. Future reports
cannot change the plan once the drone commits. Neither set tests sensor
dropouts after detection or hardware processing deadlines.

## Moving obstacle experiment

`dynamicObstacleExperiment` constructs a 60 m track perpendicular in plan
to the final leg of UAV 1. The track passes through its 3D midpoint at
71.16 s and runs from 56.16 to 86.16 s. The merged map validator checks
the track once. The same track is used for every timing and wind trial.
The simulation supplies its initial state directly at the alert time.

`replanMovingObstacle` uses the reported obstacle state, departure times,
speed caps and remaining reference paths. Future gusts and measurement
errors are excluded from the decision. A predicted pass closer than
14 m triggers a search at the last planned stop before the encounter
with at least one second of lead time. The incoming leg is preserved.

- Try whole-second holds up to 12 s, extending the normal turn at rest.
- Try one extra waypoint 12 or 20 m to either side of the leg midpoint.
  Keep the 4 m tracking corridor, braking and turn limits on both new legs.
- Choose the earliest arrival of the affected UAV. Check the moving
  obstacle across the active interval and require 18 m of predicted
  separation from peers after the maneuver begins, allowing 4 m of
  drift per vehicle. The actual replay threshold is 10 m between centers.
- Return an unresolved result when no candidate passes. A decision
  taking longer than the time available is also excluded from successes.

The saved run measured a median 17 ms and a maximum 24 ms of MATLAB
decision time. The shortest interval between detection and the planned
stop was 5.80 s. These measurements exclude sensing, communication,
playback and the subsequent wind replay. They vary by machine and load.
The experiment is a simulation with one report and one decision per
trial. It does not establish a hardware timing guarantee.

The disturbance replay uses the tracking comparison's reference durations
and seeds. `movingSeparation` checks the interval from detection to the
earlier of track expiry and fleet completion, including hover periods.
An independent 1 ms sampling check agreed with all 200 before/after
threshold decisions within 0.000025 m of the continuous minima. No
replanned map samples were invalid. The CSV's `RevisedMin_m` and
`RevisedFinish_s` refer to the prior tracking-aware route. `Before_m`
and `After_m` measure obstacle clearance, and `FleetMin_m` measures
separation among delivery UAVs after replanning.

```matlab
Multi_UAV_Planner
writetable(dynamic.Trials,"Results/Budapest_Dynamic_Trials.csv")
exportgraphics(dynamicFigure,"Results/figures/Budapest_Dynamic_Obstacle.png",Resolution=130)
```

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
