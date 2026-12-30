# Urban UAV Logistics Simulation

I started this project with the [MathWorks multi-UAV path planning challenge](https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Multi-UAV%20Path%20Planning%20for%20Urban%20Air%20Mobility). I wanted to see how a drone could find its way through Budapest. Adding a second drone raised a different question. If two deliveries need the same airspace, how much difference can a later departure make?

The same planner now runs in **Budapest and Pécs**. You can [compare the two cities](#does-the-same-fleet-work-in-pécs), [try different fleet sizes and hub locations](#how-many-drones-and-chargers-do-the-five-hubs-need), [run a full day with 100 drones](#how-many-orders-can-the-fleet-deliver-in-a-day) or [follow a fleet through a disruption](#how-does-one-diversion-affect-the-rest-of-the-fleet). The [project roadmap](https://github.com/AppliedSystems-Lab/Multi-UAV-Path-Planning/issues/27) links the experiments.

![Budapest buildings and terrain in the MATLAB UAV scenario](Results/figures/Budapest_urban_scenario.png)

The buildings come from OpenStreetMap. The grey surface is the terrain. Together they give the simulated LiDAR something to measure as the drone flies over the city.

## Does the same fleet work in Pécs?

I took the five hubs, 25 drones and 10 charging ports from the Budapest experiment and gave them the same 2,000 orders a day in Pécs. Over 100 matched days, the fleet delivered **2.91 fewer orders per day in Pécs**. Adding five more drones and five ports gained only 0.62 deliveries a day there and 0.52 in Budapest.

![MATLAB survey maps showing the two route networks, with unserved orders and launch waits for three fleet sizes](Results/figures/City_transfer.png)

The maps show one layer at cruising height. Light areas were free, dark areas were occupied and grey areas remained unknown. The planner checked the full flight through the 3D map, including the climb and descent. All 15 routes in each city passed the 4 m clearance check.

| 25 drones and 10 ports | Budapest | Pécs |
|---|---:|---:|
| Cruise layer mapped | 89.18% | 89.90% |
| Mean round trip across 15 routes | 282.7 m | 292.7 m |
| Delivered by midnight per day | 1,978.58 | 1,975.67 |
| Share of orders delivered | 98.93% | 98.78% |
| On time per day | 1,953.55 | 1,949.22 |
| Energy per day | 33.62 kWh | 33.91 kWh |

Each survey covers just 600 × 300 m. I placed the virtual hubs and pads where the mapped routes cleared obstacles. That changed the travel distances and where flights crossed. Fewer buildings in the Pécs extract had height information, so the simulated skyline is less certain there. These results describe the two layouts under synthetic demand. A citywide forecast would need actual order locations and better building measurements.

From the project root, run the following in MATLAB. The first run builds both surveys and can take several minutes.

```matlab
[summary,daily,coverage,sites] = compareCities();
```

Use `compareCities(1)` for a single day per design without replacing the published files. See the [fleet comparison](Results/City_transfer.csv), [daily results](Results/City_transfer_days.csv), [survey coverage](Results/City_surveys.csv), [site coordinates](Results/City_sites.csv) and [input checks](DEVELOPMENT_STATUS.md#budapest-and-pécs).

## How many drones and chargers do the five hubs need?

For these 2,000 daily orders, I would keep the original five hubs and start with **25 drones and 10 charging ports**. That gives each hub five drones and two ports. On 100 fresh days, this fleet delivered just **0.52 fewer parcels per day** than the 100-drone fleet. Estimated operating cost per completed delivery fell from €0.99 to €0.67, a 32% saving under the pricing assumptions below.

I tested 26 designs on the same 100 days of demand. I moved the hubs, changed the fleet size and changed the number of chargers separately before trying combinations. Eight designs went through a second round with 100 new days of orders. I repeated those days with hub 3 unable to launch or charge aircraft from 17:00 to 19:00. That made 4,200 simulated days across the comparison.

![Three Budapest hub layouts, fleet size and charger comparisons, and how the preferred design changes with the cost of missed deliveries](Results/figures/Budapest_Infrastructure.png)

The table shows daily averages for the original hub locations on the fresh workloads. Urgent response runs from order arrival to completed handoff. The queue column adds up the time aircraft waited for a charger.

| Drones / ports | Delivered | Unserved | Coverage | Urgent response | Charger queue | Energy | Cost per delivery |
|---|---:|---:|---:|---:|---:|---:|---:|
| 20 / 10 | 1,974.16 | 25.84 | 98.71% | 102.6 s | 20.1 min | 33.54 kWh | €0.654 |
| **25 / 10** | **1,978.58** | **21.42** | **98.93%** | **102.3 s** | **41.7 min** | **33.62 kWh** | **€0.673** |
| 30 / 15 | 1,979.10 | 20.90 | 98.96% | 102.1 s | 0 min | 33.63 kWh | €0.701 |
| 100 / 20 | 1,979.10 | 20.90 | 98.96% | 102.1 s | 0 min | 33.63 kWh | €0.991 |

With 20 ports and the original locations, deliveries stopped increasing at 30 aircraft. Moving the hubs to the Central or Offset locations saved about 1.1 kWh per day but left roughly nine or thirteen more orders unserved. With 100 aircraft, adding ports beyond ten reduced charging queues without increasing deliveries.

**What changes the choice?** I allowed €100 per hub, €8 per drone and €3 per port each day, plus €0.30 per launch and €0.25 per kWh. These are illustrative costs. To rank service alongside spending, I added €10 per unserved order and €2.50 per late delivery. The table excludes those penalties.

On fresh days, 20 drones and 10 ports cost less after penalties if an unserved order is valued between about €0.98 and €7.70 and a late delivery costs one quarter as much. Above €7.70, the 25-drone fleet leads until about €98.94, when 30 drones and 15 ports take over.

**During the outage**, the 25-drone fleet averaged 1,915.05 deliveries. The 100-drone fleet managed 1,915.56. Orders stayed at their assigned hubs, so extra aircraft elsewhere could do little for the affected customers. The choice between 20 and 25 drones was close. At the €10 penalty, 25 drones saved an estimated €5 per day including penalties, with a 95% confidence interval ranging from a €1.46 loss to an €11.47 saving.

```matlab
[summary,bands,daily] = compareBudapestInfrastructure();
```

See the [comparison by design](Results/Budapest_Infrastructure.csv), [daily results](Results/Budapest_Infrastructure_Days.csv), [price thresholds](Results/Budapest_Infrastructure_Sensitivity.csv) and [method and limits](DEVELOPMENT_STATUS.md#infrastructure-comparison).

## How many orders can the fleet deliver in a day?

I ran **100 independent 24-hour days** with 100 drones, five pickup hubs and 20 charging ports. Each day brought 2,000 orders, including 100 urgent ones. The fleet delivered **197,857 of 200,000 orders by midnight**. It met 97.68% of all deadlines and 91.76% of urgent deadlines.

The busiest moment had just **12 simultaneous bookings**. Every drone took a turn, but none had to queue for a charger in the full-day runs. The dispatcher turned down over 1.3 million proposed departures because another booking was too close. It could try the same order again ten seconds later. That makes a smaller fleet worth testing before adding more aircraft or chargers.

![MATLAB results showing the two Budapest survey tiles, hourly orders, variation across 100 days and the closest pair of drones](Results/figures/Budapest_Day.png)

| Daily measure | Mean | Approximate 95% confidence interval for the mean |
|---|---:|---:|
| Delivered by midnight | 1,978.57 | 1,977.16–1,979.98 |
| Delivered on time | 1,953.56 | 1,951.24–1,955.88 |
| Deliveries per hour | 82.44 | 82.38–82.50 |
| Wait to start a booked trip | 66.88 s | 66.19–67.57 s |
| Flight energy | 33.62 kWh | 33.60–33.65 kWh |

Of the **2,143 orders still undelivered at midnight**, 2,108 expired before launch, 28 were on active trips and seven were still waiting. All 100 days finished. No booked flight aborted, breached its battery reserve, failed the map check or crossed the 10 m separation minimum.

I replayed each day's closest pair with the detailed MATLAB mission planner. In the [example day](Results/Budapest_Day_Orders.csv), UAV 58 was 18 m above hub 3 when UAV 59 started its pickup at 07:16. That was the closest approach of the day, right on the planner's 18 m margin.

This is a workload test on a **600 m by 300 m** surveyed area. It uses 15 fixed round trips between five hubs and eight delivery pads. Parked aircraft stay in hub storage outside the flight model. Wind, tracking errors and outages are covered in the separate experiments below. These figures describe simulated demand and nominal flight paths.

### Reproduce the full-day study

From the repository root in MATLAB, run the following command.

```matlab
[days,intervals,example] = benchmarkBudapestDay();
```

It starts with a one-hour pilot, checks the mapped routes, then runs seeds 24001 through 24100. Run the same command after an interruption to resume. Use `benchmarkBudapestDay(24001:24003)` for a short run that leaves the published results untouched.

Explore the [scenario and machine details](Results/Budapest_Day.json), [daily results](Results/Budapest_Days.csv), [uncertainty intervals](Results/Budapest_Day_Intervals.csv), [closest encounter](Results/Budapest_Day_Encounter.csv) and [benchmark method](DEVELOPMENT_STATUS.md#full-day-budapest-benchmark).

## How does one diversion affect the rest of the fleet?

In the first wind run, UAV 3 picked up a parcel and then turned back. UAV 2 took the next order from UAV 1 and delivered it 11 seconds earlier. The following order went the other way, from UAV 2 to UAV 1, and arrived **47 seconds later**. The fleet still delivered ten parcels that shift. Looking only at the total would have hidden the missed delivery and the delay.

I ran three workloads with three aircraft and one shared charger. Each workload had 12 generated orders plus the same urgent delivery at minute 18. I replayed it under six conditions, keeping the orders and deadlines fixed. The dispatcher could only react to reports it had received or noticed were missing.

![Delivery outcomes, queue recovery and two detailed separation replays in Budapest](Results/figures/Budapest_Fleet_Recovery.png)

| Condition | Delivered out of 39 | On time | Lost | Delayed | Diverted home | Stale decisions | Longest queue recovery |
|---|---:|---:|---:|---:|---:|---:|---:|
| Clear | 32 | 22 | 0 | 0 | 0 | 0 | 0 s |
| Moving wind region | 32 | 21 | 1 | 3 | 1 | 0 | 98 s |
| Degraded positioning | 31 | 20 | 4 | 11 | 0 | 0 | 434 s |
| Missing obstacle reports | 30 | 21 | 6 | 11 | 1 | 2 | 418 s |
| Communication outage | 31 | 19 | 5 | 7 | 0 | 2 | 460 s |
| All four | 27 | 16 | 8 | 11 | 1 | 3 | 460 s |

**Lost** counts orders delivered in the clear run that went unserved in the matching disrupted run. In the combined case, eight were lost and three previously unserved orders got through. All three added urgent parcels arrived late. Queue recovery measures how long the last held order waited after the disruption ended before it launched or left the queue. An expired order can shorten that time.

No aircraft fell below the simulated battery reserve or the 10 m separation minimum in these 18 runs. The closest airborne pair during a disruption came within **20.21 m** in the communication outage. The smallest gap over a full shift was **18.31 m**, after the wind had passed. Both replays use seed 48. Position error reached **8.21 m** in one combined run, more than twice the planner's 4 m allowance. The experiment checks aircraft separation and leaves obstacle clearance under that drift unresolved.

```matlab
[runs,orders,replay] = verifyFleetRecovery([42 48 49],SaveResults=true);
orders(orders.Seed==42 & orders.Scenario=="Wind",:)
replay(1).Trace
```

See the [shift results](Results/Budapest_Fleet_Recovery.csv), [order comparisons](Results/Budapest_Recovery_Orders.csv), [warning decisions](Results/Budapest_Recovery_Decisions.csv), [encounter traces](Results/Budapest_Closest_Encounter.csv) and [scenario definitions](DEVELOPMENT_STATUS.md#fleet-recovery-under-disruption).

## Can the drone stop in a crosswind?

The planner gives each drone 4 m of room to drift. I tested that allowance in Simulink by sending a drone up 12 m, turning east and asking it to brake from 8 m/s before diverting north. A four-second gust pushed it north just as it needed to stop.

With the full force available, the drone stayed within **2.71 m** of its planned position. When I limited the force to 8.1 N per axis, the drone travelled only 1.26 m farther east than planned while braking, but it drifted **16.80 m** off course. It was still 7.84 m from the planned stop when the next leg began.

![Simulink replay showing the diversion, tracking error, braking speed and estimated energy in the same crosswind](Results/figures/Flight_replay.png)

Each pair below shows the MATLAB prediction followed by the closed-loop replay. Both use the same route, wind and payload. The last three flights carry 1.5 kg.

| Flight | Peak error (m) | Eastward braking distance (m) | Alert to braking (s) | Estimated energy (Wh) |
|---|---:|---:|---:|---:|
| Empty, calm | 0 → 0.30 | 16 → 16.02 | 0.5 → 0.7 | 6.979 → 6.994 |
| Loaded, calm | 0 → 0.30 | 16 → 16.02 | 0.5 → 0.7 | 8.423 → 8.445 |
| Loaded, gust | 2.50 → 2.71 | 16 → 16.02 | 0.5 → 0.7 | 8.423 → 8.446 |
| Same gust, limited force | 2.50 → 16.80 | 16 → 17.26 | 0.5 → 0.7 | 8.423 → 8.524 |

The planner needs to check whether the loaded drone can hold its course in the expected wind before relying on that 4 m allowance. The replay adds an estimate of the work spent correcting motion to the existing power model. The extra 0.101 Wh in the hardest case is a simulation result. Real battery data is still needed to set reserves.

```matlab
[results,traces] = verifyFlightReplay(SaveResults=true);  % Simulink, regenerate the figure and CSV
results = verifyFlightReplay(UseSimulink=false);          % MATLAB only
open_system(buildFlightReplayModel())                     % Inspect the gust case in Simulink
```

See the [four runs](Results/Flight_replay.csv) and [model settings and measurement definitions](DEVELOPMENT_STATUS.md#closed-loop-flight-replay). The script builds the diagram in memory. It runs without a Budapest map or Unreal scene.

## How much faster is event mode?

With 50 drones available, MATLAB spent much of the shift checking routes that it had already checked for another parcel. Event mode reuses those routes within a shift and recalculates the energy needed for each load. It still checks every moving aircraft and any parked drone close enough to matter.

![MATLAB comparison of detailed and event mode runtimes and the time spent planning, checking separation and logging](Results/figures/Budapest_Fleet_Performance.png)

| Available | Flew | Detailed | Events | Speedup | Peak memory through event run |
|---:|---:|---:|---:|---:|---:|
| 10 | 6 | 8.77 s | 5.31 s | 1.65× | 1,763 MiB |
| 25 | 8 | 16.27 s | 10.03 s | 1.62× | 1,763 MiB |
| 50 | 9 | 29.68 s | 20.31 s | 1.46× | 1,801 MiB |

Both modes finished 11 of the same 12 deliveries by the 30-minute cutoff. They agreed on every dispatch attempt, including all 3,118 separation rejections in the largest fleet. These are single runs on one machine. Peak memory includes MATLAB and the map. Only nine aircraft flew in the largest run, so a busy shift with many simultaneous flights is still an open question.

I also replayed three smaller shifts, including a charger outage. Delivery times, energy use and minimum separation matched exactly across all six comparisons.

```matlab
[s,sv] = budapestDeliveryScenario();
[requests,sites] = budapestDeliveryRequests(s,Seed=42);
homes = [s.Depot_m;-10 -70 s.Depot_m(3);50 -70 s.Depot_m(3)];
args = {s,sv,requests,sites,homes};
fast = runDeliveryShift(args{:},Mode="events");
[audit,replay] = replayFleetEvents(fast,args{:});
disp(replay.Close)
disp(replay.Unresolved)
```

Detailed mode remains the default. See the [accuracy checks](Results/Budapest_Fleet_Accuracy.csv), [benchmark data](Results/Budapest_Fleet_Performance.csv) and [profiling and replay notes](DEVELOPMENT_STATUS.md#event-mode-validation).

## Can a drone fly beyond the original map?

I extended the survey 300 m east and tested a straight flight across the shared edge. The drone can fly **240 m from one tile into the other** with 4 m of clearance around the route. The same check rejected a crossing above the LiDAR coverage and a copy of the route with an obstacle placed on the boundary.

![MATLAB occupancy slices showing the original Budapest delivery route and a 240 m crossing into the adjoining survey tile](Results/figures/Budapest_Districts.png)

The wider survey missed some space along the original delivery route. Keeping the earlier scans filled those gaps while preserving the obstacle buffer. The original delivery still covered 639.53 m in 206.72 seconds and used 30.95 Wh.

| Survey | Footprint | Mapped at cruise level | Fresh build | Cache reload | Peak memory on build |
|---|---:|---:|---:|---:|---:|
| Original | 90,000 m² | 85,083 m² | 125.96 s | 6.03 s | 2,310 MiB |
| Connected | 180,000 m² | 160,518 m² | 205.33 s | 8.25 s | 3,219 MiB |

The figure and table show each survey before combining observations. Mapped area includes both free and occupied cells in one horizontal slice. Grey areas are unknown and stay off limits. Memory includes the MATLAB process. These are two neighboring survey squares within Budapest.

```matlab
[report,fig,route,validator] = verifyDistricts();
```

The returned validator uses both surveys. For a fresh timing and memory comparison, run `./benchmarkDistricts.ps1` from PowerShell in the repository root. See the [measurements](Results/Budapest_Districts.csv) and [map settings and data sources](DEVELOPMENT_STATUS.md#connected-budapest-surveys).

## Should a crossing be reserved for one drone at a time?

Two seconds after UAV 11 took off, the crossing ahead closed until the 19-second mark. The drone waited ten seconds at the last waypoint before the crossing and entered at 19.13 s. On the other side, UAV 32 was waiting to fly west. An urgent northbound flight was ready to leave at 30 s.

![MATLAB replay of crossing occupancy and closest-pair separation during a Budapest closure and urgent flight](Results/figures/Budapest_Corridors.png)

The top three lanes show what happened when the scheduler checked separation and the closure. UAVs 32 and 75 shared the crossing for about a second. The bottom three lanes show the same flights with exclusive reservations. UAV 32 took off two seconds later, giving UAV 75 the crossing to itself.

| Scenario | Last arrival with departure scheduling | Last arrival with reservations |
|---|---:|---:|
| Open crossing | 51.31 s | 51.31 s |
| Temporary closure | 56.31 s | 58.31 s |
| Closure and urgent flight | 57.69 s | 59.69 s |

**Both policies finished all three flights within a minute.** The closest pair stayed 18.74 m apart in all six runs. Exclusive access added two seconds in both closure cases. With reservations, giving UAV 75 priority saved it seven seconds and cost UAV 32 five seconds. This is one controlled crossing with three flights. It leaves open how the trade-off changes under heavier traffic.

```matlab
[summary,crossings,fig] = verifyCorridors();
```

See the [comparison](Results/Budapest_Corridors.csv), [segment entry and exit times](Results/Budapest_Crossings.csv) and [rules for holds and closures](DEVELOPMENT_STATUS.md#shared-flight-corridors).

## Do ten drones deliver more than five?

I ran the same six half-hour shifts with one, three, five and ten drones. Each shift had 12 orders, two pickup sites and three destinations. Every drone started with a full battery and had to make it home with at least 24 Wh. There was no charging during these shifts.

**Five drones took every order.** By the 30-minute cutoff they had delivered 69 of 72 parcels, 66 on time. Three parcels were still on the way. Doubling the fleet to ten cut the average wait for takeoff from 31.8 to 28.4 seconds, but the delivery counts stayed the same.

![MATLAB comparison of delivery outcomes and rejected departures for four fleet sizes in Budapest](Results/figures/Budapest_Fleet_Scaling.png)

| Drones | Delivered | On time | Unscheduled | Rejected launch attempts | Mean runtime per shift |
|---:|---:|---:|---:|---:|---:|
| 1 | 18 | 16 | 54 | 0 | 0.38 s |
| 3 | 54 | 49 | 18 | 170 | 0.73 s |
| 5 | 69 | 66 | 0 | 919 | 1.17 s |
| 10 | 69 | 66 | 0 | 3,167 | 2.56 s |

The dispatcher checks each available drone and can try the same order again. Each time a proposed flight would bring two drones within 18 m, it counts as one rejected attempt. All accepted flights kept that margin. The closest pair came within 18.02 m of each other. These results cover the [six simulated workloads](Results/Budapest_Fleet_Scaling.csv). A busier day could change how many drones earn their place.

```matlab
[runs,fig] = verifyFleetScaling();
```

For your own routes, [`scheduleFleet`](scheduleFleet.m) takes one row per aircraft. Give each drone a permanent number, a route, a launch window, a speed cap and a priority. The [worked example](DEVELOPMENT_STATUS.md#configurable-fleet-scheduling) shows how to revise a flight while another one is crossing its path.

## Which parcel gets the next drone?

In one Budapest shift, a standard parcel was due at 20 minutes 48 seconds. An urgent parcel was due just 12 seconds later. The only charger had been offline for over four minutes. When a drone finally became available, it could take one of the two parcels. The other expired in the queue.

I replayed 100 simulated shifts with the same orders, starting batteries and outage under each rule. **Urgent first** puts urgent parcels ahead of standard ones. **Deadline first** takes the earliest deadline across the queue. Both rules keep flights already underway.

![Outcomes for the added urgent request, all urgent requests and standard orders across 100 matched Budapest shifts](Results/figures/Budapest_Dispatch_Policies.png)

| Across 1,300 orders per policy | Urgent first | Deadline first |
|---|---:|---:|
| Added urgent requests delivered, out of 100 | 61 | 47 |
| Added urgent requests on time | 6 | 4 |
| All urgent orders delivered, out of 346 | 226 | 195 |
| Standard orders delivered, out of 954 | 656 | 688 |
| Total delivered on time | 619 | 611 |
| Unserved orders | 418 | 417 |
| Flight energy per delivery | 27.43 Wh | 27.47 Wh |
| Reserve breaches | 0 | 0 |

The rules changed who got served. Urgent first completed **31 more urgent deliveries** and **32 fewer standard deliveries**. In the 47 shifts where both rules delivered the added urgent parcel, it arrived at exactly the same time. Giving it priority helped it get a flight in 14 more shifts, but it still missed its three-minute deadline in most runs.

To inspect the example above, replay seed 45. Omit the seed to run all 100 pairs.

```matlab
[runs,orders] = compareDispatchPolicies(45);
[summary,pairs,fig] = summarizeDispatchPolicies(runs,orders);
disp(summary)
```

The [experiment notes](DEVELOPMENT_STATUS.md#dispatch-policy-comparison) explain how the timing averages account for unserved orders. The [summary](Results/Budapest_Policy_Summary.csv), [paired differences](Results/Budapest_Policy_Pairs.csv), [shift results](Results/Budapest_Policy_Runs.csv) and [order log](Results/Budapest_Policy_Orders.csv) are available without rerunning MATLAB.

## What happens when three drones share a charger?

I ran the same 12 Budapest orders with one charging port, then two. With one port the drones spent a combined **11.43 minutes** waiting to plug in. The second port cleared the queue and the fleet delivered one more parcel within the 30-minute shift.

![Budapest port occupancy and battery levels for three UAVs during a charging outage](Results/figures/Budapest_Depot_Charging.png)

Each colour follows one drone. In the last run, the only port went offline from 14 minutes 10 seconds to 18 minutes 20 seconds. UAV 2 was partway through charging. Its battery stayed at 107.80 Wh until power returned, and both other drones joined the queue.

| Charging setup | Delivered | On time | Expired | In flight at cutoff | Total charger wait |
|---|---:|---:|---:|---:|---:|
| One port | 8 | 5 | 3 | 1 | 11.43 min |
| Two ports | 9 | 7 | 2 | 1 | 0 min |
| One port with outage | 6 | 4 | 5 | 1 | 20.15 min |

I assumed 30 seconds of turnaround after landing and a full recharge at 600 W before the next flight. Even with two ports, two orders expired while the aircraft were busy. The fleet matched the nine deliveries in the original run without charging and launched the final order with 19 seconds left in the shift.

```matlab
[report,fig] = verifyDepotCharging();
disp(report.Summary)
disp(report.Aircraft)
```

The [comparison](Results/Budapest_Charging_Summary.csv), [depot timeline](Results/Budapest_Charging_Depot.csv), [aircraft totals](Results/Budapest_Charging_Aircraft.csv) and [order log](Results/Budapest_Charging_Orders.csv) use the same synthetic shift. The [charging settings](DEVELOPMENT_STATUS.md#shared-charging-and-turnaround) let you change port compatibility, rates and outages.

## Three drones on a 30-minute shift without charging

The last order came in at 29 minutes and 41 seconds. All three drones were back at their pads by then, but none had enough charge to fly another round trip and keep 24 Wh in reserve. Each drone had already delivered three parcels.

![Budapest shift showing each aircraft's deliveries and returns, three unserved orders and continuous separation](Results/figures/Budapest_Delivery_Shift.png)

Of the **12 requests**, the fleet delivered seven on time and two late. Battery limits left three unserved. That's 58.3% on time across all requests, or 77.8% of the nine deliveries. No orders expired or remained in the queue or in flight at the end.

| Aircraft | Deliveries | Time busy | Charge left |
|---|---:|---:|---:|
| UAV 1 | 3 | 32.9% | 32.93 Wh |
| UAV 2 | 3 | 31.9% | 35.73 Wh |
| UAV 3 | 3 | 29.7% | 42.55 Wh |

Orders that launched waited **37.96 seconds** on average. Fleet utilization was **31.5%**, including service and return flights. The closest two aircraft came to each other was **20.90 m**. The planner requires 18 m, which allows 4 m of tracking error per aircraft around the 10 m minimum.

The dispatcher considers urgent orders first, then earlier deadlines, arrival times and request IDs. It picks the idle aircraft that can complete the drop-off soonest while clearing the map, the other aircraft and the battery check. The lower UAV number wins an exact tie. Each aircraft stays booked until it lands.

```matlab
[shift,fig] = verifyDeliveryShift();
disp(shift.Summary)
disp(shift.Aircraft)
disp(shift.Orders)
```

The [order log](Results/Budapest_Shift_Orders.csv), [aircraft log](Results/Budapest_Shift_Aircraft.csv) and [dispatch decisions](Results/Budapest_Shift_Attempts.csv) come from seed 42. These are simulated flights with no recharging. The [shift checks](DEVELOPMENT_STATUS.md#three-uav-delivery-shift) include three more workloads and the rules for counting late and unfinished orders.

## When orders arrive during a shift

Two parcels come in at 45 seconds. Half a minute later, an urgent order arrives with an earlier deadline than either of them. I wanted to be able to replay that decision with different queue rules while keeping the urgent order hidden until it arrives.

![Budapest request windows for the five fixed orders and the 12 orders generated with seed 42](Results/figures/Budapest_Delivery_Requests.png)

Each dot marks an arrival and each vertical tick marks the deadline for dropping off the parcel. Orange marks urgent orders. The shaded ten minutes on the right are the peak period. Seed 42 gives four urgent orders out of twelve. These are synthetic requests.

Try the [five fixed orders](Results/Budapest_Requests_Fixed.csv) from the repository root.

```matlab
[scenario,sv] = budapestDeliveryScenario();
[orders,sites] = budapestDeliveryRequests(scenario);
[release,rejected] = deliveryRequestStream(orders,sites,sv);
disp(rejected)
disp(release(0))    % BUD-001
disp(release(45))   % BUD-002 and BUD-003
disp(release(75))   % BUD-004, urgent and due at 255 s
```

The simulation clock calls `release` and passes only the new rows to the dispatcher. Calling it again at the same time returns an empty table. Create a fresh stream to replay the orders.

For the [30-minute shift](Results/Budapest_Requests_Seed42.csv), use `budapestDeliveryRequests(scenario,Seed=42)`. Run `[example,fig] = verifyDeliveryRequests()` to compare arrival order with earliest deadline first and reproduce the plot. Both rules saw the same requests. All six routes between the [five pads](Results/Budapest_Request_Sites.csv) passed separate round-trip checks at 2 kg.

## One parcel, from pickup to the flight home

I wanted to know exactly when a delivery should count. In this Budapest run the drone arrived at the destination at 116.47 seconds. It still had the parcel on board. The handoff took another 15 seconds, so the delivery counted at **131.47 seconds**. The drone landed back at the depot at **206.72 seconds** after flying 639.53 m.

![Budapest delivery route over the LiDAR map and altitude over time, with the loaded part of the flight in orange](Results/figures/Budapest_Delivery_Mission.png)

The three pads are simulated points in surveyed free space, 12 m above the terrain height at the map origin. The direct return from the destination failed the 4 m tracking clearance check. The drone retraces its outbound route at cruise altitude, passing over the pickup site on the way home.

Run the round trip from the repository root without clicking any points.

```matlab
[scenario,sv] = budapestDeliveryScenario();
trip = runDeliveryMission(scenario,sv);
disp(trip.Events)
showDeliveryMission(trip,sv)   % optional figure
```

The [event log](Results/Budapest_Delivery_Events.csv) records the position and parcel state at each transition. Try stopping the simulation during the handoff or on the way home.

```matlab
during = runDeliveryMission(scenario,sv,InterruptAt_s=120);
after = runDeliveryMission(scenario,sv,InterruptAt_s=160);
% during.Delivered is false. after.Delivered is true.
% Neither interrupted flight has completed the return and landing.
verifyDeliveryMission();       % repeat the Budapest checks without graphics
```

The default trip collects 1.5 kg at a separate pickup site. To load before takeoff, use the pickup site as the depot by setting `scenario.Depot_m = scenario.Pickup_m` before running the mission. This keeps the flight on the surveyed route.

## How much battery does the trip home take?

The drone still needed **10.60 Wh** after handing over the parcel. That was about a third of the 30.95 Wh it used for the whole trip. Waiting mattered too. Hovering with the parcel for another 30 seconds cost 5.04 Wh, more than the 1.91 Wh needed to fly a 52 m detour.

![Remaining battery energy during the Budapest round trip and extra energy for the parcel, hover and detour](Results/figures/Budapest_Delivery_Energy.png)

The orange line marks the time the parcel was on board. I kept the route and service times the same for the empty and loaded runs. The hold and detour each change one part of the loaded flight. All four flights follow the same route home.

| Budapest flight | Time (s) | Used (Wh) | Left at landing (Wh) |
|---|---:|---:|---:|
| Empty | 206.72 | 28.88 | 91.12 |
| 1.5 kg parcel | 206.72 | 30.95 | 89.05 |
| Parcel and 30 s hold | 236.72 | 35.99 | 84.01 |
| Parcel and detour | 218.71 | 32.86 | 87.14 |

These are simulation estimates. I assumed a full 120 Wh battery, a 2 kg payload limit and 70 W of extra power per kilogram carried. Payload affects power while the flight speeds stay fixed. The [power assumptions](DEVELOPMENT_STATUS.md#delivery-energy-model) are configurable and have yet to be calibrated against flight data.

```matlab
[summary,fig] = compareDeliveryEnergy();  % reproduce the four flights and plot
[scenario,sv] = budapestDeliveryScenario();
pack = deliveryBattery();
trip = runDeliveryMission(scenario,sv,Battery=pack,Hold_s=30);
disp(trip.Energy.ByPhase)
disp(trip.Energy.Trace)
```

The [comparison CSV](Results/Budapest_Delivery_Energy.csv) includes distance and energy used after drop-off. Use `runDeliveryMission` to estimate the full demand, even if the battery would run out. Use `dispatchDelivery` to decide whether to fly.

## Can the drone still land with its reserve?

I kept 24 Wh in reserve on the 120 Wh pack. The regular Budapest trip needed 30.95 Wh, so the drone could leave with just under 55 Wh. With 55.5 Wh on board, it could fly the original route. When a detour became necessary above pickup, the same battery came up 1.36 Wh short. The drone landed back at pickup with the parcel and 40.48 Wh left.

With 60 Wh at launch, the drone could take the detour. I then changed the simulated battery reading at its first stop to see how much room it had to recover.

![Budapest detour from 60 Wh showing the normal return, a diversion to pickup and two unresolved battery readings](Results/figures/Budapest_Delivery_Reserves.png)

| Charge at the detour stop | Decision | Last charge |
|---|---|---:|
| Original estimate | Deliver and return to the depot | 27.14 Wh |
| 34 Wh | Stop delivery and land at pickup with the parcel | 28.43 Wh |
| 29 Wh | Neither pad is reachable while keeping the reserve | 29 Wh |
| 23 Wh | Already below reserve, no feasible landing route | 23 Wh |

The last two flights are unresolved. Their logs stop at the decision point. Only the 23 Wh reading counts as a reserve violation. The [nine test cases](Results/Budapest_Delivery_Reserves.csv) also cover an overweight parcel, low starting charge and the exact reserve boundary.

```matlab
[scenario,sv] = budapestDeliveryScenario();
plan = dispatchDelivery(scenario,sv,Initial_Wh=60,Reserve_Wh=24, ...
    DetourEN_m=[30 70],Measured_Wh=34);
disp(plan.Checks)   % energy available, demand and margin at each decision
[summary,fig] = verifyDeliveryReserves();
```

These are simulated readings at planned stops. The [reserve checks](DEVELOPMENT_STATUS.md#dispatch-and-diversion-reserves) use the surveyed map and the same assumed power values as the energy comparison.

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

## How much timing error can that schedule take?

I ran the same three routes 100 times. Each drone left up to a second early or late and drew its own speed between 7 and 9 m/s. With UAV 1 scheduled to wait one second, **57 runs fell below 10 m**. In trial 30, UAVs 2 and 3 passed just 0.43 m apart.

Then I replayed those same errors with a limit of 2 m/s² for acceleration and braking. At each waypoint the drone stops, turns toward the next leg at 60°/s, then accelerates again. This keeps it on the segments checked against the map. I chose these limits for the simulation.

Even with perfect timing, the one-second wait now put UAVs 1 and 2 just 8.22 m apart. Running the scheduler again at 8 m/s gave UAV 1 a **two-second wait**. That brought the nominal minimum back to 13.87 m. The last delivery took 78.48 s, up from 45.67 s with instant turns.

## Can we plan for those errors before takeoff?

Trial 55 showed why adding time to UAV 1’s departure could only do so much. The other two drones came within 1.86 m of each other. I changed the scheduler to check when each drone could reach each part of its route, allowing for the full range of launch errors and speed caps. It picks one schedule before MATLAB draws the 100 trials.

The new plan sends **UAV 2 first, UAV 3 at 3 s and UAV 1 at 6 s**. Replaying trial 55 with exactly the same errors gave UAVs 2 and 3 a 13.61 m gap. That was the closest pass in all 100 reruns.

| Model and departures for UAVs 1, 2, 3 (s) | Trials below 10 m | Median closest pass | Worst pass |
|---|---:|---:|---:|
| Constant speed [1, 0, 0] | 57/100 | 8.89 m | 0.43 m |
| Stop and turn [1, 0, 0] | 57/100 | 7.79 m | 1.86 m |
| Nominal schedule [2, 0, 0] | 42/100 | 11.23 m | 1.86 m |
| Uncertainty-aware [6, 0, 3] | **0/100** | **25.31 m** | **13.61 m** |

![MATLAB comparison of closest passes across 100 matched trials and UAV 1 accelerating, braking and turning on the Budapest route](Results/figures/Budapest_Timing_Trials.png)

The fleet spends seven extra seconds waiting in total. UAV 2 still has the longest flight and leaves first, so the nominal finish stays at 78.48 s. Across the [100 matched trials](Results/Budapest_Timing_Trials.csv), the median time from first launch to final delivery increased from 78.68 s to 78.85 s.

I also checked all 64 ways to combine the extreme launch errors and speed caps. The closest pass there was **10.28 m**, just 28 cm above the threshold. These results depend on the simulated drones following their routes exactly and staying within the assumed timing and speed ranges.

## What happens when the drones drift off course?

I kept the same routes, departures and speed caps for all 100 trials. I added a common horizontal wind of 0 to 5 m/s, local gusts and a slowly changing position measurement error for each drone. A feedback controller corrects the drift ten times a second. I chose these settings to test the simulation.

| Same 100 trials | Passes below 10 m | Closest pass | Median closest pass | Trials with a map warning |
|---|---:|---:|---:|---:|
| Original schedule with perfect tracking | 0 | 13.61 m | 25.31 m | 0 |
| Wind only | 0 | 13.49 m | 25.42 m | 36 |
| Tracking error only | 0 | 12.87 m | 25.06 m | 18 |
| Wind and tracking error | 0 | 12.75 m | 25.06 m | 33 |

![MATLAB comparison of closest passes on 100 matched trials and map warnings for each disturbance](Results/figures/Budapest_Wind_Trials.png)

Trial 55 was still the closest pass. Wind and tracking error brought UAVs 2 and 3 within **12.75 m** of each other. The largest position error I measured across the 100 runs was **3.67 m**.

The map revealed a different problem. In 33 runs with both disturbances, a drone entered space the LiDAR map classifies as unknown. UAV 2 first left known free space on its sixth leg in 32 runs. The other warning came from UAV 3 on its second leg. None of the sampled positions fell in cells classified as occupied. The planner rejects unknown space, so those two legs need a closer look.

I checked vehicle separation continuously and sampled the map every 0.01 s. The [wind trial results](Results/Budapest_Wind_Trials.csv) include the first warning time and route leg for each drone. The trial numbers match the [original timing results](Results/Budapest_Timing_Trials.csv).

## Can we give the drones room to drift?

I added three north–south LiDAR passes. Two look at the west side of the map from different angles. The third revisits UAV 3’s route. I kept any cell marked occupied by either survey. The extra scans resolved 75 of the 575 unknown cells around the original routes and cleared UAV 3’s warning. UAV 2 still needed a different path.

The largest tracking error in the original runs was 3.67 m, so I asked the planner to leave **4 m of known free space** around every leg on the map that already has a 3 m obstacle buffer. It moved UAV 2’s sixth waypoint 8 m east and raised the previous one by 3 m. It also raised UAV 1’s first turn by 4 m. UAV 3 kept its original route. All six delivery endpoints stayed fixed.

![MATLAB plan view of the adjusted sixth leg of UAV 2 and comparison of map warnings across 100 matched flights](Results/figures/Budapest_Tracking_Trials.png)

| Same 100 wind and tracking trials | Map warnings | Below 10 m | Closest pass | Median finish |
|---|---:|---:|---:|---:|
| Original survey and routes | 33 | 0 | 12.75 m | 78.85 s |
| Extra scans, original routes | 32 | 0 | 12.75 m | 78.85 s |
| Extra scans, revised routes | **0** | **0** | **12.75 m** | **78.14 s** |

The scheduler chose the same departure times of 6, 0 and 3 seconds. I replayed the same gusts and measurement errors for the [matched comparison](Results/Budapest_Tracking_Trials.csv). Another 100 trials with fresh disturbances also finished without map warnings or passes below 10 m. These results cover the simulated conditions tested. Larger tracking errors could take a drone outside the checked corridor.

## What if something crosses the route after takeoff?

I set up a moving obstacle to reach the middle of UAV 1’s last leg at the same time as the drone. The planner first learns about it **56.16 seconds into the flight**. At that point UAV 1 is still heading for its last turn. It can wait there or take a short detour. The other two drones keep their plans.

![MATLAB plan view of the moving obstacle and UAV 1’s detour, with the original and revised separation over time](Results/figures/Budapest_Dynamic_Obstacle.png)

The orange circle shows the 10 m threshold at the instant the original paths would have met. With the nominal timing, the planner chose a detour that kept UAV 1 at least 15.97 m away.

I then replayed the [same 100 wind and tracking trials](Results/Budapest_Dynamic_Trials.csv) with this crossing fixed in place and time. **63 flights waited and 37 took a detour.** The median extra time to finish all three deliveries was 6 seconds.

| Result across 100 trials | Original route | With replanning |
|---|---:|---:|
| Passes within 10 m of the moving obstacle | 100 | 0 |
| Closest pass to the obstacle | 0.18 m | 12.18 m |
| Closest pass between delivery drones | 12.75 m | 12.75 m |
| Trials with a map warning | 0 | 0 |

That crossing gives the planner one accurate report and an obstacle that keeps moving straight at 2 m/s.

## What if the obstacle changes direction?

I kept the same 100 flights and gave the obstacle four unannounced changes of direction and speed. I then delayed the first detection by up to 9 seconds. The sensor takes two readings a second and each takes half a second to arrive. For the last two comparisons I added random errors to each axis, with standard deviations of 1 m for position and 0.3 m/s for velocity. These are simulated sensor settings.

| Crossing and planner | [First 100 trials](Results/Budapest_Uncertain_Trials.csv) | [100 fresh obstacle and sensor draws](Results/Budapest_Uncertain_Validation.csv) |
|---|---:|---:|
| Straight path, immediate accurate report | 100 passed | 100 passed |
| Changing course, immediate accurate report | 71 | 73 |
| Changing course, delayed accurate report | 56 | 64 |
| Changing course, delayed noisy report | 39 | 46 |
| Same delayed, noisy readings with repeated checks | **82** | **86** |

UAV 1 can now use the latest four readings to estimate where the obstacle is heading. It checks again every second while waiting at the last turn. In the first 100 trials, 42 flights waited and then continued straight, 15 took a detour straight away and 25 took a detour after waiting.

![MATLAB view of trial 14 with the obstacle's actual path, readings available to UAV 1 and the results of all five comparisons](Results/figures/Budapest_Uncertain_Obstacle.png)

In the first set, 45 trials that failed with one noisy report passed with updates. Two went the other way. Both planners passed the same 37 trials, so I used those to compare delivery times. With updates, the last delivery finished **3.89 seconds later** in the median paired comparison.

I counted a trial as a pass only if the planner found a response, all three drones stayed at least 10 m from each other and the obstacle, and the map checks passed. In the first set, 15 alerts arrived too late and 3 flights ran out of options after waiting 12 seconds. All 18 count as failures.

The second set exposed a limit. In trial 43, UAV 1 waited six seconds, then committed to crossing. The obstacle turned and slowed about 0.7 seconds later. The gap fell to **9.63 m**. The planner still needs a way to respond once the drone has left its last stop.

### Replay a missed crossing without opening figures

The [primary run](Results/Budapest_Uncertain_Trials.csv) uses seed base 20000. Trial 5 had a late report and trial 43 exhausted its wait. In the [validation run](Results/Budapest_Uncertain_Validation.csv), seed base 30000 gives the same flights different obstacle movements and sensor readings.

```matlab
[t,log] = replayObstacleTrial(43,SeedBase=30000);
disp(log.Decisions)   % measurement and receipt times for each decision
disp(log.Monitor(log.Monitor.Alert,:))  % new warnings after the last decision
disp(t(:,["LastDecision_s","NextChange_s","Departure_s","Closest_s","UpdatedMin_m"]))
[primary,logs] = replayObstacleTrial([5 43]);
verifyObstacleReplay         % check the three failures and a clear flight
verifyObstacleReplay(true)   % compare both sets of 100 against the saved runs
```

The replay uses the [saved waypoints](Results/Budapest_Tracking_Routes.csv) and [flight inputs](Results/Budapest_Tracking_Trials.csv) with the two Budapest surveys. It reruns the decisions, wind and clearance checks. For an unresolved encounter, departure and clearance describe a diagnostic replay. They never qualify as a successful delivery.

### How soon could we see the risk?

I added a monitor that listens for new reports between the final decision and arrival. It records a warning when the forecast falls below 14 m, which includes the 4 m tracking allowance. The monitor leaves the original flight untouched.

| Replay | First warning | Forecast at warning | Actual closest approach |
|---|---:|---:|---:|
| Validation 43, missed clearance | 73.02 s | 13.8 m | 9.63 m at 78.34 s |
| Primary 5, late report on the fallback route | 63.35 s | 6.84 m | 7.85 m at 69.77 s |
| Primary 1, clear detour | None | — | 23.82 m at 73.01 s |

In validation trial 43, the warning came **5.32 seconds before closest approach**. That gave us a window to test braking or a detour.

Across both sets the monitor warned before closest approach in all 28 replays that dropped below 10 m. Of those, 27 followed diagnostic fallback routes. It also warned on 14 of the 168 successful flights. Acting on every warning could delay deliveries that would already have cleared the obstacle.

### Can UAV 1 still stop in time?

I replayed the same flights with one chance to respond to the first warning. UAV 1 keeps flying for half a second while the planner calculates where it can stop. From there it can wait up to 12 seconds and resume the delivery, or turn and go around the obstacle.

![MATLAB comparison of reference speed and actual obstacle clearance before and after braking in validation trial 43](Results/figures/Budapest_Alert_Response.png)

In validation trial 43 the drone began braking at 73.52 s and stopped at 74.94 s. The closest pass improved from **9.63 m to 12.32 m**. The last delivery finished 2.30 seconds later. In primary trial 53, a detour increased clearance from 11.52 m to 17.52 m.

| Same flights and sensor readings | Monitor only | With a response | Brakes | Detours |
|---|---:|---:|---:|---:|
| [Primary run](Results/Budapest_Response_Trials.csv) | 82/100 passed | 81/100 passed | 4 | 1 |
| [Validation run](Results/Budapest_Response_Validation.csv) | 86/100 passed | 84/100 passed | 6 | 0 |

All 11 accepted maneuvers increased clearance. Four other flights would have passed on their original routes, but the planner could not find a maneuver with the full 14 m forecast margin. I counted those as unresolved failures. Overall, we recovered one delivery and lost four, so the response remains optional.

```matlab
[row,log] = replayObstacleTrial(43,SeedBase=30000,Respond=true);
showAlertResponse(row,log)
verifyAlertResponse           % check the miss, a diversion, a clear flight and a late alert
verifyAlertResponse(true)     % compare all 200 replays
```

### What if the sensor stops sending updates?

I added a recovery option for UAV 1 after it commits to the crossing. The drone checks the age of the latest measurement even when no new reports arrive. After 1.5 seconds without a fresh measurement, it checks whether it can brake and wait. A blocked route can trigger the same check.

The drone waits up to four seconds for a fresh report and a clear route. If it cannot resume, it checks the preceding two surveyed waypoints in order. Reaching one ends the mission in a hover and counts as a **controlled abort**. If the drone cannot stop or reach either site with enough clearance, the encounter stays **unresolved**. Only a completed delivery can pass.

```matlab
[t,log] = replayObstacleTrial(1,Recover=true,Outage=[0 5]);
disp(log.Recovery.History)
lost = replayObstacleTrial(1,Recover=true,Outage=[0 Inf]);
cases = verifyRecovery();
```

The outage starts and ends in seconds after the final crossing decision. In trial 1, the five-second outage began while UAV 1 was approaching its last stop. It waited three seconds there and resumed with a fresh measurement. With permanent signal loss it ended the mission at that waypoint.

The [30 recovery cases](Results/Budapest_Recovery_Cases.csv) replay six selected flights under five conditions. They include a deliberately unreachable fallback and two flights that never received approval to cross. Those two stay unresolved in every run.

| Sensor updates after the decision | Delivered | Controlled abort | Unresolved |
|---|---:|---:|---:|
| Uninterrupted | 3 | 0 | 3 |
| Lost for five seconds | 3 | 1 | 2 |
| Lost immediately and permanently | 0 | 4 | 2 |
| Lost permanently after three seconds | 0 | 4 | 2 |
| Lost immediately, only fallback outside the map | 0 | 0 | 6 |

These are targeted checks. The drone can still estimate where the obstacle might go during an outage, but a change of direction could invalidate that estimate. The simulation checks the resulting flight against the actual obstacle track before accepting a delivery or abort.

## Did in-flight replanning improve the Budapest runs?

I ran the same 100 flights with three sets of obstacle movements and sensor readings. With continuous updates, recovery cleared the one observed breach of the 10 m minimum. It also left four previously successful flights unresolved. **The monitor completed 250 of 300 deliveries and recovery completed 247.** The recovery option stays off by default.

| 100 flights per set | Monitor passes | Recovery passes | Recovery unresolved | Passes with a 5 s outage | Controlled aborts during outage test |
|---|---:|---:|---:|---:|---:|
| [Primary](Results/Budapest_Benchmark_v1_Primary.csv) | 82 | 81 | 19 | 77 | 4 |
| [Validation](Results/Budapest_Benchmark_v1_Validation.csv) | 86 | 84 | 16 | 80 | 7 |
| [Fresh](Results/Budapest_Benchmark_v1_Fresh.csv) | 82 | 82 | 18 | 79 | 3 |

![MATLAB outcomes for each set and the clearance gained versus extra delivery time for 15 accepted maneuvers](Results/figures/Budapest_Benchmark_v1_Comparison.png)

The dot for validation trial 43 shows the tradeoff. Braking increased clearance from 9.63 to 12.32 m and added 2.30 s. In primary trial 32 and validation trials 52, 63 and 73, the warning left less than 1.8 s to predicted closest approach. The planner could not verify a stop with the required margin, even though the original flights cleared 10 m. On the fresh set, all four maneuvers increased clearance without changing which flights passed.

For flights both planners completed, recovery added an average of 0.15 s, 0.20 s and 0.19 s across the three sets. The median was zero in each set. In a separate test I dropped updates for the first five seconds after commitment. Median delays rose to 4.58 s, 4.58 s and 4.64 s against the original monitor runs.

There were no map violations on scored flights. The slowest in-flight decision took 70.57 ms of its 500 ms budget. The first obstacle report still arrived too late in 15, 12 and 13 trials respectively. In-flight changes cannot recover a crossing the planner never approved.

Run the full comparison from the repository root with

```matlab
[summary,fig] = benchmarkReplanning();
```

The [v1 summary](Results/Budapest_Benchmark_v1_Summary.csv) also includes the earlier brake-or-divert policy. Its outcomes matched recovery with uninterrupted updates. See the [development notes](DEVELOPMENT_STATUS.md#budapest-replanning-benchmark-v1) for the timing definitions and independent 1 ms checks.

## Run it in MATLAB

I tested the scripts with **MATLAB R2026a Update 3**, **UAV Toolbox**, and **Navigation Toolbox**. Open `MATLAB.prj` or start MATLAB in the repository root. The surveys use the bundled `Geo_data/budapest.osm` and `Geo_data/Pecs.osm` extracts and MATLAB's `gmted2010` terrain source.

```matlab
Multi_UAV_Planner
```

This loads or builds the Budapest maps, runs the earlier experiments and finishes with the comparison of delayed and noisy reports. You can inspect a trial, replay the nominal flights or try a different threshold without repeating the survey.

```matlab
timingTrials(55,:)                              % inspect the closest constrained pass
windTrials(55,:)                                % compare disturbances on that flight
windTrials(any(windTrials.CombinedInvalid,2),:) % inspect map warnings
tracking.Trials(84,:)                           % compare the former UAV 3 warning
dynamic.Trials(1:5,:)                            % inspect decisions and delays
stress(~stress.UpdatedPassed,:)                  % inspect failed crossings
showUncertainObstacle(uncertain)                 % compare the five cases
showDynamicObstacle(dynamic,1)                   % replay the crossing in real time
showDynamicObstacle(dynamic,0)                   % pause at the original crossing
showCoordinatedFlights(tracking.Map, tracking.Fleet, 1) % revised nominal flights
showCoordinatedFlights(map3D, robustFleet, 1)   % replay the uncertainty-aware schedule
showCoordinatedFlights(map3D, limitedFleet, 1)  % replay with braking and turns
showCoordinatedFlights(map3D, fleet, 1)         % constant speed at real time
trialFleet = scheduleThreeUAVs(fleetRoutes, cruiseSpeed, 15);
showCoordinatedFlights(map3D, trialFleet, 0)    % inspect closest approach
showCoordinatedFlights(map3D, coordination, 1)  % original two-drone replay
trial = resolveCrossingDelay(waypoints1, alternateWaypoints, cruiseSpeed, 15);
showCoordinatedFlights(map3D, trial, 0)         % static closest approach
```

| To explore | Run |
|---|---|
| Run matched days in Budapest and Pécs | `compareCities()` |
| Compare hub locations, fleet size and chargers | `compareBudapestInfrastructure()` |
| Reproduce 100 full days of deliveries | `benchmarkBudapestDay()` |
| Follow the fleet through four disruptions | `verifyFleetRecovery(48)` |
| Compare braking and tracking in Simulink | `verifyFlightReplay()` |
| Compare event mode against detailed flights | `verifyFleetEvents()` |
| Connected survey and boundary crossing | `[report,fig,route,validator] = verifyDistricts();` |
| Temporary closure and urgent crossing | `[summary,crossings,fig] = verifyCorridors();` |
| Compare 1, 3, 5 and 10 aircraft | `[runs,fig] = verifyFleetScaling();` |
| A single drone following a fixed route with LiDAR | `single_Uav_mission` |
| One RRT* route from survey to playback | `Autonomous_Planner` |
| Repeatable pickup, delivery and return | `[scenario,sv] = budapestDeliveryScenario(); trip = runDeliveryMission(scenario,sv);` |
| Interactive delivery hover, return and landing | `mission` (click four points in open terrain) |
| Satellite visibility and multipath along a flight | `GNSS_Multipath_Effect` |

## Reusing the LiDAR survey

The first time you run `Autonomous_Planner` or `Multi_UAV_Planner`, MATLAB flies the survey and saves the inflated occupancy map in `cache/budapest/occupancy.mat`. Both scripts use that file, even after you restart MATLAB. The multi-UAV tracking experiment caches its additional scans separately in `cache/budapest/occupancy-cross.mat`. You can change delivery points, RRT* seeds or departure times without flying the surveys again.

Each run still creates the scene and checks the terrain geometry and OpenStreetMap file. Changes to either, the region settings, MATLAB version, survey code, map resolution or inflation radius trigger a fresh survey. The cache key includes the contents of both `citySurvey.m` and `surveyRegion.m`. The two-tile maps live in `cache/budapest/region-2x1.mat` and `cache/pecs/region-2x1.mat`, separate from the original and supplemental scans.

```matlab
disp(cacheInfo)                       % after either planner, see Hit, File and Seconds
budapestSurvey(ForceRebuild=true);    % refresh the shared map for the next run
```

The timing covers scene preparation and map loading or generation. Planning and playback take additional time. The cache is local and Git ignores it. A damaged or missing file can be rebuilt from the original inputs.

Run the map, route, separation, scheduling and motion tests from the project root.

```matlab
results = runtests("tests");
assertSuccess(results);
```

## Notes for changing the simulation

The planners and `runDeliveryMission` use **East, North, Up** coordinates in metres. The older `single_Uav_mission` script uses **North, East, Down**. To plot one of its waypoints in the scene, convert it with `enu = [ned(2), ned(1), -ned(3)]`.

The RRT* experiments check route geometry against a simulated map. The stop-and-turn model treats the drone as a point and reserves time to change its 3D travel direction while stationary. The wind experiment adds a tracking offset to that reference. The separate [closed-loop replay](#can-the-drone-stop-in-a-crosswind) adds actuator lag and force limits. Both omit attitude dynamics. The Simulink model in `models/single_uav_unreal.slx` is an early visualization experiment. It was checked to load in R2026a and still needs a simulation run.

The [development notes](DEVELOPMENT_STATUS.md) include the timing comparison and the checks I used to verify that loading the map gives the same results.
