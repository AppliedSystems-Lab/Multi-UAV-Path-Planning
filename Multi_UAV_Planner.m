clear;
clc;
close all;
%% Shared Budapest survey and inflated ENU occupancy map
[map3D,groundHeight,scene,~,cacheInfo] = budapestSurvey();

figure;
ax = show3D(scene);
xlim(ax,[-200 200]);
ylim(ax,[-200 200]);
zlim(ax,[140 250]);
view(ax,[-45 30]);
axis(ax,"equal");

%% Show generated occupancy map
figure;

show(map3D);

axis equal;
view([-45 30]);

title("3D Occupancy Map");
%% RRT* path planning

ss = stateSpaceSE3([
    -180 180
    -180 180
    groundHeight+10 groundHeight+80
    inf inf
    inf inf
    inf inf
    inf inf
    ]);

sv = validatorOccupancyMap3D( ...
    ss, ...
    Map=map3D, ...
    ValidationDistance=0.5);
planner = plannerRRTStar( ...
    ss, ...
    sv, ...
    MaxConnectionDistance=60, ...
    MaxIterations=3000, ...
    GoalReachedFcn=@(~,s,g)(norm(s(1:3)-g(1:3)) < 3), ...
    GoalBias=0.1);
% UAVs start and goal pos
% UAV1: SW -> NE
start1 = [-80 -80 groundHeight+40 1 0 0 0];
goal1 = [100 80 groundHeight+40 1 0 0 0];
% UAV2: SE -> NW
start2 = [100 -80 groundHeight+40 1 0 0 0];
goal2 = [-80 80 groundHeight+40 1 0 0 0];
%% Check start and goal for both UAVs
if ~all(isStateValid(sv,[start1; goal1; start2; goal2]))
    error("UAV:Planning:InvalidEndpoint","Check the four endpoints against the inflated map.")
end

%% Original independent routes
rng(1,"twister");
planningClock = tic;
[pathUAV1,infoUAV1] = plan(planner,start1,goal1);
planningTime1 = toc(planningClock);

metricsUAV1 = validatePlannedPath( ...
    pathUAV1, sv, start1, goal1, GoalTolerance=3);

%Uav - 2
rng(2,"twister");
[pathUAV2,infoUAV2] = plan(planner,start2,goal2);

metricsUAV2 = validatePlannedPath( ...
    pathUAV2, sv, start2, goal2, GoalTolerance=3);

fprintf("Validated UAV 1 path: %.2f m (%d segments)\n", ...
    metricsUAV1.PathLength,metricsUAV1.NumSegments);
fprintf("Validated UAV 2 path: %.2f m (%d segments)\n", ...
    metricsUAV2.PathLength,metricsUAV2.NumSegments);

%% Show both planned paths

figure;

show(map3D);
axis equal;
view([-45 30]);
hold on;

% UAV 1 path
plot3( ...
    pathUAV1.States(:,1), ...
    pathUAV1.States(:,2), ...
    pathUAV1.States(:,3), ...
    LineWidth=3);

% UAV 2 path
plot3( ...
    pathUAV2.States(:,1), ...
    pathUAV2.States(:,2), ...
    pathUAV2.States(:,3), ...
    LineWidth=3);

% UAV 1 start / goal
scatter3(start1(1),start1(2),start1(3),80,"filled");
scatter3(goal1(1),goal1(2),goal1(3),80,"filled");

% UAV 2 start / goal
scatter3(start2(1),start2(2),start2(3),80,"filled");
scatter3(goal2(1),goal2(2),goal2(3),80,"filled");

title("Two-UAV RRT* Path Planning");

legend( ...
    "UAV 1 Path", ...
    "UAV 2 Path", ...
    "UAV 1 Start", ...
    "UAV 1 Goal", ...
    "UAV 2 Start", ...
    "UAV 2 Goal");

hold off;

%% Check separation between UAVs

cruiseSpeed = 8;   % m/s

% Extract RRT* XYZ waypoints
waypoints1 = pathUAV1.States(:,1:3);
waypoints2 = pathUAV2.States(:,1:3);

%% Calculate timing for UAV 1

distances1 = vecnorm(diff(waypoints1),2,2);
times1 = distances1 / cruiseSpeed;
arrivalTimes1 = [0; cumsum(times1)];

%% Calculate timing for UAV 2

distances2 = vecnorm(diff(waypoints2),2,2);
times2 = distances2 / cruiseSpeed;
arrivalTimes2 = [0; cumsum(times2)];

fprintf("UAV 1 flight time: %.2f s\n",arrivalTimes1(end));
fprintf("UAV 2 flight time: %.2f s\n",arrivalTimes2(end));

%% Create timed UAV trajectories

trajectory1 = waypointTrajectory( ...
    Waypoints=waypoints1, ...
    TimeOfArrival=arrivalTimes1, ...
    SampleRate=2, ...
    ReferenceFrame="ENU");

trajectory2 = waypointTrajectory( ...
    Waypoints=waypoints2, ...
    TimeOfArrival=arrivalTimes2, ...
    SampleRate=2, ...
    ReferenceFrame="ENU");

%% Inter-UAV separation analysis

dt = 0.5;

totalTime = max(arrivalTimes1(end),arrivalTimes2(end));
timeVector = 0:dt:totalTime;

separation = zeros(size(timeVector));

for k = 1:length(timeVector)

    t = timeVector(k);

    % UAV 1 position
    if t <= arrivalTimes1(end)
        position1 = lookupPose(trajectory1,t);
    else
        position1 = waypoints1(end,:);
    end

    % UAV 2 position
    if t <= arrivalTimes2(end)
        position2 = lookupPose(trajectory2,t);
    else
        position2 = waypoints2(end,:);
    end

    separation(k) = norm(position1 - position2);
end

%% Minimum separation

[minSeparation,minIndex] = min(separation);
minTime = timeVector(minIndex);

fprintf("Sampled waypointTrajectory minimum: %.2f m\n",minSeparation);
fprintf("Closest approach time: %.2f s\n",minTime);

figure;

plot(timeVector,separation,LineWidth=2);
grid on;

xlabel("Time (s)");
ylabel("UAV Separation (m)");
title("Original RRT* routes | sampled every 0.5 s");

%% Controlled crossing on the same inflated Budapest map
[crossingResult,crossingFigure] = budapestCrossingExperiment(sv,groundHeight);

%% Multi-leg RRT* scheduling on the same map
% Keep the first vehicle's route. Seed 8 reproduces a closer encounter
% than seed 2 using the same second delivery endpoints.
separationThreshold = 10; % metres between vehicle centers
rng(8,"twister");
planningClock = tic;
[alternatePath,alternateInfo] = plan(planner,start2,goal2);
planningTime2 = toc(planningClock);
alternateMetrics = validatePlannedPath(alternatePath,sv,start2,goal2,GoalTolerance=3);
alternateWaypoints = alternatePath.States(:,1:3);
scheduleClock = tic;
coordination = resolveCrossingDelay(waypoints1,alternateWaypoints,cruiseSpeed,separationThreshold);
coordination.SchedulingSeconds = toc(scheduleClock);
coordination.PlanningSeconds = [planningTime1 planningTime2];
fprintf("\nRRT* coordination | %.2f and %.2f m | %.2f m/s\n", ...
    metricsUAV1.PathLength,alternateMetrics.PathLength,cruiseSpeed);
fprintf("RRT* planning: %.4f + %.4f s. Scheduling: %.4f s.\n", ...
    coordination.PlanningSeconds,coordination.SchedulingSeconds);
for stage = ["Before","After"]
    flight = coordination.(stage);
    if isempty(flight)
        fprintf("No whole-second delay meets the %.2f m threshold.\n",separationThreshold);
        break
    end
    fprintf("%s | delay %g s | minimum %.3f m at %.3f s | below threshold %.3f s | arrivals %.3f / %.3f s | finish %.3f s\n", ...
        stage,flight.Delay,flight.Minimum,flight.ClosestTime,flight.ConflictDuration, ...
        flight.ArrivalTimes,max(flight.ArrivalTimes));
end
coordinationFigure = showCoordinatedFlights(map3D,coordination);

%% Three deliveries, one shared departure schedule
% The first two flights reuse the validated routes from seeds 1 and 8.
start3 = [80 100 groundHeight+40 1 0 0 0];
goal3 = [-80 -100 groundHeight+40 1 0 0 0];
if ~all(isStateValid(sv,[start3; goal3]))
    error("UAV:Planning:InvalidEndpoint","Check UAV 3 endpoints against the inflated map.")
end
rng(24,"twister");
planningClock = tic;
pathUAV3 = plan(planner,start3,goal3);
planningTime3 = toc(planningClock);
metricsUAV3 = validatePlannedPath(pathUAV3,sv,start3,goal3,GoalTolerance=3);
fleetRoutes = {waypoints1,alternateWaypoints,pathUAV3.States(:,1:3)};
scheduleClock = tic;
fleet = scheduleThreeUAVs(fleetRoutes,cruiseSpeed,separationThreshold);
fleet.SchedulingSeconds = toc(scheduleClock);
fleet.PlanningSeconds = [planningTime1 planningTime2 planningTime3];
fprintf("\nThree UAVs | route lengths %.2f / %.2f / %.2f m | planning %.4f s | scheduling %.4f s\n", ...
    metricsUAV1.PathLength,alternateMetrics.PathLength,metricsUAV3.PathLength, ...
    sum(fleet.PlanningSeconds),fleet.SchedulingSeconds);
% Check whether adding UAV 3 invalidates the two-vehicle decision.
if ~isempty(coordination.After)
    fleet.PairOnly = evaluateFlightSchedule(fleetRoutes,[0 coordination.After.Delay 0], ...
        cruiseSpeed,separationThreshold);
end
for stage = ["Before","PairOnly","After"]
    if ~isfield(fleet,stage)
        continue
    end
    flight = fleet.(stage);
    if isempty(flight)
        fprintf("No schedule met %.2f m within %g s total wait.\n",fleet.Threshold,fleet.MaxTotalDelay);
        break
    end
    fprintf("%s | departures [%g %g %g] s | arrivals [%.2f %.2f %.2f] s | finish %.2f s\n", ...
        stage,flight.Delays,flight.ArrivalTimes,max(flight.ArrivalTimes));
    disp(table(flight.Pairs,flight.PairMinimum,flight.PairClosestTime,flight.ConflictDuration, ...
        VariableNames=["Pair","Minimum_m","ClosestTime_s","BelowThreshold_s"]));
end
fleetFigure = showCoordinatedFlights(map3D,fleet);

%% Replay identical timing errors before and after adding motion limits
if ~isempty(fleet.After)
    acceleration = 2; % m/s^2 for both acceleration and braking
    turnRate = 60;    % degrees/s while stopped at each waypoint
    [timingTrials,limitedFleet,robustFleet] = runTimingTrials(fleetRoutes,fleet.After.Delays, ...
        separationThreshold,acceleration,turnRate,cruiseSpeed);
    fprintf("\nFixed departures | %d trials below %g m out of %d at constant speed, %d with motion limits.\n", ...
        nnz(timingTrials.LinearViolation),separationThreshold,height(timingTrials), ...
        nnz(timingTrials.LimitedViolation));
    fprintf("With motion limits the original nominal minimum is %.3f m.\n",limitedFleet.Original.Minimum);
    if isempty(limitedFleet.After)
        fprintf("No constrained schedule met the threshold within %g s total wait.\n",limitedFleet.MaxTotalDelay);
    else
        selected = limitedFleet.After;
        fprintf("Rescheduled [%g %g %g] s | nominal minimum %.3f m | finish %.2f s | %d/%d trials below %g m\n", ...
            selected.Delays,selected.Minimum,max(selected.ArrivalTimes), ...
            nnz(timingTrials.RetimedViolation),height(timingTrials),separationThreshold);
    end
    if isempty(robustFleet.After)
        fprintf("No schedule passed the uncertainty checks within %g s total wait.\n", ...
            robustFleet.MaxTotalDelay);
    else
        selected = robustFleet.After;
        fprintf("Uncertainty-aware [%g %g %g] s | nominal minimum %.3f m | finish %.2f s\n", ...
            selected.Delays,selected.Minimum,max(selected.ArrivalTimes));
        fprintf("Matched trials | %d/%d below %g m | worst %.3f m | median %.3f m | median finish %.2f s\n", ...
            nnz(timingTrials.RobustViolation),height(timingTrials),separationThreshold, ...
            min(timingTrials.RobustMin_m),median(timingTrials.RobustMin_m),median(timingTrials.RobustFinish_s));
        [windTrials,worstWindTrial] = runWindTrials(fleetRoutes,timingTrials, ...
            separationThreshold,acceleration,turnRate,sv);
        for model = ["Robust","Wind","Tracking","Combined"]
            distances = windTrials.(model+"Min_m");
            fprintf("%s | %d/%d below %g m | worst %.3f m | median %.3f m\n", ...
                model,nnz(distances<separationThreshold),height(windTrials), ...
                separationThreshold,min(distances),median(distances));
        end
        fprintf("Wind and tracking | %d trials sampled unknown cells | %d sampled occupied cells\n", ...
            nnz(any(windTrials.CombinedUnknown,2)),nnz(any(windTrials.CombinedOccupied,2)));
        windFigure = showWindTrials(windTrials,separationThreshold);
    end
    timingFigure = showTimingTrials(timingTrials,limitedFleet,robustFleet);
end

%% Check the tracking corridor on a second, independently scanned map
if ~isempty(fleet.After) && ~isempty(robustFleet.After)
    tracking = trackingExperiment(fleetRoutes,sv,timingTrials,windTrials, ...
        robustFleet,cruiseSpeed,acceleration,turnRate);
    comparison = tracking.Trials;
    fprintf("\nTracking margin %.1f m | unknown corridor cells %d to %d\n", ...
        tracking.Margin,tracking.Coverage.CorridorUnknownBefore,tracking.Coverage.CorridorUnknownAfter);
    fprintf("Map warnings | original %d | additional survey %d | revised routes %d of %d\n", ...
        nnz(any(comparison.OriginalInvalid,2)),nnz(any(comparison.SurveyOnlyInvalid,2)), ...
        nnz(any(comparison.RevisedInvalid,2)),height(comparison));
    fprintf("Revised flights | departures [%g %g %g] s | worst %.3f m | %d below %g m\n", ...
        tracking.Fleet.After.Delays,min(comparison.RevisedMin_m), ...
        nnz(comparison.RevisedViolation),separationThreshold);
    trackingFigure = showTrackingExperiment(fleetRoutes,tracking);

    %% Moving obstacle first reported during flight
    dynamic = dynamicObstacleExperiment(tracking,sv.StateSpace,sv.ValidationDistance);
    encounters = dynamic.Trials;
    fprintf("\nMoving crossing | %d/%d below %.1f m without replanning | %d holds | %d detours\n", ...
        nnz(encounters.Before_m<dynamic.Threshold),height(encounters),dynamic.Threshold, ...
        nnz(encounters.Action=="hold"),nnz(encounters.Action=="detour"));
    fprintf("Replanned | %d/%d passed | %d unresolved | worst separation %.3f m | median added time %.2f s\n", ...
        nnz(encounters.Passed),height(encounters),nnz(~encounters.Resolved), ...
        min(encounters.After_m),median(encounters.Finish_s-encounters.RevisedFinish_s,"omitnan"));
    if ~isempty(dynamic.Decision.After)
        dynamicFigure = showDynamicObstacle(dynamic);
    end

    %% Unexpected course changes, late detection and noisy reports
    uncertain = uncertainObstacleExperiment(tracking,dynamic,sv.StateSpace,sv.ValidationDistance);
    stress = uncertain.Trials;
    fprintf("\nDelayed detection | %d matched trials | %d passed with one report, %d with updates\n", ...
        height(stress),nnz(stress.SinglePassed),nnz(stress.UpdatedPassed));
    fprintf("Updates | %d late reports | %d exhausted waits | %d failed after a decision\n", ...
        nnz(stress.UpdatedAction=="late"),nnz(stress.UpdatedAction=="exhausted"), ...
        nnz(stress.UpdatedResolved & ~stress.UpdatedPassed));
    uncertaintyFigure = showUncertainObstacle(uncertain);
end
