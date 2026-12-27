function plan = replanMovingObstacle(routes,flight,validator,obstacle,threshold,margin,options)
%REPLANMOVINGOBSTACLE Decide at first detection using the reported track.
% Change at most one future leg. Never replace a segment already in progress.
arguments
    routes (1,:) cell
    flight (1,1) struct
    validator (1,1) validatorOccupancyMap3D
    obstacle (1,1) struct
    threshold (1,1) double {mustBePositive,mustBeFinite}
    margin (1,1) double {mustBeNonnegative,mustBeFinite}
    options.MaxWait (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 12
    options.Offsets (1,:) double {mustBePositive,mustBeFinite} = [12 20]
    options.LeadTime (1,1) double {mustBePositive,mustBeFinite} = 1
end
if numel(routes)~=numel(flight.Profiles) || any(flight.Hold)
    error("UAV:Replan:Input","Provide the original routes and their uninterrupted flight.")
end
before = movingSeparation(flight,obstacle);
plan = struct("Action","unchanged","Before",before,"After",flight, ...
    "Routes",{routes},"Waypoint",NaN,"Deadline",NaN,"Predicted",before);
if before.Minimum >= threshold+margin
    return
end
plan.Action = "unresolved";
plan.After = [];
plan.Predicted = [];
k = before.Vehicle;
p = flight.Profiles(k);
% The time available to compute and issue the new command ends at the
% scheduled stop. A late alert cannot retroactively change the inbound leg.
idx = find(p.WaypointArrival >= obstacle.StartTime+options.LeadTime & ...
    p.WaypointDeparture < before.Time,1,"last");
if isempty(idx) || idx >= size(routes{k},1)
    return
end
plan.Waypoint = idx;
plan.Deadline = p.WaypointArrival(idx);
caps = [flight.Profiles.SpeedCap];
best = Inf;
for wait = 1:options.MaxWait
    candidate = evaluateConstrainedSchedule(routes,flight.Delays,caps, ...
        flight.Acceleration,flight.TurnRate,Hold=[k idx wait]);
    if consider(candidate,routes,"hold")
        break
    end
end

% Try both sides of the threatened leg. The extra waypoint inherits the
% normal braking, turn and acceleration phases. Check both new segments.
route = routes{k};
leg = route(idx:idx+1,:);
side = cross([0 0 1],diff(leg));
if norm(side)==0
    side = [1 0 0];
end
side = side/norm(side);
for shift = [options.Offsets -options.Offsets]
    via = mean(leg,1)+shift*side;
    candidateRoutes = routes;
    candidateRoutes{k} = [route(1:idx,:); via; route(idx+1:end,:)];
    candidate = evaluateConstrainedSchedule(candidateRoutes,flight.Delays,caps, ...
        flight.Acceleration,flight.TurnRate);
    if candidate.ArrivalTimes(k) >= best
        continue
    end
    try
        trackingAwareRoute([leg(1,:); via; leg(2,:)],validator,margin,0);
    catch err
        if err.identifier == "UAV:Tracking:NoRoute"
            continue
        end
        rethrow(err)
    end
    consider(candidate,candidateRoutes,"detour");
end

    function accepted = consider(test,paths,action)
        % No future gust or sensor samples are available to the planner.
        predicted = movingSeparation(test,obstacle);
        accepted = predicted.Minimum >= threshold+margin && ...
            test.Minimum >= threshold && peersClear(test,k,plan.Deadline,threshold+2*margin);
        if accepted
            best = test.ArrivalTimes(k);
            plan.Action = action;
            plan.After = test;
            plan.Routes = paths;
            plan.Predicted = predicted;
        end
    end
end

function clear = peersClear(flight,k,start,required)
% Each aircraft can drift toward the other after the maneuver begins.
t = vertcat(flight.Profiles.Time);
t = unique([start; t(t>start)]);
[x,v,a] = statesAt(flight.Profiles(k),t);
clear = true;
for j = setdiff(1:numel(flight.Profiles),k)
    [y,w,b] = statesAt(flight.Profiles(j),t);
    if closestApproach(t,x-y,v-w,a-b) < required
        clear = false;
        return
    end
end
end
