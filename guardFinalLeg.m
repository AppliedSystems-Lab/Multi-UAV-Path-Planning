function plan = guardFinalLeg(routes,flight,k,reports,threshold,margin,validator,options)
%GUARDFINALLEG Review a crossing before leaving an existing waypoint stop.
% Recheck once per second while waiting. The flight before this stop is fixed.
arguments
    routes (1,:) cell
    flight (1,1) struct
    k (1,1) double {mustBePositive,mustBeInteger}
    reports table
    threshold (1,1) double {mustBePositive,mustBeFinite}
    margin (1,1) double {mustBeNonnegative,mustBeFinite}
    validator (1,1) validatorOccupancyMap3D
    options.MaxWait (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 12
    options.PositionStd (1,1) double {mustBeNonnegative,mustBeFinite} = 1
    options.VelocityStd (1,1) double {mustBeNonnegative,mustBeFinite} = 0.3
end
idx = size(routes{k},1)-1;
if idx<2 || any(flight.Hold)
    error("UAV:Guard:Stop","An uninterrupted flight with an interior stop is required.")
end
depart = flight.Profiles(k).WaypointDeparture(idx);
plan = struct("Action","late","Flight",flight,"Resolved",false,"Wait",0, ...
    "Updates",0,"DecisionTime",depart-1,"LastSample",NaN);
caps = [flight.Profiles.SpeedCap];
% A new direction must be chosen before the turn starts. A hold can
% still be extended once the incoming leg has been completed.
turnDeadline = flight.Profiles(k).WaypointArrival(idx)-1;
if any(reports.Received_s<=turnDeadline)
    [estimate,last] = forecast(reports,turnDeadline);
    plan.Updates = 1;
    horizon = flight.ArrivalTimes(k)-last;
    buffer = 2*hypot(options.PositionStd,options.VelocityStd*horizon);
    bypass = replanMovingObstacle(routes,flight,validator,estimate,threshold,margin, ...
        MaxWait=0,SensorBuffer=buffer);
    if bypass.Action=="detour" && bypass.Before.Vehicle==k && bypass.Waypoint==idx && ...
            headingCheck(bypass.After,estimate,threshold+margin)
        plan.Action = "detour";
        plan.Flight = bypass.After;
        plan.Resolved = true;
        plan.DecisionTime = turnDeadline;
        plan.LastSample = last;
        return
    end
end
for wait = 0:options.MaxWait
    now = depart+wait-1;
    % Only measurements delivered by this decision time are observable.
    if ~any(reports.Received_s<=now)
        return
    end
    if wait>0
        plan.Flight = evaluateConstrainedSchedule(routes,flight.Delays,caps, ...
            flight.Acceleration,flight.TurnRate,Hold=[k idx wait]);
    end
    plan.Wait = wait;
    plan.DecisionTime = now;
    plan.Updates = plan.Updates+1;
    [estimate,plan.LastSample] = forecast(reports,now);
    prediction = movingSeparation(plan.Flight,estimate);
    % A heuristic buffer for noisy position and extrapolated velocity.
    % It cannot bound an unreported change in heading.
    horizon = prediction.Time-plan.LastSample;
    buffer = 2*hypot(options.PositionStd,options.VelocityStd*horizon);
    if prediction.Minimum >= threshold+margin+buffer && headingCheck(plan.Flight,estimate,threshold+margin) && ...
            peersClear(plan.Flight,k,depart,threshold+2*margin)
        plan.Action = "release";
        if wait>0
            plan.Action = "hold";
        end
        plan.Resolved = true;
        return
    end
end
% Try the same bypasses again from rest, with the most recent report.
% The time already spent turning and waiting cannot be recovered.
backup = delayedBypass(routes,k,plan.Flight,estimate,validator,threshold,margin,buffer);
if ~isempty(backup)
    plan.Action = "hold-detour";
    plan.Flight = backup;
    plan.Resolved = true;
    return
end
% The final candidate is retained for diagnostic replay only.
plan.Action = "exhausted";
end

function ok = headingCheck(flight,estimate,required)
% Screen two possible heading changes. This is a stress check, not a bound.
ok = true;
for angle = [-30 30]
    track = estimate;
    rotation = [cosd(angle) sind(angle); -sind(angle) cosd(angle)];
    track.Velocity(1:2) = estimate.Velocity(1:2)*rotation;
    encounter = movingSeparation(flight,track);
    if encounter.Minimum < required
        ok = false;
        return
    end
end
end

function best = delayedBypass(routes,k,held,estimate,validator,threshold,margin,buffer)
best = [];
route = routes{k};
idx = size(route,1)-1;
a = route(idx,:);
b = route(end,:);
side = cross([0 0 1],b-a);
if norm(side)==0
    return
end
depart = held.Profiles(k).WaypointDeparture(idx);
for shift = [12 -12 20 -20]
    via = (a+b)/2+shift*side/norm(side);
    % Account for the original turn, then a second turn to the bypass.
    % The route builder already charges for a direct turn to the bypass.
    incoming = a-route(idx-1,:);
    angle = @(u,v) atan2d(norm(cross(u,v)),dot(u,v));
    extra = angle(incoming,b-a)+angle(b-a,via-a)-angle(incoming,via-a);
    wait = held.Hold(3)+max(0,extra)/held.TurnRate;
    paths = routes;
    paths{k} = [route(1:idx,:); via; b];
    test = evaluateConstrainedSchedule(paths,held.Delays,[held.Profiles.SpeedCap], ...
        held.Acceleration,held.TurnRate,Hold=[k idx wait]);
    prediction = movingSeparation(test,estimate);
    if prediction.Minimum<threshold+margin+buffer || ~headingCheck(test,estimate,threshold+margin) || ...
            test.Minimum<threshold || ~peersClear(test,k,depart,threshold+2*margin)
        continue
    end
    try
        trackingAwareRoute([a; via; b],validator,margin,0);
    catch err
        if err.identifier=="UAV:Tracking:NoRoute"
            continue
        end
        rethrow(err)
    end
    best = test;
    return
end
end

function [estimate,last] = forecast(reports,now)
recent = find(reports.Received_s<=now,4,"last");
last = reports.Sample_s(recent(end));
ages = now-reports.Sample_s(recent);
velocities = reports.Velocity_mps(recent,:);
estimate = struct("StartTime",now,"EndTime",Inf, ...
    "Position",mean(reports.Position_m(recent,:)+ages.*velocities,1), ...
    "Velocity",mean(velocities,1));
end
