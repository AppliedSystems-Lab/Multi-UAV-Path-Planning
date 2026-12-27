function response = respondToAlert(flight,k,reports,events,validator,threshold,margin,options)
%RESPONDTOALERT Brake once, then resume or bypass the threatened crossing.
% Use only the first warning and observations delivered by that instant.
arguments
    flight (1,1) struct
    k (1,1) double {mustBeInteger,mustBePositive}
    reports table
    events table
    validator (1,1) validatorOccupancyMap3D
    threshold (1,1) double {mustBePositive,mustBeFinite}
    margin (1,1) double {mustBeNonnegative,mustBeFinite}
    options.CommandDelay (1,1) double {mustBePositive,mustBeFinite} = 0.5
    options.MaxWait (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 12
end
response = struct("Action","unchanged","Reason","clear","Flight",flight, ...
    "Resolved",true,"Alert_s",NaN,"Command_s",NaN,"Stop_s",NaN, ...
    "Lead_s",NaN,"Budget_s",NaN,"Planning_s",0,"PredictedMin_m",NaN);
first = find(events.Alert,1);
if isempty(first)
    return
end
timer = tic;
now = events.Received_s(first);
command = now+options.CommandDelay;
response.Alert_s = now;
response.Command_s = command;
response.Lead_s = events.Lead_s(first);
response.Budget_s = min(response.Lead_s,options.CommandDelay);
response.Action = "unresolved";
response.Resolved = false;
if options.CommandDelay>=response.Lead_s || command>=flight.ArrivalTimes(k)
    response.Reason = "insufficient warning";
    response.Planning_s = toc(timer);
    return
end
available = sortrows(reports(reports.Received_s<=now,:),["Received_s","Sample_s"]);
estimate = forecastObstacle(available,now);
p = flight.Profiles(k);
[x,v] = statesAt(p,command);
brake = norm(v)/flight.Acceleration;
stop = x+0.5*brake*v;
response.Stop_s = command+brake;
goal = p.Position(end,:);
if norm(goal-stop)<1e-8
    % Already on the final braking ramp. The shortest stop is at the goal.
    response.Reason = "already braking to destination";
    response.Planning_s = toc(timer);
    return
end

% Each bypass starts from rest and rejoins at the delivery point.
paths = {[stop;goal]};
side = cross([0 0 1],goal-stop);
if norm(side)>0
    side = side/norm(side);
    for offset = [12 -12 20 -20]
        paths{end+1} = [stop;(stop+goal)/2+offset*side;goal]; %#ok<AGROW>
    end
end
best = Inf;
reasons = ["map","obstacle","peer"];
rejected = false(size(reasons));
for j = 1:numel(paths)
    route = paths{j};
    corridor = route;
    if brake>0
        corridor = [x;route];
    end
    try
        trackingAwareRoute(corridor,validator,margin,0);
    catch err
        if err.identifier~="UAV:Tracking:NoRoute"
            rethrow(err)
        end
        rejected(1) = true;
        continue
    end
    % Search whole-second holds for the straight restart. The two-leg
    % bypass already adds a stop and turn, so try it without extra delay.
    for wait = 0:options.MaxWait*(j==1)
        candidate = flight;
        revised = spliceStop(p,command,x,v,brake,route,wait,flight.Acceleration,flight.TurnRate);
        if revised.Time(end)>=best
            break
        end
        candidate.Profiles(k) = revised;
        candidate.ArrivalTimes(k) = revised.Time(end);
        prediction = movingSeparation(candidate,estimate);
        if prediction.Minimum<threshold+margin
            rejected(2) = true;
            continue
        end
        if ~peersClear(candidate,k,now,threshold+2*margin)
            rejected(3) = true;
            continue
        end
        best = revised.Time(end);
        profiles = candidate.Profiles;
        bestMinimum = prediction.Minimum;
        action = "brake";
        if j>1
            action = "divert";
        end
        break
    end
end
if isfinite(best)
    chosen = assembleFlight(profiles,flight.Delays,flight.Acceleration,flight.TurnRate,flight.Hold);
else
    response.Reason = strjoin(reasons(rejected),", ");
end
response.Planning_s = toc(timer);
if response.Planning_s>=response.Budget_s
    response.Reason = "deadline missed";
elseif isfinite(best)
    response.Action = action;
    response.Flight = chosen;
    response.PredictedMin_m = bestMinimum;
    response.Reason = "accepted";
    response.Resolved = true;
end
end

function out = spliceStop(p,command,x,v,brake,route,wait,accel,turnRate)
% Preserve all earlier polynomial phases. Insert a braking ramp from the
% instantaneous velocity, a stationary turn and a new rest-to-rest profile.
stopTime = command+brake;
out = p;
keep = p.Time<command;
prior = p.WaypointDeparture<command;
arrival = stopTime;
ready = stopTime;
heading = v;
if brake==0
    % Finish any turn already under way before turning to a new heading.
    index = find(p.WaypointDeparture>=command,1);
    arrival = p.WaypointArrival(index);
    ready = p.WaypointDeparture(index);
    [~,~,heading] = statesAt(p,ready);
end
direction = route(2,:)-route(1,:);
turn = atan2d(norm(cross(heading,direction)),dot(heading,direction))/turnRate;
depart = ready+turn+wait;
tail = buildMotionProfile(route,0,p.SpeedCap,accel,turnRate,0,0);
t = zeros(0,1);
position = zeros(0,3);
velocity = position;
acceleration = position;
if brake>0
    t = command;
    position = x;
    velocity = v;
    acceleration = -v/brake;
end
if depart>stopTime
    t(end+1,1) = stopTime;
    position(end+1,:) = route(1,:);
    velocity(end+1,:) = 0;
    acceleration(end+1,:) = 0;
end
out.Time = [p.Time(keep); t; depart+tail.Time];
out.Position = [p.Position(keep,:); position; tail.Position];
out.Velocity = [p.Velocity(keep,:); velocity; tail.Velocity];
out.Acceleration = [p.Acceleration(keep,:); acceleration; tail.Acceleration];
out.WaypointArrival = [p.WaypointArrival(prior); arrival; depart+tail.WaypointArrival(2:end)];
out.WaypointDeparture = [p.WaypointDeparture(prior); depart+tail.WaypointDeparture];
end
