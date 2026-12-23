function result = resolveCrossingDelay(route1,route2,speed,threshold)
%RESOLVECROSSINGDELAY Schedule two piecewise linear ENU routes (metres).
% Vehicles hold their start before departure and their end after arrival.
% ConflictDuration counts seconds strictly below the threshold.
arguments
    route1 (:,3) double {mustBeReal,mustBeFinite}
    route2 (:,3) double {mustBeReal,mustBeFinite}
    speed (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    threshold (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
end
times1 = waypointTimes(route1,speed);
times2 = waypointTimes(route2,speed);
result.Threshold = threshold;
result.After = [];
% Once UAV 1 has arrived, any longer delay repeats the same relative
% positions, simply extending the hold between the two flights.
for delay = 0:ceil(times1(end))
    % The relative velocity is constant until either vehicle turns or stops.
    knots = unique([times1; times2+delay]);
    p1 = interp1(times1,route1,min(knots,times1(end)));
    p2 = interp1(times2+delay,route2,max(delay,min(knots,times2(end)+delay)));
    [minimum,closestTime,duration] = measureConflict(knots,p1-p2,threshold);
    if delay > 0 && minimum < threshold
        continue
    end
    % Sample only the baseline and accepted schedule for plotting/playback.
    t = unique([knots; closestTime; (0:0.1:knots(end))']);
    positions1 = interp1(knots,p1,t);
    positions2 = interp1(knots,p2,t);
    trial = struct("Delay",delay,"ArrivalTimes",[times1(end), times2(end)+delay], ...
        "Minimum",minimum,"ClosestTime",closestTime,"ConflictDuration",duration, ...
        "Time",t,"Position1",positions1,"Position2",positions2, ...
        "Separation",vecnorm(positions1-positions2,2,2));
    if delay == 0
        result.Before = trial;
    end
    if minimum >= threshold
        result.After = trial;
        return
    end
end
end

function times = waypointTimes(route,speed)
lengths = vecnorm(diff(route,1,1),2,2);
if isempty(lengths) || any(lengths == 0)
    error("UAV:Crossing:ZeroLength","Each route needs at least one leg and distinct consecutive points.")
end
times = [0; cumsum(lengths/speed)];
end

function [minimum,closestTime,duration] = measureConflict(knots,delta,threshold)
% On each interval the relative position is r + u*step, 0 <= u <= 1.
r = delta(1:end-1,:);
step = diff(delta,1,1);
stepSquared = sum(step.^2,2);
moving = stepSquared > 0;
projection = zeros(size(stepSquared));
projection(moving) = -sum(r(moving,:).*step(moving,:),2)./stepSquared(moving);
fraction = min(1,max(0,projection));
distance = vecnorm(r + fraction.*step,2,2);
[minimum,index] = min(distance);
dt = diff(knots);
closestTime = knots(index) + fraction(index)*dt(index);

% Intersect the line with the separation sphere and clip to the interval.
% Identical velocities keep their initial separation for the full interval.
inside = distance < threshold;
duration = sum(dt(inside & ~moving));
active = inside & moving;
if ~any(active)
    return
end
center = projection(active);
offset = r(active,:) + center.*step(active,:);
halfWidth = sqrt(max(0,threshold^2-sum(offset.^2,2))./stepSquared(active));
span = min(1,center+halfWidth) - max(0,center-halfWidth);
duration = duration + sum(dt(active).*max(0,span));
end
