function flight = evaluateConstrainedSchedule(routes,delays,speed,acceleration,turnRate)
%EVALUATECONSTRAINEDSCHEDULE Stop at each waypoint and turn in place.
% Speed is a cap (m/s), acceleration applies to both ramps (m/s^2) and
% turnRate limits the change of 3-D travel direction (degrees/s).
arguments
    routes (1,:) cell
    delays (1,:) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    speed (1,:) double {mustBeReal,mustBeFinite,mustBePositive}
    acceleration (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    turnRate (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
end
count = numel(routes);
if count < 2 || numel(delays) ~= count
    error("UAV:Schedule:Inputs","Provide at least two routes and one delay per vehicle.")
end
if isscalar(speed)
    speed = repmat(speed,1,count);
elseif numel(speed) ~= count
    error("UAV:Schedule:Speed","Provide one speed or one per vehicle.")
end
profiles = arrayfun(@(k) buildProfile(routes{k},delays(k),speed(k), ...
    acceleration,turnRate),1:count);
% On the shared time intervals each vehicle has constant acceleration.
knots = unique(vertcat(profiles.Time));
[x,v,a] = arrayfun(@(p) statesAt(p,knots),profiles,UniformOutput=false);
pairs = nchoosek(1:count,2);
minima = zeros(size(pairs,1),1);
closest = zeros(size(minima));
for j = 1:size(pairs,1)
    first = pairs(j,1);
    second = pairs(j,2);
    [minima(j),closest(j)] = closestApproach(knots,x{first}-x{second}, ...
        v{first}-v{second},a{first}-a{second});
end
flight.Profiles = profiles;
flight.Delays = delays;
flight.ArrivalTimes = arrayfun(@(p) p.Time(end),profiles);
flight.Pairs = pairs;
flight.PairMinimum = minima;
flight.PairClosestTime = closest;
[flight.Minimum,index] = min(minima);
flight.ClosestTime = closest(index);
% Playback includes the exact minima even when they fall between frames.
flight.Time = unique([knots; closest; (0:0.1:knots(end))']);
flight.Positions = arrayfun(@(p) statesAt(p,flight.Time),profiles,UniformOutput=false);
flight.Separation = inf(size(flight.Time));
for j = 1:size(pairs,1)
    delta = flight.Positions{pairs(j,1)} - flight.Positions{pairs(j,2)};
    flight.Separation = min(flight.Separation,vecnorm(delta,2,2));
end
end

function [x,v,a] = statesAt(p,t)
idx = discretize(t,[p.Time; Inf]);
dt = t-p.Time(idx);
a = p.Acceleration(idx,:);
v = p.Velocity(idx,:)+dt.*a;
x = p.Position(idx,:)+dt.*(p.Velocity(idx,:)+0.5*dt.*a);
end

function p = buildProfile(route,delay,speed,accel,turnRate)
validateattributes(route,{'double'},{'real','finite','2d','ncols',3});
legs = diff(route,1,1);
lengths = vecnorm(legs,2,2);
if isempty(lengths) || any(lengths == 0)
    error("UAV:Crossing:ZeroLength","Each route needs distinct consecutive waypoints.")
end
directions = legs./lengths;
% Each row is the initial state of a phase. The first and last holds
% keep the UAV at its endpoint while other vehicles are in motion.
n = numel(lengths);
duration = zeros(4*n+1,1);
position = zeros(4*n+2,3);
velocity = zeros(size(position));
acceleration = zeros(size(position));
duration(1) = delay;
position(1,:) = route(1,:);
for i = 1:n
    d = directions(i,:);
    % A short leg reaches its peak at the midpoint and has no cruise.
    peak = min(speed,sqrt(accel*lengths(i)));
    ramp = peak/accel;
    offset = 0.5*peak*ramp*d;
    cruise = max(0,lengths(i)-speed^2/accel)/speed;
    turn = 0;
    if i < n
        next = directions(i+1,:);
        turn = atan2d(norm(cross(d,next)),dot(d,next))/turnRate;
    end
    j = 2+4*(i-1);
    duration(j:j+3) = [ramp; cruise; ramp; turn];
    position(j:j+3,:) = [route(i,:); route(i,:)+offset; ...
        route(i+1,:)-offset; route(i+1,:)];
    velocity(j+1:j+2,:) = [peak*d; peak*d];
    acceleration(j,:) = accel*d;
    acceleration(j+2,:) = -accel*d;
end
position(end,:) = route(end,:);
times = [0; cumsum(duration)];
% Preserve timing at each waypoint even when a cruise or turn is skipped.
p.SpeedCap = speed;
p.WaypointArrival = [0; times(5:4:end)];
p.WaypointDeparture = times(2:4:end);
keep = [diff(times)>0; true];
p.Time = times(keep);
p.Position = position(keep,:);
p.Velocity = velocity(keep,:);
p.Acceleration = acceleration(keep,:);
end

function [minimum,time] = closestApproach(knots,x,v,a)
% Include all phase boundaries. For fractional time u in (0,1), find
% stationary points of ||r + b*u + c*u^2||^2 from its cubic derivative.
[minimum,idx] = min(vecnorm(x,2,2));
time = knots(idx);
dt = diff(knots);
r = x(1:end-1,:);
b = v(1:end-1,:).*dt;
c = 0.5*a(1:end-1,:).*dt.^2;
coeff = [2*sum(c.^2,2), 3*sum(b.*c,2), ...
    sum(b.^2+2*r.*c,2), sum(r.*b,2)];
for i = 1:numel(dt)
    if coeff(i,1) == 0
        if coeff(i,3) == 0
            continue
        end
        u = -coeff(i,4)/coeff(i,3);
    else
        u = roots(coeff(i,:));
        u = real(u(abs(imag(u)) < 1e-9));
    end
    u = u(u>0 & u<1);
    if isempty(u)
        continue
    end
    [distance,j] = min(vecnorm(r(i,:)+u.*(b(i,:)+u.*c(i,:)),2,2));
    t = knots(i)+u(j)*dt(i);
    if distance < minimum || (distance == minimum && t < time)
        minimum = distance;
        time = t;
    end
end
end
