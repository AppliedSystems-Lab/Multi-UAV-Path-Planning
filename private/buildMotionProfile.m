function p = buildMotionProfile(route,delay,speed,accel,turnRate,waypoint,wait)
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
% Fleet plans use one speed and one optional hold. Delivery missions can
% use a different cap per leg and add service time at multiple stops.
if isscalar(speed)
    speed = repmat(speed,n,1);
end
assert(numel(speed)==n && numel(waypoint)==numel(wait),"UAV:Motion:Inputs", ...
    "Supply a speed per leg and a duration per hold.")
duration = zeros(4*n+1,1);
position = zeros(4*n+2,3);
velocity = zeros(size(position));
acceleration = zeros(size(position));
duration(1) = delay;
position(1,:) = route(1,:);
for i = 1:n
    d = directions(i,:);
    % A short leg reaches its peak at the midpoint and has no cruise.
    peak = min(speed(i),sqrt(accel*lengths(i)));
    ramp = peak/accel;
    offset = 0.5*peak*ramp*d;
    cruise = max(0,lengths(i)-speed(i)^2/accel)/speed(i);
    turn = 0;
    if i < n
        next = directions(i+1,:);
        turn = atan2d(norm(cross(d,next)),dot(d,next))/turnRate;
        turn = turn+sum(wait(waypoint==i+1));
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
p.SpeedCap = max(speed);
p.WaypointArrival = [0; times(5:4:end)];
p.WaypointDeparture = times(2:4:end);
keep = [diff(times)>0; true];
p.Time = times(keep);
p.Position = position(keep,:);
p.Velocity = velocity(keep,:);
p.Acceleration = acceleration(keep,:);
end
