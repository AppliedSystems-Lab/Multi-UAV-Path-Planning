function flight = evaluateConstrainedSchedule(routes,delays,speed,acceleration,turnRate,options)
%EVALUATECONSTRAINEDSCHEDULE Stop at each waypoint and turn in place.
% Speed is a cap (m/s), acceleration applies to both ramps (m/s^2) and
% turnRate limits the change of 3-D travel direction (degrees/s).
% Hold = [UAV, interior waypoint, seconds] extends a scheduled stop.
arguments
    routes (1,:) cell
    delays (1,:) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    speed (1,:) double {mustBeReal,mustBeFinite,mustBePositive}
    acceleration (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    turnRate (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    options.Hold (1,3) double {mustBeReal,mustBeFinite,mustBeNonnegative} = [0 0 0]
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
holdAt = options.Hold;
if any(holdAt) && (any(mod(holdAt(1:2),1)~=0) || holdAt(1)<1 || holdAt(1)>count || ...
        holdAt(2)<2 || holdAt(2)>=size(routes{holdAt(1)},1))
    error("UAV:Schedule:Hold","Specify a UAV and an interior waypoint for the hold.")
end
profiles = arrayfun(@(k) buildMotionProfile(routes{k},delays(k),speed(k), ...
    acceleration,turnRate,holdAt(2),holdAt(3)*(holdAt(1)==k)),1:count);
flight = assembleFlight(profiles,delays,acceleration,turnRate,holdAt);
end
