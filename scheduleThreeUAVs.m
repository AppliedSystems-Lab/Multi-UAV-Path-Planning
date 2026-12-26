function result = scheduleThreeUAVs(routes,speed,threshold,maxTotalDelay,options)
%SCHEDULETHREEUAVS Minimize total whole-second wait, then fleet finish time.
% Set both Acceleration (m/s^2) and TurnRate (degrees/s) for stop-and-turn flights.
% DepartureError (s) and SpeedError (m/s) are symmetric per-UAV bounds.
arguments
    routes (1,3) cell
    speed (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    threshold (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    maxTotalDelay (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 15
    options.Acceleration (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    options.TurnRate (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    options.DepartureError (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative} = 0
    options.SpeedError (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative} = 0
end
if xor(isfield(options,"Acceleration"),isfield(options,"TurnRate"))
    error("UAV:Schedule:Limits","Specify both Acceleration and TurnRate.")
end
bounded = options.DepartureError > 0 || options.SpeedError > 0;
if bounded && (~isfield(options,"Acceleration") || options.SpeedError >= speed)
    error("UAV:Schedule:Uncertainty","Set both motion limits and keep the minimum speed positive.")
end
if isfield(options,"Acceleration")
    constrained = @(d,s) evaluateConstrainedSchedule(routes,d,s,options.Acceleration,options.TurnRate);
    evaluate = @(d) constrained(d,speed);
else
    evaluate = @(d) evaluateFlightSchedule(routes,d,speed,threshold);
end
result.Threshold = threshold;
result.MaxTotalDelay = maxTotalDelay;
result.Before = evaluate([0 0 0]);
result.After = [];
if bounded
    slow = constrained([0 0 0],speed-options.SpeedError);
    fast = constrained([0 0 0],speed+options.SpeedError);
    allowed = allowedDepartureOffsets(routes,slow,fast,options.Acceleration, ...
        options.DepartureError,threshold,maxTotalDelay);
    result.DepartureError = options.DepartureError;
    result.SpeedError = options.SpeedError;
end
if result.Before.Minimum >= threshold && (~bounded || all(allowed(maxTotalDelay+1,:)))
    result.After = result.Before;
    return
end

% A common delay for all vehicles changes no relative motion. Consider
% only schedules in which at least one drone leaves immediately.
for total = 1:maxTotalDelay
    bestFinish = Inf;
    for first = 0:total
        for second = 0:total-first
            delays = [first second total-first-second];
            if all(delays > 0)
                continue
            end
            if bounded
                pairs = result.Before.Pairs;
                offsets = delays(pairs(:,2))-delays(pairs(:,1));
                idx = sub2ind(size(allowed),maxTotalDelay+1+offsets,1:size(pairs,1));
                if ~all(allowed(idx))
                    continue
                end
            end
            trial = evaluate(delays);
            finish = max(trial.ArrivalTimes);
            if trial.Minimum >= threshold && finish < bestFinish
                result.After = trial;
                bestFinish = finish;
            end
        end
    end
    if ~isempty(result.After)
        return
    end
end
end
