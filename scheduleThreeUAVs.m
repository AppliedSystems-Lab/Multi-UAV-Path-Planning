function result = scheduleThreeUAVs(routes,speed,threshold,maxTotalDelay,options)
%SCHEDULETHREEUAVS Minimize total whole-second wait, then fleet finish time.
% Set both Acceleration (m/s^2) and TurnRate (degrees/s) for stop-and-turn flights.
arguments
    routes (1,3) cell
    speed (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    threshold (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    maxTotalDelay (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 15
    options.Acceleration (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    options.TurnRate (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
end
if xor(isfield(options,"Acceleration"),isfield(options,"TurnRate"))
    error("UAV:Schedule:Limits","Specify both Acceleration and TurnRate.")
end
if isfield(options,"Acceleration")
    evaluate = @(d) evaluateConstrainedSchedule(routes,d,speed,options.Acceleration,options.TurnRate);
else
    evaluate = @(d) evaluateFlightSchedule(routes,d,speed,threshold);
end
result.Threshold = threshold;
result.MaxTotalDelay = maxTotalDelay;
result.Before = evaluate([0 0 0]);
result.After = [];
if result.Before.Minimum >= threshold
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
