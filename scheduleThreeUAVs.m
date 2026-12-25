function result = scheduleThreeUAVs(routes,speed,threshold,maxTotalDelay)
%SCHEDULETHREEUAVS Minimize total whole-second wait, then fleet finish time.
arguments
    routes (1,3) cell
    speed (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    threshold (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    maxTotalDelay (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 15
end
result.Threshold = threshold;
result.MaxTotalDelay = maxTotalDelay;
result.Before = evaluateFlightSchedule(routes,[0 0 0],speed,threshold);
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
            trial = evaluateFlightSchedule(routes,delays,speed,threshold);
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
