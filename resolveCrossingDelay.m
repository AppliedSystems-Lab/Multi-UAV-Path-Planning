function result = resolveCrossingDelay(route1,route2,speed,threshold)
%RESOLVECROSSINGDELAY Keep UAV 1 on time and delay only UAV 2.
result.Threshold = threshold;
result.After = [];
result.Before = evaluateFlightSchedule({route1,route2},[0 0],speed,threshold);
trial = result.Before;
% After UAV 1 arrives, further delay only extends a stationary hold.
for delay = 0:ceil(result.Before.ArrivalTimes(1))
    if delay > 0
        trial = evaluateFlightSchedule({route1,route2},[0 delay],speed,threshold);
    end
    if trial.Minimum >= threshold
        result.After = trial;
        return
    end
end
end
