function result = resolveCrossingDelay(route1,route2,speed,threshold)
%RESOLVECROSSINGDELAY Schedule two straight ENU legs (start/end rows, metres).
% Vehicles hold their start before departure and their end after arrival.
arguments
    route1 (2,3) double {mustBeReal,mustBeFinite}
    route2 (2,3) double {mustBeReal,mustBeFinite}
    speed (1,1) double {mustBeFinite,mustBePositive}
    threshold (1,1) double {mustBeFinite,mustBePositive}
end
durations = [norm(diff(route1)), norm(diff(route2))] / speed;
if any(durations == 0)
    error("UAV:Crossing:ZeroLength","Each route must have distinct endpoints.")
end
result.Before = evaluate(0);
result.After = [];
% Once UAV 1 has arrived, any longer delay repeats the same relative
% positions, simply extending the hold between the two flights.
for delay = 0:ceil(durations(1))
    if delay == 0
        trial = result.Before;
    else
        trial = evaluate(delay);
    end
    if trial.Minimum >= threshold
        result.After = trial;
        return
    end
end

    function trial = evaluate(delay)
        arrivals = durations + [0 delay];
        knots = unique([0; delay; arrivals(:)]);
        delta = relativePosition(knots,delay);
        step = diff(delta,1,1);
        stepSquared = sum(step.^2,2);
        moving = stepSquared > 0;
        fraction = zeros(size(stepSquared));
        % Project the origin onto each relative-position segment and clamp
        % to its endpoints. This includes encounters during either hold.
        projection = -sum(delta(1:end-1,:).*step,2);
        fraction(moving) = min(1,max(0,projection(moving)./stepSquared(moving)));
        [minimum,index] = min(vecnorm(delta(1:end-1,:) + fraction.*step,2,2));
        closestTime = knots(index) + fraction(index)*(knots(index+1)-knots(index));
        % This grid is only for drawing the curve.
        t = unique([knots; closestTime; (0:0.1:knots(end))']);
        trial = struct("Delay",delay,"ArrivalTimes",arrivals,"Minimum",minimum, ...
            "ClosestTime",closestTime,"Time",t,"Separation",vecnorm(relativePosition(t,delay),2,2));
    end

    function delta = relativePosition(t,delay)
        p1 = route1(1,:) + min(1,t/durations(1)).*diff(route1);
        p2 = route2(1,:) + max(0,min(1,(t-delay)/durations(2))).*diff(route2);
        delta = p1-p2;
    end
end
