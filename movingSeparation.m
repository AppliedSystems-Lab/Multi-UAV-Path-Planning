function encounter = movingSeparation(flight,obstacle,errors)
%MOVINGSEPARATION Continuous center distance while a moving track is active.
% Position is ENU at StartTime. Velocity is constant through EndTime.
arguments
    flight (1,1) struct
    obstacle (1,1) struct
    errors struct = struct([])
end
validateattributes(obstacle.Position,{'double'},{'size',[1 3],'real','finite'});
validateattributes(obstacle.Velocity,{'double'},{'size',[1 3],'real','finite'});
validateattributes(obstacle.StartTime,{'double'},{'scalar','finite','nonnegative'});
validateattributes(obstacle.EndTime,{'double'},{'scalar','finite','>',obstacle.StartTime});
start = obstacle.StartTime;
finish = min(obstacle.EndTime,max(flight.ArrivalTimes));
encounter.Minimum = Inf;
encounter.Time = NaN;
encounter.Vehicle = NaN;
if start > finish
    return
end
for k = 1:numel(flight.Profiles)
    p = flight.Profiles(k);
    if isempty(errors)
        t = p.Time;
    else
        t = [p.Time; errors(k).Time];
    end
    t = unique([start; t(t>start & t<finish); finish]);
    [x,v,a] = statesAt(p,t);
    if ~isempty(errors)
        [dx,dv,da] = statesAt(errors(k),t);
        x = x+dx(:,1:3)+dx(:,4:6);
        v = v+dv(:,1:3)+dv(:,4:6);
        a = a+da(:,1:3)+da(:,4:6);
    end
    relative = x-obstacle.Position-(t-start).*obstacle.Velocity;
    if isscalar(t)
        distance = norm(relative);
        time = t;
    else
        [distance,time] = closestApproach(t,relative,v-obstacle.Velocity,a);
    end
    if distance < encounter.Minimum
        encounter.Minimum = distance;
        encounter.Time = time;
        encounter.Vehicle = k;
    end
end
end
