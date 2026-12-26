function allowed = allowedDepartureOffsets(routes,slow,fast,accel,jitter,threshold,budget)
%ALLOWEDDEPARTUREOFFSETS Check all whole-second relative departures by pair.
% Split straight legs into pieces up to 10 cm long. Enclose each piece
% in a ball and bound the whole time it could be occupied, including holds.
legs = cell(1,3);
for k = 1:3
    legs{k} = occupancyWindows(routes{k},slow.Profiles(k),fast.Profiles(k),accel,jitter);
end
offsets = (-budget:budget)';
allowed = true(numel(offsets),size(slow.Pairs,1));
for j = 1:size(slow.Pairs,1)
    for a = legs{slow.Pairs(j,1)}
        for b = legs{slow.Pairs(j,2)}
            % Skip well-separated leg boxes before comparing pieces.
            if norm(max(0,max(a.Lo-b.Hi,b.Lo-a.Hi))) >= threshold
                continue
            end
            dist2 = (a.Center(:,1)-b.Center(:,1)').^2 + ...
                (a.Center(:,2)-b.Center(:,2)').^2 + (a.Center(:,3)-b.Center(:,3)').^2;
            [ia,ib] = find(dist2 < (threshold+a.Radius+b.Radius)^2);
            if isempty(ia)
                continue
            end
            % If B launches d seconds after A, the windows can overlap
            % exactly when A.start - B.end <= d <= A.end - B.start.
            first = a.Start(ia(:))-b.Finish(ib(:));
            last = a.Finish(ia(:))-b.Start(ib(:));
            for idx = find(allowed(:,j))'
                allowed(idx,j) = ~any(first <= offsets(idx) & offsets(idx) <= last);
            end
        end
    end
end
end

function legs = occupancyWindows(route,slow,fast,accel,jitter)
lengths = vecnorm(diff(route),2,2);
leg = struct("Center",[],"Radius",[],"Lo",[],"Hi",[],"Start",[],"Finish",[]);
legs = repmat(leg,1,numel(lengths));
for i = 1:numel(lengths)
    len = lengths(i);
    n = ceil(len/0.1);
    edges = linspace(0,len,n+1)';
    fraction = ((1:n)'-0.5)/n;
    leg.Center = route(i,:)+fraction.*(route(i+1,:)-route(i,:));
    leg.Radius = len/(2*n);
    leg.Lo = min(route(i:i+1,:),[],1);
    leg.Hi = max(route(i:i+1,:),[],1);
    % A higher speed cap cannot delay reaching any point. The fastest
    % early launch enters first and the slowest late launch leaves last.
    leg.Start = passage(edges(1:end-1),len,fast,i,accel)-jitter;
    leg.Finish = passage(edges(2:end),len,slow,i,accel)+jitter;
    leg.Start(1) = fast.WaypointArrival(i)-jitter;
    leg.Finish(end) = slow.WaypointDeparture(i+1)+jitter;
    if i == 1
        leg.Start(1) = -Inf;
    end
    if i == numel(lengths)
        leg.Finish(end) = Inf;
    end
    legs(i) = leg;
end
end

function t = passage(x,len,p,i,accel)
% Invert the symmetric speed profile using distance to the nearer end.
start = p.WaypointDeparture(i);
finish = p.WaypointArrival(i+1);
peak = p.SpeedCap;
distance = min(x,len-x);
dt = sqrt(2*distance/accel);
cruise = distance > peak^2/(2*accel);
dt(cruise) = distance(cruise)/peak + peak/(2*accel);
t = start+dt;
t(x>len/2) = finish-dt(x>len/2);
end
