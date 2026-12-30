function [gap,when] = daySeparation(profiles,step)
%DAYSEPARATION Continuous minima for all overlapping departure offsets.
% Index by earlier route, later route and 1 + delay in launch slots.
% Only compare the common booked interval. Idle UAVs are in hub storage.
n = numel(profiles);
last = arrayfun(@(p) p.Time(end),profiles);
gap = inf(n,n,1+floor(max(last)/step));
when = nan(size(gap));
for i = 1:n
    p = profiles(i);
    for j = 1:n
        q = profiles(j);
        for k = 1:1+floor(last(i)/step)
            delay = (k-1)*step;
            finish = min(last(i),delay+last(j));
            knots = [p.Time;delay+q.Time];
            t = unique([delay;knots(knots>delay & knots<finish);finish]);
            [x,v,a] = statesAt(p,t);
            [y,w,b] = statesAt(q,t-delay);
            [gap(i,j,k),when(i,j,k)] = closestApproach(t,x-y,v-w,a-b);
        end
    end
end
end
