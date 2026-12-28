function clear = peersClear(flight,k,start,required,finish)
% Each aircraft can drift toward the other after the maneuver begins.
t = vertcat(flight.Profiles.Time);
if nargin<5
    finish = max(t);
end
t = unique([start; t(t>start & t<finish); finish]);
[x,v,a] = statesAt(flight.Profiles(k),t);
clear = true;
for j = setdiff(1:numel(flight.Profiles),k)
    [y,w,b] = statesAt(flight.Profiles(j),t);
    if closestApproach(t,x-y,v-w,a-b) < required
        clear = false;
        return
    end
end
end
