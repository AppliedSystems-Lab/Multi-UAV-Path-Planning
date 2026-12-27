function clear = peersClear(flight,k,start,required)
% Each aircraft can drift toward the other after the maneuver begins.
t = vertcat(flight.Profiles.Time);
t = unique([start; t(t>start)]);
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
