function [actual,peak] = disruptedProfiles(shift,events)
% Score the hidden weather and sensor history after all decisions are fixed.
% Only the simulator knows which reference positions were inside a disk.
actual = shift.Profiles;
peak = zeros(size(actual));
events = events(ismember(events.Kind,["Wind","Position"]),:);
if isempty(events)
    return
end
% Keep 45 seconds for the damped error to settle after the last input.
t = (min(events.Start_s):0.1:max(events.End_s)+45)';
for k = 1:numel(actual)
    p = actual(k);
    ref = statesAt(p,t);
    forcing = zeros(size(ref));
    for j = 1:height(events)
        e = events(j,:);
        dt = t-e.Start_s;
        center = e.Center_m+dt.*e.Velocity_mps;
        inside = dt>=0 & t<e.End_s & ref(:,3)>shift.Aircraft.Home_m(k,3) & ...
            vecnorm(ref(:,1:2)-center,2,2)<=e.Radius_m;
        if e.Kind=="Wind"
            forcing(inside,2) = forcing(inside,2)-0.6*12; % 12 m/s south
        else
            forcing(inside,1) = forcing(inside,1)-2*7; % 7 m east measurement bias
        end
    end
    if ~any(forcing,'all')
        continue
    end
    [x,v,a] = trackingOffsets(t,forcing);
    peak(k) = max(vecnorm(x,2,2));
    assert(norm([x(end,:) v(end,:)])<1e-10)
    % The residual at the final clock tick is below numerical tolerance.
    x(end,:) = 0;
    v(end,:) = 0;
    a(end,:) = 0;
    keep = find(any(forcing,2),1):numel(t);
    offset = struct("Time",[0;t(keep)],"Position",[zeros(1,3);x(keep,:)], ...
        "Velocity",[zeros(1,3);v(keep,:)],"Acceleration",[zeros(1,3);a(keep,:)]);
    knots = unique([p.Time;offset.Time]);
    [pos,vel,acc] = statesAt(p,knots);
    [dx,dv,da] = statesAt(offset,knots);
    actual(k).Time = knots;
    actual(k).Position = pos+dx;
    actual(k).Velocity = vel+dv;
    actual(k).Acceleration = acc+da;
end
end
