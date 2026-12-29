function windows = corridorWindows(p,bounds)
%CORRIDORWINDOWS Clip every motion phase to an EN footprint, including
% stationary time. Return [segment entry exit] for each continuous visit.
% The altitude band is mandatory anywhere inside the footprint.
windows = zeros(0,3);
x = p.Position(1:end-1,:);
delta = diff(p.Position);
duration = diff(p.Time);
for id = 1:size(bounds,1)
    lo = bounds(id,1:2:5);
    hi = bounds(id,2:2:6);
    pads = p.Position([1 end],1:2);
    if any(all(pads>=lo(1:2) & pads<=hi(1:2),2))
        error("UAV:Corridor:Pad","Start and finish outside controlled segments.")
    end
    % Intersect distance fractions along this phase with both axis slabs.
    first = zeros(size(duration));
    last = ones(size(duration));
    for d = 1:2
        moving = delta(:,d)~=0;
        a = (lo(d)-x(moving,d))./delta(moving,d);
        b = (hi(d)-x(moving,d))./delta(moving,d);
        first(moving) = max(first(moving),min(a,b));
        last(moving) = min(last(moving),max(a,b));
        last(~moving & (x(:,d)<lo(d) | x(:,d)>hi(d))) = -1;
    end
    hit = find(first<=last);
    if isempty(hit)
        continue
    end
    fraction = [first(hit) last(hit)];
    z = x(hit,3)+fraction.*delta(hit,3);
    if any(z<lo(3) | z>hi(3),"all")
        error("UAV:Corridor:Altitude","Route leaves the altitude limits of segment %d.",id)
    end
    % buildMotionProfile uses ramps from rest, cruise and ramps to rest.
    % Distance fraction is quadratic on a ramp, linear during cruise.
    ramp = any(p.Acceleration(hit,:)~=0,2);
    up = ramp & all(p.Velocity(hit,:)==0,2);
    down = ramp & ~up;
    fraction(up,:) = sqrt(fraction(up,:));
    fraction(down,:) = 1-sqrt(1-fraction(down,:));
    t = p.Time(hit)+duration(hit).*fraction;
    % Merge adjoining phases, keeping separate visits to the same segment.
    start = [true;t(2:end,1)>t(1:end-1,2)+1e-10];
    stop = [start(2:end);true];
    windows = [windows;repmat(id,nnz(start),1) t(start,1) t(stop,2)]; %#ok<AGROW>
end
windows = sortrows(windows,2);
end
