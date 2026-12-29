function airspace = flightCorridors(sv,bounds,options)
%FLIGHTCORRIDORS Define controlled ENU segments on an inflated occupancy map.
% Rows are [west east south north minUp maxUp] in metres. A segment's row
% number is its ID. Closures_s rows are [ID start end] in absolute seconds.
% Exclusive=false keeps closures and physical checks for the control run.
arguments
    sv (1,1) validatorOccupancyMap3D
    bounds (:,6) double {mustBeNonempty,mustBeFinite,mustBeReal}
    options.Closures_s (:,3) double {mustBeNonnegative,mustBeReal,mustBeFinite} = zeros(0,3)
    options.MaxWait_s (1,1) double {mustBeNonnegative,mustBeInteger,mustBeFinite} = 120
    options.Margin_m (1,1) double {mustBeNonnegative,mustBeFinite} = 0
    options.Exclusive (1,1) logical = true
end
limits = sv.StateSpace.StateBounds(1:3,:);
lo = bounds(:,1:2:5);
hi = bounds(:,2:2:6);
if any(lo>=hi | lo<limits(:,1)' | hi>limits(:,2)',"all")
    error("UAV:Corridor:Bounds","Use ordered ENU limits inside the map.")
end
c = options.Closures_s;
if any(c(:,1)<1 | c(:,1)>size(bounds,1) | mod(c(:,1),1)~=0 | c(:,2)>=c(:,3))
    error("UAV:Corridor:Closure","Use a segment ID and an increasing closure interval.")
end
airspace = options;
airspace.Bounds = bounds;
airspace.Validator = sv;
end
