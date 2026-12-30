function hits = routeWarnings(feed,route)
% Intersect observed horizontal disks with every straight leg, not just stops.
inside = false(height(feed),1);
for i = 1:size(route,1)-1
    d2 = segmentDistanceSquared(feed.Center_m,route(i,1:2),route(i+1,1:2));
    inside = inside | d2<=feed.Radius_m.^2;
end
hits = feed(inside,:);
end
