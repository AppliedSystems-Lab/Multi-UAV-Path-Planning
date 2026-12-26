function d2 = segmentDistanceSquared(points,a,b)
%SEGMENTDISTANCESQUARED Squared distance to a finite 3D segment.
leg = b-a;
delta = points-a;
u = min(1,max(0,(delta*leg')/dot(leg,leg)));
d2 = sum((delta-u.*leg).^2,2);
end
