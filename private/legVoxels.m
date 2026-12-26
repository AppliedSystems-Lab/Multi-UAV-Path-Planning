function [centers,status,radius] = legVoxels(map,a,b,margin)
%LEGVOXELS Include every voxel that could touch a swept sphere along AB.
% Test centers with an extra half voxel diagonal to include corner contact.
res = map.Resolution;
radius = margin+sqrt(3)/(2*res);
lo = floor((min(a,b)-radius)*res);
hi = floor((max(a,b)+radius)*res);
[x,y,z] = ndgrid(lo(1):hi(1),lo(2):hi(2),lo(3):hi(3));
centers = ([x(:) y(:) z(:)]+0.5)/res;
centers = centers(segmentDistanceSquared(centers,a,b)<=radius^2,:);
status = checkOccupancy(map,centers);
end
