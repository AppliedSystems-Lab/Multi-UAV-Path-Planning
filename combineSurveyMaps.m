function [combined,coverage] = combineSurveyMaps(original,extra,bounds)
%COMBINESURVEYMAPS Merge two inflated surveys on the same ENU voxel grid.
% Occupied takes priority. A free observation can fill an unknown cell,
% but cannot erase an obstacle. Keep the two source maps unchanged.
arguments
    original (1,1) occupancyMap3D
    extra (1,1) occupancyMap3D
    bounds (3,2) double {mustBeReal,mustBeFinite}
end
res = original.Resolution;
if res ~= extra.Resolution || any(bounds(:,1)>=bounds(:,2))
    error("UAV:Survey:Grid","Use matching map resolutions and increasing ENU bounds.")
end
combined = copy(original);
lo = floor(bounds(:,1)*res);
hi = ceil(bounds(:,2)*res)-1;
[x,y] = ndgrid(lo(1):hi(1),lo(2):hi(2));
xy = ([x(:) y(:)]+0.5)/res;
unknown = 0;
filled = 0;
newObstacles = 0;
% Process one altitude layer at a time to bound memory use.
for z = lo(3):hi(3)
    xyz = [xy repmat((z+0.5)/res,size(xy,1),1)];
    a = checkOccupancy(original,xyz);
    b = checkOccupancy(extra,xyz);
    use = (a==-1 & b==0) | (a~=1 & b==1);
    if any(use)
        p = xyz(use,:);
        setOccupancy(combined,p,getOccupancy(extra,p));
    end
    unknown = unknown+nnz(a==-1);
    filled = filled+nnz(a==-1 & b~=-1);
    newObstacles = newObstacles+nnz(a==0 & b==1);
end
coverage = struct("Voxels",prod(hi-lo+1),"UnknownBefore",unknown, ...
    "UnknownAfter",unknown-filled,"FreeToOccupied",newObstacles);
end
