function [combined,coverage] = combineSurveyMaps(original,extra,bounds,options)
%COMBINESURVEYMAPS Merge two inflated surveys on the same ENU voxel grid.
% Occupied takes priority. A free observation can fill an unknown cell,
% but cannot erase an obstacle. Keep the two source maps unchanged.
% Guard_m protects unknown cells near obstacles in either inflated survey.
arguments
    original (1,1) occupancyMap3D
    extra (1,1) occupancyMap3D
    bounds (3,2) double {mustBeReal,mustBeFinite}
    options.Guard_m (1,1) double {mustBeNonnegative,mustBeFinite} = 0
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
guard = ceil(options.Guard_m*res);
if guard>0
    protected = obstacleBuffer(original,extra,lo,hi,guard);
end
% Process one altitude layer at a time to bound memory use.
for z = lo(3):hi(3)
    xyz = [xy repmat((z+0.5)/res,size(xy,1),1)];
    a = checkOccupancy(original,xyz);
    b = checkOccupancy(extra,xyz);
    fill = a==-1 & b==0;
    if guard>0
        near = protected(:,z-lo(3)+1);
        fill = fill & ~near;
        % An unknown in the second map may be an inflated obstacle edge.
        hold = a==0 & b==-1 & near;
        if any(hold)
            setOccupancy(combined,xyz(hold,:),0.5*ones(nnz(hold),1));
            filled = filled-nnz(hold);
        end
    end
    use = fill | (a~=1 & b==1);
    if any(use)
        p = xyz(use,:);
        setOccupancy(combined,p,getOccupancy(extra,p));
    end
    unknown = unknown+nnz(a==-1);
    filled = filled+nnz(a==-1 & use);
    newObstacles = newObstacles+nnz(a==0 & b==1);
end
coverage = struct("Voxels",prod(hi-lo+1),"UnknownBefore",unknown, ...
    "UnknownAfter",unknown-filled,"FreeToOccupied",newObstacles);
end

function protected = obstacleBuffer(a,b,lo,hi,g)
% A cube conservatively encloses the inflation sphere. Read a halo beyond
% the merge bounds so an obstacle on either side protects the shared edge.
[x,y] = ndgrid(lo(1)-g:hi(1)+g,lo(2)-g:hi(2)+g);
xy = ([x(:) y(:)]+0.5)/a.Resolution;
levels = lo(3)-g:hi(3)+g;
mask = false([size(x) numel(levels)]);
for k = 1:numel(levels)
    xyz = [xy repmat((levels(k)+0.5)/a.Resolution,size(xy,1),1)];
    mask(:,:,k) = reshape(checkOccupancy(a,xyz)==1 | checkOccupancy(b,xyz)==1,size(x));
end
for dim = 1:3
    mask = movmax(mask,2*g+1,dim);
end
protected = reshape(mask(g+1:end-g,g+1:end-g,g+1:end-g),[],numel(levels)-2*g);
end
