function revised = trackingAwareRoute(route,validator,margin,maxShift)
%TRACKINGAWAREROUTE Minimize total waypoint displacement with room for drift.
% Keep each delivery endpoint fixed. Unknown and occupied voxels both block
% a candidate, even if the centerline itself is free.
arguments
    route (:,3) double {mustBeReal,mustBeFinite}
    validator (1,1) validatorOccupancyMap3D
    margin (1,1) double {mustBeFinite,mustBeNonnegative} = 4
    maxShift (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 8
end
if size(route,1)<2 || any(vecnorm(diff(route),2,2)==0)
    error("UAV:Tracking:Route","Provide at least two distinct consecutive waypoints.")
end
% Each interior node may move along one ENU axis in one-metre steps.
steps = repelem((1:maxShift)',6,1);
offsets = [zeros(1,3); steps.*repmat([eye(3);-eye(3)],maxShift,1)];
n = size(route,1);
cost = inf(1,size(offsets,1));
cost(1) = 0;
parent = zeros(n,numel(cost));
limits = validator.StateSpace.StateBounds(1:3,:);
if any(route(1,:)-margin<limits(:,1)' | route(1,:)+margin>limits(:,2)')
    error("UAV:Tracking:NoRoute","The start cannot accommodate the tracking margin.")
end
for i = 2:n
    a = route(i-1,:);
    b = route(i,:);
    % A shifted leg stays within maxShift of the old one. Query the map
    % just once per leg, then test the candidate segments geometrically.
    [centers,status,radius] = legVoxels(validator.Map,a,b,margin+maxShift);
    blocked = centers(status~=0,:);
    cutoff = (radius-maxShift)^2;
    next = inf(size(cost));
    [~,order] = sort(cost);
    targets = 1:numel(cost);
    if i == n
        targets = 1;
    end
    for j = targets
        to = b+offsets(j,:);
        if any(to-margin<limits(:,1)' | to+margin>limits(:,2)')
            continue
        end
        for k = order
            if isinf(cost(k))
                break
            end
            from = a+offsets(k,:);
            if ~isequal(from,to) && all(segmentDistanceSquared(blocked,from,to)>cutoff)
                next(j) = cost(k)+norm(offsets(j,:));
                parent(i,j) = k;
                break
            end
        end
    end
    if all(isinf(next))
        error("UAV:Tracking:NoRoute","No candidate clears the %.2f m margin through leg %d.",margin,i-1)
    end
    cost = next;
end
revised = route;
j = 1;
for i = n:-1:2
    revised(i,:) = route(i,:)+offsets(j,:);
    j = parent(i,j);
end
states = [revised repmat([1 0 0 0],n,1)];
path = navPath(validator.StateSpace,states);
validatePlannedPath(path,validator,states(1,:),states(end,:));
end
