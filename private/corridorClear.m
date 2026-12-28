function ok = corridorClear(route,sv,margin)
% Reject out-of-map sites before allocating a voxel grid for the leg.
bounds = sv.StateSpace.StateBounds(1:3,:);
if any(route-margin<bounds(:,1)' | route+margin>bounds(:,2)',"all")
    ok = false;
    return
end
route = route([true;vecnorm(diff(route,1,1),2,2)>1e-8],:);
if size(route,1)==1
    % A stationary hold still needs the entire tracking volume.
    point = route(1,:);
    [~,status] = legVoxels(sv.Map,point,point,margin);
    ok = ~isempty(status) && all(status==0) && isStateValid(sv,[point 1 0 0 0]);
    return
end
try
    trackingAwareRoute(route,sv,margin,0);
    ok = true;
catch err
    if err.identifier~="UAV:Tracking:NoRoute"
        rethrow(err)
    end
    ok = false;
end
end
