function [networks,info] = cityDayNetwork(config)
%CITYDAYNETWORK Check the survey and build the same mission model in any city.
% Site elevations are offsets from terrain at the origin in the ENU frame.
r = config.Region;
% Reject bad site coordinates before starting a potentially long survey.
limits = [r.Bounds_m;5 80];
locations = [reshape(permute(config.Hubs,[1 3 2]),[],3);config.Pads];
assert(all(locations-4>=limits(:,1)' & locations+4<=limits(:,2)','all'), ...
    "UAV:City:Bounds","A site crosses the survey boundary.")
[map,h,scene,~,info] = citySurvey(r,ExpectedSHA256=config.BuildingSHA256);
[x,y] = ndgrid(r.Bounds_m(1,1):50:r.Bounds_m(1,2),r.Bounds_m(2,1):50:r.Bounds_m(2,2));
terrain = arrayfun(@(e,n) terrainHeight(scene,e,n),x,y);
info.Ground_m = h;
info.TerrainRange_m = [min(terrain,[],'all') max(terrain,[],'all')];
assert(all(isfinite(terrain),'all') && abs(h-config.OriginGround_m)<0.05 && ...
    all(abs(info.TerrainRange_m-config.TerrainRange_m)<0.05), ...
    "UAV:City:Terrain","Terrain coverage or elevation differs from the city configuration.")
bounds = limits+[0;0;h];
space = stateSpaceSE3([bounds;inf(4,2)]);
sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
s = struct("Frame","ENU","Payload_kg",1.5,"Pickup_s",10,"Dropoff_s",15, ...
    "CruiseUp_m",h+config.Cruise_m);
for k = 1:size(config.Hubs,3)
    hubs = config.Hubs(:,:,k)+[0 0 h];
    pads = config.Pads+[0 0 h];
    sites = [hubs;pads];
    ground = arrayfun(@(e,n) terrainHeight(scene,e,n),sites(:,1),sites(:,2));
    assert(all(isfinite(ground) & sites(:,3)>ground+4), ...
        "UAV:City:Sites","A site cannot clear local terrain.")
    info.SiteTerrain_m(:,k) = ground;
    networks(k) = buildLayout(s,sv,info,hubs,pads,config.Destination); %#ok<AGROW>
    knots = vertcat(networks(k).Profiles.Position);
    assert(all(knots-4>=bounds(:,1)' & knots+4<=bounds(:,2)','all'), ...
        "UAV:City:RouteBounds","A flight corridor crosses the survey boundary.")
    [e,n] = ndgrid(r.Bounds_m(1,:),r.Bounds_m(2,:));
    xyz = [sites;knots;e(:) n(:) zeros(4,1)];
    lla = enu2lla(xyz,r.Origin,"ellipsoid");
    residual = lla2enu(lla,r.Origin,"ellipsoid")-xyz;
    info.RoundTripError_m(k) = max(vecnorm(residual,2,2));
    assert(info.RoundTripError_m(k)<1e-5,"UAV:City:Coordinates","ENU conversion failed.")
    info.SiteLLA(:,:,k) = lla(1:size(sites,1),:);
end
end

function net = buildLayout(s,sv,info,hubs,pads,destination)
net.Step = 10;
net.Margin = 18;
net.Reserve = 24;
net.Battery = deliveryBattery();
net.Power = 600;
net.Turnaround = 30;
net.Hubs = hubs;
net.Pads = pads;
net.Map = info.Region.Bounds_m;
net.BuildingSHA256 = info.BuildingSHA256;
net.Validator = sv;
perHub = size(destination,2);
for i = 1:numel(destination)
    hub = ceil(i/perHub);
    pad = destination(hub,mod(i-1,perHub)+1);
    s.Depot_m = hubs(hub,:);
    s.Pickup_m = s.Depot_m;
    s.Destination_m = pads(pad,:);
    trip = runDeliveryMission(s,sv);
    net.MapClear(i,1) = trip.Completed;
    m = trip.Motion;
    p = struct("Time",m.Time_s,"Position",m.PositionENU_m, ...
        "Velocity",m.VelocityENU_mps,"Acceleration",m.AccelerationENU_mps2);
    net.Profiles(i) = p;
    net.Scenarios(i) = s;
    net.Drop(i,1) = trip.Events.Time_s(trip.Events.Event=="dropoff");
    net.Finish(i,1) = trip.Duration_s;
    net.Destination(i,1) = pad;
    % Payload affects only the loaded intervals of the phase power model.
    net.PerKg(i,1) = net.Battery.Payload_W_per_kg*(net.Drop(i)-s.Pickup_s)/3600;
    net.Empty(i,1) = trip.Energy.Used_Wh-s.Payload_kg*net.PerKg(i);
end
[net.Gap,net.When] = daySeparation(net.Profiles,net.Step);
end
