function networks = budapestDayNetwork(layouts)
%BUDAPESTDAYNETWORK Validate reusable hub-to-pad round trips on both tiles.
% Build several layouts against the same survey, keeping pad IDs and heights.
arguments
    layouts (1,:) string {mustBeNonempty,mustBeMember(layouts,["Reference","Central","Offset"])} = "Reference"
end
region = surveyRegion(EastEdges_m=[-150 150 450]);
[s,sv,info] = budapestDeliveryScenario(Region=region);
for k = 1:numel(layouts)
    networks(k) = buildLayout(layouts(k),s,sv,info); %#ok<AGROW>
end
end

function net = buildLayout(layout,s,sv,info)
% Virtual pad elevations above the survey origin vary across the district.
hubs = [-20 -20 12;40 60 12;140 -20 22;240 -40 26;380 60 28];
switch layout
    case "Central"
        hubs(:,1:2) = [0 0;20 40;180 0;220 -20;380 0];
    case "Offset"
        hubs(:,1:2) = [-20 20;40 20;140 20;260 -20;340 20];
end
pads = [-20 60 12;20 20 12;100 20 14;160 0 22;340 -20 30; ...
    320 -40 24;360 0 28;400 -60 28];
hubs(:,3) = hubs(:,3)+s.CruiseUp_m-40;
pads(:,3) = pads(:,3)+s.CruiseUp_m-40;
destination = [1 2 3;1 3 4;2 3 5;3 4 6;5 7 8];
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
for i = 1:numel(destination)
    hub = ceil(i/3);
    pad = destination(hub,mod(i-1,3)+1);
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
