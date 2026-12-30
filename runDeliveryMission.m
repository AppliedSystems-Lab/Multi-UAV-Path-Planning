function [result,options] = runDeliveryMission(s,validator,options)
%RUNDELIVERYMISSION Execute one mapped, stop-and-turn ENU round trip.
% [s,sv] = budapestDeliveryScenario();
% result = runDeliveryMission(s,sv,InterruptAt_s=60);
% Events at the interruption time have completed. No future events are logged.
% Hold_s adds a loaded hover after pickup. ViaEN_m adds [East North]
% stops at cruise altitude on the loaded leg only. See deliveryBattery.
% The second output gives dispatch the same motion and clearance settings.
arguments
    s (1,1) struct
    validator (1,1) validatorOccupancyMap3D
    options.CruiseSpeed (1,1) double {mustBePositive,mustBeFinite} = 8
    options.VerticalSpeed (1,1) double {mustBePositive,mustBeFinite} = 2
    options.Acceleration (1,1) double {mustBePositive,mustBeFinite} = 2
    options.TurnRate (1,1) double {mustBePositive,mustBeFinite} = 60
    options.Margin (1,1) double {mustBeNonnegative,mustBeFinite} = 4
    options.InterruptAt_s (1,1) double {mustBeNonnegative,mustBeReal} = Inf
    options.Battery (1,1) struct = deliveryBattery()
    options.Hold_s (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative} = 0
    options.ViaEN_m (:,2) double {mustBeReal,mustBeFinite} = zeros(0,2)
end
validateScenario(s,validator,options.Margin)
if s.Payload_kg>options.Battery.MaxPayload_kg
    error("UAV:Energy:Payload","Payload exceeds the %.2f kg limit.",options.Battery.MaxPayload_kg)
end
depot = s.Depot_m;
pickup = s.Pickup_m;
dest = s.Destination_m;
above = @(point) [point(1:2) s.CruiseUp_m];
% The return passes above pickup without descending or repeating detours.
atDepot = isequal(depot,pickup);
pickupWait = s.Pickup_s+options.Hold_s;
if atDepot
    route = [depot;above(depot);above(dest);dest;above(dest);above(depot);depot];
    pick = 1;
    delay = pickupWait;
else
    route = [depot;above(depot);above(pickup);pickup;above(pickup); ...
        above(dest);dest;above(dest);above(pickup);above(depot);depot];
    pick = 4;
    delay = 0;
end
nVia = size(options.ViaEN_m,1);
via = [options.ViaEN_m repmat(s.CruiseUp_m,nVia,1)];
route = [route(1:pick+1,:);via;route(pick+2:end,:)];
drop = pick+3+nVia;
% A zero adjustment budget forbids moving a pad or cruise waypoint.
limits = validator.StateSpace.StateBounds(1:3,:);
if any(via-options.Margin<limits(:,1)' | via+options.Margin>limits(:,2)',"all")
    error("UAV:Tracking:NoRoute","A detour stop is outside the mapped corridor.")
end
trackingAwareRoute(route,validator,options.Margin,0);
result = deliveryProfile(s,options,route,pick,drop,delay);
end

function validateScenario(s,sv,margin)
sites = ["Depot_m","Pickup_m","Destination_m"];
inputs = ["Payload_kg","Pickup_s","Dropoff_s"];
if ~all(isfield(s,["Frame",sites,"CruiseUp_m",inputs]))
    error("UAV:Delivery:Scenario","Missing a required mission input. See budapestDeliveryScenario.")
end
if ~isequal(s.Frame,"ENU") && ~isequal(s.Frame,'ENU')
    error("UAV:Delivery:Frame","Use the survey ENU frame and absolute map Up coordinates in metres.")
end
for name = inputs
    validateattributes(s.(name),{'double'},{'real','scalar','finite','nonnegative'},mfilename,name);
end
validateattributes(s.CruiseUp_m,{'double'},{'real','scalar','finite'},mfilename,'CruiseUp_m');
limits = sv.StateSpace.StateBounds(1:3,:);
for name = sites
    point = s.(name);
    validateattributes(point,{'double'},{'real','finite','size',[1 3]},mfilename,name);
    if any(point-margin<limits(:,1)' | point+margin>limits(:,2)') || ...
            ~isStateValid(sv,[point 1 0 0 0])
        error("UAV:Delivery:Site","%s must lie in mapped free space within the ENU bounds.",name)
    end
    if s.CruiseUp_m<=point(3) || s.CruiseUp_m+margin>limits(3,2)
        error("UAV:Delivery:Altitude","Cruise Up must be above each site and within the map.")
    end
end
if isequal(s.Pickup_m(1:2),s.Destination_m(1:2)) || ...
        (isequal(s.Depot_m(1:2),s.Pickup_m(1:2)) && ~isequal(s.Depot_m,s.Pickup_m))
    error("UAV:Delivery:Route","Use distinct pickup and delivery columns and one height per pickup pad.")
end
end
