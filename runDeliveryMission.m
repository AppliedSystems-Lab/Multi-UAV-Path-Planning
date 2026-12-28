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
caps = repmat(options.CruiseSpeed,size(route,1)-1,1);
caps(diff(route(:,3))~=0) = options.VerticalSpeed;
p = buildMotionProfile(route,delay,caps,options.Acceleration,options.TurnRate, ...
    [pick drop],[pickupWait s.Dropoff_s]);
arrive = p.WaypointArrival;
depart = p.WaypointDeparture;
loaded = arrive(pick)+s.Pickup_s;
delivered = arrive(drop)+s.Dropoff_s;

% Service is completed before the turn toward the next leg. Use event
% order for parcel transfers, including a zero-duration handoff.
time = [arrive(pick);loaded;depart(pick);depart(pick+1);arrive(pick+2:drop-2);depart(drop-1); ...
    arrive(drop);delivered;depart(drop);depart(drop+1);depart(end-1);arrive(end)];
event = ["pickup-start";"pickup";"climb";"cruise";repmat("via",nVia,1);"approach";"dropoff-start"; ...
    "dropoff";"return";"return-cruise";"landing";"landed"];
if atDepot
    event(3) = "takeoff";
end
if options.Hold_s>0
    time = [time(1:2);loaded;loaded+options.Hold_s;time(3:end)];
    event = [event(1:2);"hold-start";"hold-end";event(3:end)];
end
if ~atDepot
    time = [depart(1:3);time];
    event = ["takeoff";"pickup-cruise";"pickup-approach";event];
end
finish = min(options.InterruptAt_s,arrive(end));
if finish<arrive(end)
    keep = time<=finish;
    time = [time(keep);finish];
    event = [event(keep);"interrupted"];
end
parcel = repmat("waiting",size(event));
parcel(cumsum(event=="pickup")>0) = "onboard";
parcel(cumsum(event=="dropoff")>0) = "delivered";
xyz = statesAt(p,time);
result.Events = table(time,event,parcel,s.Payload_kg*(parcel=="onboard"), ...
    xyz(:,1),xyz(:,2),xyz(:,3),VariableNames=["Time_s","Event","ParcelState", ...
    "Payload_kg","East_m","North_m","Up_m"]);
result.Frame = "ENU";
result.Completed = event(end)=="landed";
result.Delivered = parcel(end)=="delivered";
result.Duration_s = finish;

% Include all acceleration boundaries and service events. The state at
% each row describes the interval until the next timestamp.
t = unique([p.Time(p.Time<=finish);time]);
[x,v,a] = statesAt(p,t);
phase = repmat("turn",size(t));
moving = any(v~=0 | a~=0,2);
phase(moving) = "cruise";
phase(v(:,3)>0 | (v(:,3)==0 & a(:,3)>0)) = "climb";
% Only the initial acceleration away from the depot is takeoff.
phase(t<arrive(2) & a(:,3)>0) = "takeoff";
phase(v(:,3)<0 | (v(:,3)==0 & a(:,3)<0)) = "approach";
phase(t>=depart(end-1)) = "landing";
phase(t>=arrive(pick) & t<loaded) = "pickup";
phase(t>=loaded & t<loaded+options.Hold_s) = "hold";
phase(t>=arrive(drop) & t<delivered) = "dropoff";
phase(end) = event(end);
mass = s.Payload_kg*(t>=loaded & t<delivered);
result.Motion = table(t,phase,x,v,a,mass,VariableNames=["Time_s","Phase", ...
    "PositionENU_m","VelocityENU_mps","AccelerationENU_mps2","Payload_kg"]);
result.Distance_m = sum(vecnorm(diff(x,1,1),2,2));
result.Energy = estimateDeliveryEnergy(result.Motion,options.Battery);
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
