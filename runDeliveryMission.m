function result = runDeliveryMission(s,validator,options)
%RUNDELIVERYMISSION Execute one mapped, stop-and-turn ENU round trip.
% [s,sv] = budapestDeliveryScenario();
% result = runDeliveryMission(s,sv,InterruptAt_s=60);
% Events at the interruption time have completed. No future events are logged.
arguments
    s (1,1) struct
    validator (1,1) validatorOccupancyMap3D
    options.CruiseSpeed (1,1) double {mustBePositive,mustBeFinite} = 8
    options.VerticalSpeed (1,1) double {mustBePositive,mustBeFinite} = 2
    options.Acceleration (1,1) double {mustBePositive,mustBeFinite} = 2
    options.TurnRate (1,1) double {mustBePositive,mustBeFinite} = 60
    options.Margin (1,1) double {mustBeNonnegative,mustBeFinite} = 4
    options.InterruptAt_s (1,1) double {mustBeNonnegative,mustBeReal} = Inf
end
validateScenario(s,validator,options.Margin)
depot = s.Depot_m;
pickup = s.Pickup_m;
dest = s.Destination_m;
above = @(point) [point(1:2) s.CruiseUp_m];
% Return along the cleared outbound segments, without descending again
% at pickup. The depot can also serve as the pickup site.
atDepot = isequal(depot,pickup);
if atDepot
    route = [depot;above(depot);above(dest);dest;above(dest);above(depot);depot];
    pick = 1;
    delay = s.Pickup_s;
else
    route = [depot;above(depot);above(pickup);pickup;above(pickup); ...
        above(dest);dest;above(dest);above(pickup);above(depot);depot];
    pick = 4;
    delay = 0;
end
drop = pick+3;
% A zero adjustment budget forbids moving a pad or cruise waypoint.
trackingAwareRoute(route,validator,options.Margin,0);
caps = repmat(options.CruiseSpeed,size(route,1)-1,1);
caps(diff(route(:,3))~=0) = options.VerticalSpeed;
p = buildMotionProfile(route,delay,caps,options.Acceleration,options.TurnRate, ...
    [pick drop],[s.Pickup_s s.Dropoff_s]);
arrive = p.WaypointArrival;
depart = p.WaypointDeparture;
loaded = arrive(pick)+s.Pickup_s;
delivered = arrive(drop)+s.Dropoff_s;

% Service is completed before the turn toward the next leg. Use event
% order for parcel transfers, including a zero-duration handoff.
time = [arrive(pick);loaded;depart(pick);depart(pick+1);depart(pick+2); ...
    arrive(drop);delivered;depart(drop);depart(drop+1);depart(end-1);arrive(end)];
event = ["pickup-start";"pickup";"climb";"cruise";"approach";"dropoff-start"; ...
    "dropoff";"return";"return-cruise";"landing";"landed"];
if atDepot
    event(3) = "takeoff";
else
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
phase(v(:,3)<0 | (v(:,3)==0 & a(:,3)<0)) = "approach";
phase(t>=depart(end-1)) = "landing";
phase(t>=arrive(pick) & t<loaded) = "pickup";
phase(t>=arrive(drop) & t<delivered) = "dropoff";
phase(end) = event(end);
mass = s.Payload_kg*(t>=loaded & t<delivered);
result.Motion = table(t,phase,x,v,a,mass,VariableNames=["Time_s","Phase", ...
    "PositionENU_m","VelocityENU_mps","AccelerationENU_mps2","Payload_kg"]);
result.Distance_m = sum(vecnorm(diff(x,1,1),2,2));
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
