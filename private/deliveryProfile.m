function result = deliveryProfile(s,options,route,pick,drop,delay)
%DELIVERYPROFILE Time and price a cleared round trip using the same phase model.
atDepot = pick==1;
pickupWait = s.Pickup_s+options.Hold_s;
nVia = drop-pick-3;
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
