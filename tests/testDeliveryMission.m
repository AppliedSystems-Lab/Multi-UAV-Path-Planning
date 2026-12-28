function tests = testDeliveryMission
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
tc.TestData.s = struct("Frame","ENU","Depot_m",[0 0 10.5],"Pickup_m",[24 0 10.5], ...
    "Destination_m",[24 32 10.5],"CruiseUp_m",22.5,"Payload_kg",2,"Pickup_s",5,"Dropoff_s",7);
space = stateSpaceSE3();
space.StateBounds(1:3,:) = [-50 50;-50 50;0 40];
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-6:30,-6:38,4:28);
setOccupancy(map,[x(:) y(:) z(:)]+0.5,zeros(numel(x),1));
tc.TestData.sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
end

function testCompleteRoundTrip(tc)
d = tc.TestData;
r = runDeliveryMission(d.s,d.sv);
verifyEqual(tc,r,runDeliveryMission(d.s,d.sv));
verifyTrue(tc,r.Completed && r.Delivered);
verifyEqual(tc,r.Frame,"ENU");
verifyEqual(tc,r.Distance_m,2*(24+32)+6*12,AbsTol=1e-10);
e = r.Events;
verifyEqual(tc,e.Event,["takeoff";"pickup-cruise";"pickup-approach";"pickup-start"; ...
    "pickup";"climb";"cruise";"approach";"dropoff-start";"dropoff";"return"; ...
    "return-cruise";"landing";"landed"]);
verifyTrue(tc,issorted(e.Time_s));
verifyEqual(tc,e.Time_s(5)-e.Time_s(4),5,AbsTol=1e-10);
verifyEqual(tc,e.Time_s(10)-e.Time_s(9),7,AbsTol=1e-10);
verifyEqual(tc,e.Payload_kg,2*double(e.Time_s>=e.Time_s(5) & e.Time_s<e.Time_s(10)));
verifyEqual(tc,e{[5 10 end],["East_m","North_m","Up_m"]}, ...
    [d.s.Pickup_m;d.s.Destination_m;d.s.Depot_m],AbsTol=1e-10);
end

function testKinematicsAndServiceIntervals(tc)
d = tc.TestData;
r = runDeliveryMission(d.s,d.sv);
m = r.Motion;
dt = diff(m.Time_s);
verifyGreaterThan(tc,min(dt),0);
verifyEqual(tc,diff(m.VelocityENU_mps),dt.*m.AccelerationENU_mps2(1:end-1,:),AbsTol=1e-9);
verifyEqual(tc,diff(m.PositionENU_m),dt.*(m.VelocityENU_mps(1:end-1,:)+ ...
    m.VelocityENU_mps(2:end,:))/2,AbsTol=1e-9);
verifyLessThanOrEqual(tc,max(abs(m.VelocityENU_mps(:,3))),2);
verifyLessThanOrEqual(tc,max(vecnorm(m.VelocityENU_mps,2,2)),8);
verifyEqual(tc,m.VelocityENU_mps(end,:),[0 0 0]);
verifyEqual(tc,sum(dt(m.Phase(1:end-1)=="pickup")),d.s.Pickup_s,AbsTol=1e-9);
verifyEqual(tc,sum(dt(m.Phase(1:end-1)=="dropoff")),d.s.Dropoff_s,AbsTol=1e-9);
verifyEqual(tc,m.Payload_kg(m.Phase=="dropoff"),d.s.Payload_kg);
end

function testInterruptedHandoff(tc)
d = tc.TestData;
run = runDeliveryMission(d.s,d.sv);
drop = run.Events.Time_s(run.Events.Event=="dropoff");
before = runDeliveryMission(d.s,d.sv,InterruptAt_s=drop-0.01);
verifyFalse(tc,before.Completed || before.Delivered);
verifyEqual(tc,before.Events.Event(end),"interrupted");
verifyEqual(tc,before.Events.ParcelState(end),"onboard");
verifyEqual(tc,before.Motion.Payload_kg(end),d.s.Payload_kg);
verifyFalse(tc,any(before.Events.Event=="dropoff"));
after = runDeliveryMission(d.s,d.sv,InterruptAt_s=drop);
verifyFalse(tc,after.Completed);
verifyTrue(tc,after.Delivered);
verifyEqual(tc,after.Events.ParcelState(end),"delivered");
verifyEqual(tc,after.Motion.Payload_kg(end),0);
verifyFalse(tc,any(after.Events.Event=="landed"));
end

function testInterruptionBetweenKnots(tc)
d = tc.TestData;
r = runDeliveryMission(d.s,d.sv,InterruptAt_s=0.75);
verifyEqual(tc,r.Duration_s,0.75);
verifyEqual(tc,r.Motion.Time_s,[0;0.75]);
verifyEqual(tc,r.Motion.PositionENU_m(end,:),d.s.Depot_m+[0 0 0.75^2],AbsTol=1e-10);
verifyEqual(tc,r.Motion.VelocityENU_mps(end,:),[0 0 1.5]);
verifyEqual(tc,r.Events.ParcelState(end),"waiting");
verifyFalse(tc,r.Completed || r.Delivered);
end

function testDepotPickupAndZeroService(tc)
d = tc.TestData;
d.s.Pickup_m = d.s.Depot_m;
d.s.Dropoff_s = 0;
r = runDeliveryMission(d.s,d.sv);
verifyEqual(tc,r.Events.Event(1:3),["pickup-start";"pickup";"takeoff"]);
verifyEqual(tc,r.Events.Time_s(1:3),[0;5;5]);
verifyEqual(tc,r.Events.Payload_kg(3),2);
verifyTrue(tc,r.Completed && r.Delivered);
d.s.Pickup_s = 0;
d.s.Payload_kg = 0;
empty = runDeliveryMission(d.s,d.sv);
verifyTrue(tc,all(empty.Motion.Payload_kg==0));
verifyEqual(tc,r.Duration_s-empty.Duration_s,5,AbsTol=1e-9);
end

function testRejectInvalidDestinationAndFrame(tc)
d = tc.TestData;
s = d.s;
s.Frame = "NED";
verifyError(tc,@() runDeliveryMission(s,d.sv),"UAV:Delivery:Frame");
s = d.s;
s.Destination_m = [120 0 10.5];
verifyError(tc,@() runDeliveryMission(s,d.sv),"UAV:Delivery:Site");
s.Destination_m = s.Pickup_m;
verifyError(tc,@() runDeliveryMission(s,d.sv),"UAV:Delivery:Route");
s = d.s;
s.CruiseUp_m = 8;
verifyError(tc,@() runDeliveryMission(s,d.sv),"UAV:Delivery:Altitude");
end

function testRejectOccupiedSiteAndBlockedCorridor(tc)
d = tc.TestData;
sv = validatorOccupancyMap3D(d.sv.StateSpace,Map=copy(d.sv.Map),ValidationDistance=0.5);
setOccupancy(sv.Map,[24.5 16.5 22.5],1);
verifyError(tc,@() runDeliveryMission(d.s,sv),"UAV:Tracking:NoRoute");
setOccupancy(sv.Map,d.s.Destination_m,1);
verifyError(tc,@() runDeliveryMission(d.s,sv),"UAV:Delivery:Site");
end

function testConstantPowerAndShortfall(tc)
% 600 W for 60 s consumes 10 Wh, including the last 2 Wh beyond capacity.
b = deliveryBattery();
b.Capacity_Wh = 8;
b.Power_W.cruise = 600;
b.Power_W.hover = 600;
b.Payload_W_per_kg = 0;
m = table([0;12;60],["cruise";"hold";"landed"],[0;2;0], ...
    VariableNames=["Time_s","Phase","Payload_kg"]);
e = estimateDeliveryEnergy(m,b);
verifyEqual(tc,e.Trace.Used_Wh,[0;2;10],AbsTol=1e-12);
verifyEqual(tc,e.Trace.Remaining_Wh,[8;6;0],AbsTol=1e-12);
verifyEqual(tc,e.Shortfall_Wh,2,AbsTol=1e-12);
m.Phase(1) = "unknown";
verifyError(tc,@() estimateDeliveryEnergy(m,b),"UAV:Energy:Phase");
end

function testEnergyPhasesAndTransfers(tc)
d = tc.TestData;
b = deliveryBattery();
b.Payload_W_per_kg = 50;
r = runDeliveryMission(d.s,d.sv,Battery=b);
e = r.Energy;
verifyEqual(tc,e.Trace.Time_s,r.Motion.Time_s);
verifyEqual(tc,sum(e.ByPhase.Duration_s),r.Duration_s,AbsTol=1e-10);
verifyEqual(tc,sum(e.ByPhase.Used_Wh),e.Used_Wh,AbsTol=1e-10);
verifyGreaterThan(tc,min(e.ByPhase.Used_Wh),0);
verifyEqual(tc,e.Remaining_Wh,b.Capacity_Wh-e.Used_Wh,AbsTol=1e-10);
verifyEqual(tc,e.Trace.Power_W(1),b.Power_W.takeoff);
verifyEqual(tc,e.Trace.Power_W(end-1),b.Power_W.landing);
verifyEqual(tc,e.Trace.Power_W(r.Motion.Phase=="pickup"),b.Power_W.hover);
verifyEqual(tc,e.Trace.Power_W(r.Motion.Phase=="dropoff"),b.Power_W.hover+100);
d.s.Payload_kg = 0;
empty = runDeliveryMission(d.s,d.sv,Battery=b);
loaded = r.Events.Time_s(r.Events.Event=="pickup");
delivered = r.Events.Time_s(r.Events.Event=="dropoff");
verifyEqual(tc,e.Used_Wh-empty.Energy.Used_Wh,100*(delivered-loaded)/3600,AbsTol=1e-10);
end

function testLoadedHoldAndInterruption(tc)
d = tc.TestData;
d.s.Pickup_m = d.s.Depot_m;
b = deliveryBattery();
start = runDeliveryMission(d.s,d.sv,InterruptAt_s=0);
verifyEqual(tc,start.Energy.Used_Wh,0);
verifyEqual(tc,start.Energy.Remaining_Wh,b.Capacity_Wh);
verifyEqual(tc,sum(start.Energy.ByPhase.Duration_s),0);
r = runDeliveryMission(d.s,d.sv,Hold_s=30,InterruptAt_s=d.s.Pickup_s+11);
verifyEqual(tc,r.Events.ParcelState(end),"onboard");
verifyEqual(tc,r.Motion.Phase,["pickup";"hold";"interrupted"]);
expected = (d.s.Pickup_s*b.Power_W.hover+11*(b.Power_W.hover+2*b.Payload_W_per_kg))/3600;
verifyEqual(tc,r.Energy.Used_Wh,expected,AbsTol=1e-10);
end

function testMappedDetour(tc)
d = tc.TestData;
base = runDeliveryMission(d.s,d.sv);
r = runDeliveryMission(d.s,d.sv,ViaEN_m=[8 8;8 24]);
verifyGreaterThan(tc,r.Energy.Used_Wh,base.Energy.Used_Wh);
verifyGreaterThan(tc,r.Distance_m,base.Distance_m);
verifyEqual(tc,r.Events.Payload_kg(r.Events.Event=="via"),[2;2]);
verifyEqual(tc,r.Motion.PositionENU_m(end,:),d.s.Depot_m,AbsTol=1e-10);
verifyError(tc,@() runDeliveryMission(d.s,d.sv,ViaEN_m=[45 45]),"UAV:Tracking:NoRoute");
end

function testPayloadLimit(tc)
d = tc.TestData;
b = deliveryBattery();
b.MaxPayload_kg = d.s.Payload_kg-0.01;
verifyError(tc,@() runDeliveryMission(d.s,d.sv,Battery=b,InterruptAt_s=0),"UAV:Energy:Payload");
end

function testDispatchReserveBoundary(tc)
d = tc.TestData;
r = runDeliveryMission(d.s,d.sv);
charge = r.Energy.Used_Wh+7;
p = dispatchDelivery(d.s,d.sv,Initial_Wh=charge,Reserve_Wh=7);
verifyEqual(tc,p.Outcome,"delivered");
verifyTrue(tc,p.Dispatched && p.Delivered && ~p.ReserveViolation);
verifyEqual(tc,p.Remaining_Wh,7,AbsTol=1e-10);
verifyEqual(tc,p.Motion,r.Motion);
verifyEqual(tc,p.Checks.Margin_Wh,0,AbsTol=1e-10);
low = dispatchDelivery(d.s,d.sv,Initial_Wh=charge-1e-6,Reserve_Wh=7);
verifyEqual(tc,low.Outcome,"deferred");
verifyEqual(tc,low.Reason,"undercharged");
verifyFalse(tc,low.Dispatched || low.ReserveViolation);
verifyEmpty(tc,low.Motion);
verifyEqual(tc,low.Remaining_Wh,charge-1e-6);
% An extra second of loaded waiting breaks the boundary.
wait = dispatchDelivery(d.s,d.sv,Initial_Wh=charge,Reserve_Wh=7,Hold_s=1);
verifyEqual(tc,wait.Outcome,"deferred");
end

function testDispatchRejectsOverweightAndInvalidCharge(tc)
d = tc.TestData;
b = deliveryBattery();
b.MaxPayload_kg = 1;
p = dispatchDelivery(d.s,d.sv,Battery=b);
verifyEqual(tc,p.Outcome,"rejected");
verifyEqual(tc,p.Reason,"overweight");
verifyFalse(tc,p.Dispatched || p.Delivered);
verifyEmpty(tc,p.Trace);
verifyError(tc,@() dispatchDelivery(d.s,d.sv,Initial_Wh=121),"UAV:Dispatch:Capacity");
verifyError(tc,@() dispatchDelivery(d.s,d.sv,Measured_Wh=20),"UAV:Dispatch:Reading");
end

function testDiversionAtCruiseRetainsPayload(tc)
d = tc.TestData;
r = runDeliveryMission(d.s,d.sv);
charge = r.Energy.Used_Wh+10;
p = dispatchDelivery(d.s,d.sv,Initial_Wh=charge,Reserve_Wh=10,DetourEN_m=[8 16]);
verifyEqual(tc,p.Outcome,"aborted");
verifyFalse(tc,p.Delivered || p.ReserveViolation);
verifyEqual(tc,p.Checks.Approved,[true;false;true]);
verifyEqual(tc,p.Motion.PositionENU_m(end,:),d.s.Pickup_m);
verifyEqual(tc,p.Motion.Payload_kg(end),d.s.Payload_kg);
verifyEqual(tc,p.Motion.VelocityENU_mps(end,:),[0 0 0]);
% Reversing from ascent to landing takes 3 s, then 7 s to descend 12 m.
verifyEqual(tc,p.Checks.Demand_Wh(end),((530+140)*3+(420+140)*7)/3600,AbsTol=1e-10);
verifyEqual(tc,p.Checks.Available_Wh(end)-p.Checks.Demand_Wh(end),p.Remaining_Wh,AbsTol=1e-10);
end

function testReadingAfterDetourAndFallbackPriority(tc)
d = tc.TestData;
via = [8 16];
site = [via 10.5];
% The first route is unmapped. The second costs too much. The third
% requires only the turn and descent at the actual detour stop.
p = dispatchDelivery(d.s,d.sv,DetourEN_m=via,Reserve_Wh=10,Measured_Wh=11.6, ...
    Sites=[45 45 10.5;d.s.Pickup_m;site]);
verifyEqual(tc,p.Outcome,"aborted");
verifyEqual(tc,p.SiteIndex,3);
verifyEqual(tc,p.Checks.Approved,[true;true;false;false;false;true]);
verifyEqual(tc,p.Checks.Reason(4:5),["blocked landing route";"insufficient energy for reserve"]);
verifyEqual(tc,p.Motion.PositionENU_m(end,:),site);
verifyFalse(tc,p.ReserveViolation);
r = runDeliveryMission(d.s,d.sv,ViaEN_m=via);
before = r.Motion.Time_s<p.Checks.Time_s(3);
verifyEqual(tc,p.Motion(1:nnz(before),:),r.Motion(before,:));
verifyEqual(tc,p.Trace.Remaining_Wh(1:nnz(before)),r.Energy.Trace.Remaining_Wh(before));
verifyEqual(tc,p.Trace.Remaining_Wh(nnz(before)+1),11.6,AbsTol=1e-10);
verifyEqual(tc,p.Remaining_Wh,11.6-p.Checks.Demand_Wh(end),AbsTol=1e-10);
end

function testNoReachableSiteAndActualViolation(tc)
d = tc.TestData;
for reading = [11 9]
    p = dispatchDelivery(d.s,d.sv,DetourEN_m=[8 16],Measured_Wh=reading,Reserve_Wh=10);
    verifyEqual(tc,p.Outcome,"unresolved");
    verifyEqual(tc,p.Reason,"no reachable fallback");
    verifyEqual(tc,p.ReserveViolation,reading<10);
    verifyFalse(tc,p.Delivered);
    verifyEqual(tc,p.Motion.Phase(end),"unresolved");
    verifyEqual(tc,p.Motion.PositionENU_m(end,:),[8 16 d.s.CruiseUp_m]);
    verifyEqual(tc,p.Remaining_Wh,reading,AbsTol=1e-10);
    verifyEqual(tc,p.SiteIndex,0);
end
end

function testBlockedDetourAndNoAuthorizedPads(tc)
d = tc.TestData;
p = dispatchDelivery(d.s,d.sv,DetourEN_m=[1e6 0],Sites=zeros(0,3));
verifyEqual(tc,p.Outcome,"unresolved");
verifyEqual(tc,p.Checks.Reason(end),"blocked route");
verifyFalse(tc,p.ReserveViolation);
verifyEqual(tc,p.Motion.PositionENU_m(end,:),[d.s.Pickup_m(1:2) d.s.CruiseUp_m]);
end
