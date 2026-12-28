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
