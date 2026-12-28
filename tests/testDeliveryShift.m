function tests = testDeliveryShift
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
homes = [-20 0 10.5;20 0 10.5;0 -35 10.5];
s = struct("Frame","ENU","Depot_m",homes(1,:),"Pickup_m",[0 0 10.5], ...
    "Destination_m",[0 30 10.5],"CruiseUp_m",32.5,"Payload_kg",1,"Pickup_s",5,"Dropoff_s",7);
sites = table(["P";"D"],[s.Pickup_m;s.Destination_m],VariableNames=["SiteID","PositionENU_m"]);
r = table("A",0,"P","D",1,"standard",500, ...
    VariableNames=["RequestID","Arrival_s","PickupID","DestinationID","Payload_kg","Priority","Deadline_s"]);
space = stateSpaceSE3();
space.StateBounds(1:3,:) = [-50 50;-50 50;0 50];
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-26:26,-41:36,4:38);
setOccupancy(map,[x(:) y(:) z(:)]+0.5,zeros(numel(x),1));
tc.TestData = struct("s",s,"homes",homes,"sites",sites,"r",r, ...
    "sv",validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5));
end

function testEarliestFeasibleDropoffAndTie(tc)
d = tc.TestData;
run = runDeliveryShift(d.s,d.sv,d.r,d.sites,d.homes);
verifyEqual(tc,run.Orders.UAV,1);
verifyEqual(tc,run.Attempts.PredictedDropoff_s(1),run.Attempts.PredictedDropoff_s(2));
verifyGreaterThan(tc,run.Attempts.PredictedDropoff_s(3),run.Orders.Dropoff_s);
homes = d.homes([3 1 2],:);
run = runDeliveryShift(d.s,d.sv,d.r,d.sites,homes,Initial_Wh=[120;24;120]);
verifyEqual(tc,run.Orders.UAV,3);
verifyEqual(tc,run.Attempts.Decision(2),"undercharged");
verifyEqual(tc,run.Summary.Delivered,1);
verifyEqual(tc,run.Summary.OnTimeRate,1);
end

function testPriorityConflictExpiryAndCutoff(tc)
d = tc.TestData;
r = d.r([1 1 1 1 1],:);
r.RequestID = ["A";"B";"C";"D";"E"];
r.Deadline_s(1) = 4;
r.Priority(3) = "urgent";
r.DestinationID(4) = "invalid";
r.Arrival_s(5) = 30;
run = runDeliveryShift(d.s,d.sv,r,d.sites,d.homes,Duration_s=6);
o = run.Orders;
verifyEqual(tc,o.RequestID(o.Status=="active"),"C");
verifyEqual(tc,o.RequestID(o.Status=="expired"),"A");
verifyEqual(tc,o.RequestID(o.Status=="failed"),"D");
verifyEqual(tc,o.RequestID(o.Status=="pending"),["B";"E"]);
verifyFalse(tc,any(run.Attempts.RequestID=="E"));
verifyTrue(tc,any(run.Attempts.Decision=="separation"));
verifyEqual(tc,run.Summary{1,1:5},[0 1 1 2 1]);
verifyEqual(tc,run.Summary.Utilization,1/3,AbsTol=1e-10);
verifyEqual(tc,run.Aircraft.Busy_s,[6;0;0]);
% Only the first six seconds of takeoff and climb have elapsed.
verifyEqual(tc,run.Aircraft.Remaining_Wh(1),120-(800+5*700)/3600,AbsTol=1e-10);
end

function testQueueAndNoDoubleBooking(tc)
d = tc.TestData;
r = d.r([1 1 1],:);
r.RequestID = ["Z";"B";"A"];
r.Deadline_s = [600;700;700];
run = runDeliveryShift(d.s,d.sv,r,d.sites,d.homes,Initial_Wh=[120;24;24]);
o = sortrows(run.Orders,"Launch_s");
verifyEqual(tc,o.RequestID,["Z";"A";"B"]);
verifyEqual(tc,o.UAV,[1;1;1]);
verifyEqual(tc,o.Launch_s(2:end),o.Landing_s(1:end-1));
verifyEqual(tc,o.Wait_s,o.Launch_s);
verifyEqual(tc,run.Summary.MeanWait_s,mean(o.Wait_s),AbsTol=1e-10);
verifyEqual(tc,run.Aircraft.Busy_s(1),o.Landing_s(end),AbsTol=1e-10);
verifyGreaterThan(tc,min(diff(run.Profiles(1).Time)),0);
verifyGreaterThanOrEqual(tc,run.Minimum_m,run.Required_m);
verifyEqual(tc,run.Aircraft.Remaining_Wh(1),120-3*(120-o.ReturnCharge_Wh(1)),AbsTol=1e-10);
end

function testLateDeliveryStillReturning(tc)
d = tc.TestData;
r = d.r;
r.Deadline_s = 2;
trip = runDeliveryMission(d.s,d.sv);
handoff = trip.Events.Time_s(trip.Events.Event=="dropoff");
run = runDeliveryShift(d.s,d.sv,r,d.sites,d.homes,Duration_s=handoff);
verifyEqual(tc,run.Orders.Status,"delivered");
verifyFalse(tc,run.Orders.OnTime);
verifyEqual(tc,run.Summary.OnTimeRate,0);
verifyGreaterThan(tc,run.Orders.Landing_s,handoff);
verifyGreaterThan(tc,run.Aircraft.Remaining_Wh(1),run.Orders.ReturnCharge_Wh);
end

function testInvalidHomesAndFailedAssignments(tc)
d = tc.TestData;
verifyError(tc,@() runDeliveryShift(d.s,d.sv,d.r,d.sites,d.homes([1 1 3],:)),"UAV:Shift:Homes");
r = d.r([1 1],:);
r.RequestID(2) = "B";
r.Payload_kg(1) = 3;
run = runDeliveryShift(d.s,d.sv,r,d.sites,d.homes,Initial_Wh=[24;24;24]);
verifyEqual(tc,run.Orders.Reason,["overweight";"undercharged"]);
verifyEqual(tc,run.Summary.Failed,2);
verifyEqual(tc,run.Summary.Utilization,0);
verifyTrue(tc,isnan(run.Summary.MeanWait_s));
verifyEqual(tc,run.Aircraft.Initial_Wh,run.Aircraft.Remaining_Wh);
end

function testBlockedCruiseCorridor(tc)
d = tc.TestData;
sv = validatorOccupancyMap3D(d.sv.StateSpace,Map=copy(d.sv.Map),ValidationDistance=0.5);
setOccupancy(sv.Map,[0 15 32.5],1);
run = runDeliveryShift(d.s,sv,d.r,d.sites,d.homes);
verifyEqual(tc,run.Orders.Status,"failed");
verifyEqual(tc,run.Orders.Reason,"blocked route");
verifyEqual(tc,run.Summary.Utilization,0);
end

function testEmptyShift(tc)
d = tc.TestData;
run = runDeliveryShift(d.s,d.sv,d.r([],:),d.sites,d.homes);
verifyEmpty(tc,run.Orders);
verifyEmpty(tc,run.Attempts);
verifyEqual(tc,run.Minimum_m,40);
verifyEqual(tc,run.Summary{1,1:5},zeros(1,5));
verifyTrue(tc,isnan(run.Summary.OnTimeRate));
end

function testIncompatiblePadDoesNotStopQueue(tc)
d = tc.TestData;
sites = d.sites;
sites(end+1,:) = {"High",[0 20 d.s.CruiseUp_m]};
r = d.r([1 1],:);
r.DestinationID(1) = "High";
r.RequestID(2) = "B";
run = runDeliveryShift(d.s,d.sv,r,sites,d.homes);
verifyEqual(tc,run.Orders.Status,["failed";"delivered"]);
verifyEqual(tc,run.Orders.Reason(1),"blocked route");
verifyEqual(tc,run.Orders.Launch_s(2),0);
end
