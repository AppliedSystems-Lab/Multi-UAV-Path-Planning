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

function testObservationClock(tc)
[wind,events] = fleetDisruptions("Wind");
verifyEmpty(tc,wind(634.99))
a = wind(635);
verifyEqual(tc,a.Center_m,events.Center_m)
verifyFalse(tc,any(ismember(["Start_s","End_s","Velocity_mps"],a.Properties.VariableNames)))
b = wind(645);
verifyEqual(tc,b.Center_m,a.Center_m+[-1.5 -5])
verifyNotEmpty(tc,wind(769.99))
verifyEmpty(tc,wind(770))
reports = fleetDisruptions("Reports");
a = reports(720);
b = reports(725);
verifyTrue(tc,a.Stale && ~a.Block && b.Block)
verifyEqual(tc,[a.Age_s b.Age_s],[5 10])
verifyEmpty(tc,reports(930))
end

function testUnobservedHistoryCannotMoveBookings(tc)
d = tc.TestData;
r = d.r([1 1],:);
r.RequestID(2) = "B";
r.Arrival_s(2) = 40;
args = {d.s,d.sv,r,d.sites,d.homes,'Mode','events'};
base = runDeliveryShift(args{:});
f = runDeliveryShift(args{:},Observe=fleetDisruptions("Combined"));
verifyEmpty(tc,f.Recovery)
verifyEqual(tc,rmfield(f,'Recovery'),base)
end

function testLinkBlocksOnlyUntilFresh(tc)
d = tc.TestData;
r = d.r;
r.Arrival_s = 990;
r.Deadline_s = 1350;
obs = fleetDisruptions("Link");
args = {d.s,d.sv,r,d.sites,d.homes(1,:),'Observe',obs};
active = runDeliveryShift(args{:});
verifyEqual(tc,active.Recovery.Action,"continue")
verifyTrue(tc,active.Recovery.Stale)
verifyEqual(tc,active.Orders.Status,"delivered")
r.Arrival_s = 995;
held = runDeliveryShift(d.s,d.sv,r,d.sites,d.homes(1,:),Observe=obs);
verifyEqual(tc,held.Orders.Launch_s,1175)
verifyTrue(tc,all(held.Attempts.Decision(1:end-1)=="disruption"))
end

function testStaleReportLaunchAndReturn(tc)
d = tc.TestData;
r = d.r;
r.Arrival_s = 720;
r.Deadline_s = 1100;
args = {d.s,d.sv,r,d.sites,d.homes(1,:),'AircraftID',81};
base = runDeliveryShift(args{:});
obs = fleetDisruptions("Reports");
f = runDeliveryShift(args{:},Observe=obs,Mode="events");
verifyEqual(tc,f.Recovery.Action,["launch";"divert"])
verifyTrue(tc,all(f.Recovery.Stale))
verifyEqual(tc,f.Orders.Reason,"diverted home")
verifyTrue(tc,isnan(f.Orders.Dropoff_s))
verifyLessThan(tc,f.Orders.Landing_s,base.Orders.Landing_s)
verifyEqual(tc,f.Profiles.Position(end,:),d.homes(1,:))
verifyEqual(tc,f.Aircraft.Busy_s,f.Orders.Landing_s-720,AbsTol=1e-8)
verifyEqual(tc,f.Aircraft.Remaining_Wh,f.Orders.ReturnCharge_Wh,AbsTol=1e-8)
verifyEqual(tc,f.Energy.End_s(1:end-1),f.Energy.Start_s(2:end),AbsTol=1e-8)
verifyEqual(tc,f.Energy.To_Wh(1:end-1),f.Energy.From_Wh(2:end),AbsTol=1e-8)
at = f.Recovery.Time_s(2);
verifyEqual(tc,f.Profiles.Position(f.Profiles.Time<at,:), ...
    base.Profiles.Position(base.Profiles.Time<at,:))
verifyEqual(tc,f,runDeliveryShift(args{:},Observe=obs,Mode="detailed"))
end

function testEventModeRepricesPayloadAndRechecksReserve(tc)
d = tc.TestData;
r = d.r(ones(5,1),:);
r.RequestID = ["A";"B";"C";"D";"E"];
r.Payload_kg = [0.2;1.8;2.5;1.2;1];
r.Deadline_s(:) = 1500;
args = {d.s,d.sv,r,d.sites,d.homes(1,:),'Initial_Wh',65,'AircraftID',81};
[fast,timing] = runDeliveryShift(args{:},Mode="events");
[audit,replay] = replayFleetEvents(fast,args{:});
verifyEqual(tc,fast,replay.Detailed)
verifyGreaterThan(tc,timing.Reused,0)
verifyEqual(tc,fast.Orders.Reason(3),"overweight")
verifyTrue(tc,any(fast.Orders.Reason=="undercharged"))
verifyGreaterThan(tc,height(replay.Unresolved),0)
verifyEqual(tc,audit.MissedConflicts,0)
verifyEmpty(tc,replay.Close)
end

function testEventsWithChargingAndArbitraryIDs(tc)
d = tc.TestData;
r = d.r(ones(4,1),:);
r.RequestID = ["A";"B";"C";"D"];
r.Arrival_s = [0;15;110;150];
r.Payload_kg = [1;2;0.4;1.6];
r.Priority(3) = "urgent";
h = chargingHub("Depot",1:3,2,Outages_s=[40 120 0]);
args = {d.s,d.sv,r,d.sites,d.homes,'Hubs',h,'Initial_Wh',[120;100;120], ...
    'AircraftID',[17;4;28],'CruiseSpeed',[6;8;5],'Duration_s',260,'Policy','deadline-first'};
[fast,timing] = runDeliveryShift(args{:},Mode="events");
[audit,replay] = replayFleetEvents(fast,args{:});
verifyEqual(tc,fast,replay.Detailed)
verifyNotEmpty(tc,fast.Charging)
verifyGreaterThan(tc,timing.Reused,0)
verifyTrue(tc,audit.LogsMatch)
end

function testEventModeKeepsParkedConflict(tc)
d = tc.TestData;
homes = d.homes(1:2,:);
homes(2,:) = [0 5 10.5];
args = {d.s,d.sv,d.r,d.sites,homes,'Initial_Wh',[120;24],'Duration_s',11};
fast = runDeliveryShift(args{:},Mode="events");
[audit,replay] = replayFleetEvents(fast,args{:});
verifyGreaterThan(tc,audit.Conflicts,0)
verifyEqual(tc,fast.Orders.Status,"pending")
verifyEqual(tc,replay.Attempts,fast.Attempts)
fast.Attempts.Decision(1) = "not selected";
verifyError(tc,@() replayFleetEvents(fast,args{:}),"UAV:Replay:Mismatch")
end

function testEventModeEmptyShift(tc)
d = tc.TestData;
args = {d.s,d.sv,d.r([],:),d.sites,d.homes};
fast = runDeliveryShift(args{:},Mode="events");
verifyEqual(tc,fast,runDeliveryShift(args{:}))
audit = replayFleetEvents(fast,args{:});
verifyEqual(tc,audit.ClearanceError_m,0)
end

function testOneAircraftAndCustomID(tc)
d = tc.TestData;
run = runDeliveryShift(d.s,d.sv,d.r,d.sites,d.homes(1,:),AircraftID=81);
verifyEqual(tc,run.Orders.UAV,81)
verifyEqual(tc,unique(run.Energy.UAV),81)
verifyEqual(tc,run.Attempts.UAV,81)
verifyEqual(tc,run.Minimum_m,Inf)
verifyEmpty(tc,run.Separation)
verifyEqual(tc,run.Summary.Utilization,run.Aircraft.Utilization)
end

function testIDsAndCruiseSpeed(tc)
d = tc.TestData;
args = {d.s,d.sv,d.r,d.sites,d.homes(1:2,:),'AircraftID',[42;17]};
tie = runDeliveryShift(args{:});
verifyEqual(tc,tie.Orders.UAV,17)
verifyEqual(tc,tie.Separation{:,1:2},[42 17])
fast = runDeliveryShift(args{:},CruiseSpeed=[8;4]);
verifyEqual(tc,fast.Orders.UAV,42)
verifyEqual(tc,fast.Orders.Dropoff_s,tie.Orders.Dropoff_s)
hub = runDeliveryShift(args{:},Initial_Wh=[100;120],Hubs=chargingHub("A",1,1));
verifyEqual(tc,hub.Charging.UAV(1),42)
verifyEqual(tc,hub.Orders.UAV,17)
verifyError(tc,@() runDeliveryShift(args{:},CruiseSpeed=[2;4;6]),"UAV:Shift:Fleet")
verifyError(tc,@() runDeliveryShift(d.s,d.sv,d.r,d.sites,d.homes,AircraftID=[1;1;2]), ...
    "UAV:Shift:IDs")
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

function testSharedPortAndTwoPortControl(tc)
d = tc.TestData;
% Both packs need 20 Wh. A 600 W port takes exactly 120 seconds.
args = {d.s,d.sv,d.r([],:),d.sites,d.homes,'Initial_Wh',[100;100;120],'Duration_s',240};
one = runDeliveryShift(args{:},Hubs=chargingHub("A",[2 1],1));
two = runDeliveryShift(args{:},Hubs=chargingHub("A",[2 1],2));
verifyEqual(tc,one.Charging.UAV,[1;2]);
verifyEqual(tc,one.Charging.Start_s,[0;120]);
verifyEqual(tc,one.Charging.End_s,[120;240]);
verifyEqual(tc,one.Aircraft.Queue_s,[0;120;0]);
verifyEqual(tc,two.Charging.Start_s,[0;0]);
verifyEqual(tc,two.Charging.Port,[1;2]);
verifyEqual(tc,two.Summary.Queue_s,0);
verifyEqual(tc,one.Aircraft.Remaining_Wh,[120;120;120]);
verifyEqual(tc,two.Aircraft.Remaining_Wh,one.Aircraft.Remaining_Wh);
end

function testStationOutageReschedulesDispatch(tc)
d = tc.TestData;
args = {d.s,d.sv,d.r,d.sites,d.homes,'Initial_Wh',[100;24;24],'Duration_s',190};
normal = runDeliveryShift(args{:},Hubs=chargingHub("A",1,1));
out = runDeliveryShift(args{:},Hubs=chargingHub("A",1,1,Outages_s=[60 120 0]));
verifyEqual(tc,normal.Orders.Launch_s,120);
verifyEqual(tc,out.Orders.Launch_s,180);
verifyEqual(tc,out.Aircraft.Queue_s,[60;0;0]);
verifyEqual(tc,out.Charging.Start_s,[0;120]);
verifyEqual(tc,out.Charging.End_s,[60;180]);
verifyEqual(tc,out.Charging.From_Wh,[100;110]);
verifyEqual(tc,out.Charging.To_Wh,[110;120]);
verifyEqual(tc,out.Orders.Status,"active");
verifyEqual(tc,out.Aircraft.Remaining_Wh,[120-(800+9*700)/3600;24;24],AbsTol=1e-10);
end

function testPortFailureAndCompatibility(tc)
d = tc.TestData;
h = chargingHub("A",1:3,2,Power_W=[600 300],Compatible=logical([1 1;1 0;0 0]), ...
    Outages_s=[30 120 1]);
f = runDeliveryShift(d.s,d.sv,d.r([],:),d.sites,d.homes,Hubs=h, ...
    Initial_Wh=[100;100;100],Duration_s=90);
verifyEqual(tc,f.Charging.Port,[1;2]);
verifyEqual(tc,f.Charging.UAV,[1;1]);
verifyEqual(tc,f.Aircraft.Remaining_Wh,[110;100;100],AbsTol=1e-10);
verifyEqual(tc,f.Aircraft.Queue_s,[0;90;0]);
verifyEqual(tc,f.Aircraft.Added_Wh,[10;0;0],AbsTol=1e-10);
end

function testTurnaroundAndPartialChargeAtCutoff(tc)
d = tc.TestData;
trip = runDeliveryMission(d.s,d.sv);
stop = trip.Duration_s+50;
h = chargingHub("A",1,1,Power_W=360,Turnaround_s=30);
f = runDeliveryShift(d.s,d.sv,d.r,d.sites,d.homes,Hubs=h,Duration_s=stop);
verifyEqual(tc,f.Charging.Start_s,trip.Duration_s+30,AbsTol=1e-10);
verifyEqual(tc,f.Charging.End_s,stop);
verifyEqual(tc,f.Aircraft.Remaining_Wh(1),trip.Energy.Remaining_Wh+2,AbsTol=1e-10);
verifyEqual(tc,f.Summary.Queue_s,0);
verifyEqual(tc,f.Aircraft.Charging_s,[20;0;0],AbsTol=1e-10);
end

function testIndependentHubsAndInvalidConfigurations(tc)
d = tc.TestData;
args = {d.s,d.sv,d.r([],:),d.sites,d.homes,'Initial_Wh',[100;100;120],'Duration_s',60};
hubs = [chargingHub("A",1,1),chargingHub("B",2,1,Power_W=300)];
f = runDeliveryShift(args{:},Hubs=hubs);
verifyEqual(tc,f.Charging.Hub,["A";"B"]);
verifyEqual(tc,f.Aircraft.Remaining_Wh,[110;105;120]);
verifyError(tc,@() runDeliveryShift(args{:},Hubs=[hubs chargingHub("C",1,1)]),"UAV:Shift:Hubs");
verifyError(tc,@() runDeliveryShift(args{:},Hubs=chargingHub("A",4,1)),"UAV:Shift:Hubs");
verifyError(tc,@() chargingHub("A",1,1,Outages_s=[30 20 1]),"UAV:Hub:Outage");
verifyError(tc,@() chargingHub("A",1,2,Compatible=true),"UAV:Hub:Compatibility");
end

function testUrgentArrivalDuringOutage(tc)
d = tc.TestData;
% UAV 1 would finish at 120 s. Its interrupted charge ends at 180 s.
% Two orders are then waiting and only the older one is due at 200 s.
r = d.r([1 1],:);
r.RequestID(2) = "U";
r.Arrival_s(2) = 130;
r.Priority(2) = "urgent";
r.Deadline_s = [200;330];
hub = chargingHub("A",1,1,Outages_s=[90 150 0]);
args = {d.s,d.sv,r,d.sites,d.homes,'Initial_Wh',[100;24;24],'Hubs',hub,'Duration_s',210};
priority = runDeliveryShift(args{:});
deadline = runDeliveryShift(args{:},Policy="deadline-first");
verifyEqual(tc,priority.Policy,"urgent-first");
verifyEqual(tc,priority.Orders.Launch_s(2),180);
verifyEqual(tc,priority.Orders.Status(1),"expired");
verifyEqual(tc,deadline.Orders.Launch_s(1),180);
verifyEqual(tc,deadline.Orders.Status(2),"pending");
verifyEqual(tc,priority.Charging,deadline.Charging);
verifyEqual(tc,priority.Attempts(priority.Attempts.Time_s<130,:), ...
    deadline.Attempts(deadline.Attempts.Time_s<130,:));
verifyFalse(tc,any(priority.Attempts.RequestID=="U" & priority.Attempts.Time_s<130));
end

function testDeadlineTieAndCommittedFlight(tc)
d = tc.TestData;
base = runDeliveryShift(d.s,d.sv,d.r,d.sites,d.homes,Policy="deadline-first");
r = d.r([1 1 1],:);
r.RequestID = ["A";"B";"U"];
r.Arrival_s(2:3) = [5;10];
r.Priority(3) = "urgent";
run = runDeliveryShift(d.s,d.sv,r,d.sites,d.homes,Policy="deadline-first");
verifyEqual(tc,run.Orders(1,:),base.Orders);
verifyEqual(tc,run.Attempts(run.Attempts.Time_s<5,:),base.Attempts);
atTen = run.Attempts.RequestID(run.Attempts.Time_s==10);
verifyEqual(tc,atTen(1),"U");
verifyEqual(tc,atTen(end),"B");
end
