function tests = testFlightCorridors
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
space = stateSpaceSE3();
space.StateBounds(1:3,:) = [-30 30;-30 30;0 20];
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-24:24,-20:20,6:14);
setOccupancy(map,[x(:) y(:) z(:)]+0.5,zeros(numel(x),1));
tc.TestData.sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
tc.TestData.bounds = [-4 4 -8 8 9 12];
routes = {[-16 -4 10;16 -4 10];[16 4 10;-16 4 10]};
tc.TestData.jobs = table([11;32],routes,[0;0],[30;30],[4;4],[1;1], ...
    VariableNames=["UAV","Route_m","Earliest_s","Latest_s","Speed_mps","Priority"]);
end

function testOpposingTrafficAndUrgency(tc)
d = tc.TestData;
air = flightCorridors(d.sv,d.bounds);
base = scheduleFleet(d.jobs,5,Corridors=air);
verifyEqual(tc,base.Schedule.Launch_s,[0;2])
verifyEqual(tc,base.Reservations{:,3:4},[4 6;6 8],AbsTol=1e-10)
verifyEqual(tc,base.Minimum_m,8,AbsTol=1e-10)
jobs = d.jobs;
jobs.Priority(2) = 2;
priority = scheduleFleet(flipud(jobs),5,Corridors=air);
verifyEqual(tc,priority.Schedule.Launch_s,[2;0])
control = scheduleFleet(jobs,5,Corridors=flightCorridors(d.sv,d.bounds,Exclusive=false));
verifyEqual(tc,control.Schedule.Launch_s,[0;0])
verifyEmpty(tc,control.Reservations)
verifyEqual(tc,control.Minimum_m,8,AbsTol=1e-10)
end

function testRampsAndInteriorHold(tc)
d = tc.TestData;
jobs = d.jobs(1,:);
jobs.Route_m{1} = [-16 0 10;0 0 10;16 0 10];
jobs.Holds = {[2 3]};
% Two 6 s legs. Each ramp covers 4 m. The inner segment contains
% one second of braking, the entire stop and one second of acceleration.
bounds = [-1 1 -2 2 9 12;-15 -12 -2 2 9 12;12 15 -2 2 9 12];
p = scheduleFleet(jobs,5,Corridors=flightCorridors(d.sv,bounds));
verifyEqual(tc,p.Reservations{:,2:4},[2 1 2;1 5 10;3 13 14],AbsTol=1e-10)
end

function testAirborneClosureAndRelease(tc)
d = tc.TestData;
jobs = d.jobs(1,:);
jobs.Route_m{1} = [-16 0 10;-8 0 10;16 0 10];
base = scheduleFleet(jobs,5,Corridors=flightCorridors(d.sv,d.bounds));
verifyEqual(tc,base.Reservations.Enter_s,6,AbsTol=1e-10)
air = flightCorridors(d.sv,d.bounds,Closures_s=[1 2 10]);
p = scheduleFleet(jobs,5,Corridors=air,Previous=base,Now_s=2);
verifyEqual(tc,p.Schedule.Launch_s,0)
verifyEqual(tc,p.Jobs.Holds{1},[2 4])
verifyEqual(tc,p.Reservations.Enter_s,10,AbsTol=1e-10)
verifyEqual(tc,height(p.Reservations),1)
% A second notice arrives during the same wait. Its time budget must
% include the hold already committed by the first notice.
extension = flightCorridors(d.sv,d.bounds,Closures_s=[1 2 12],MaxWait_s=6);
later = scheduleFleet(p.Jobs,5,Previous=p,Now_s=5,Corridors=extension);
verifyEqual(tc,later.Reservations.Enter_s,12,AbsTol=1e-10)
extension.MaxWait_s = 5;
verifyError(tc,@() scheduleFleet(p.Jobs,5,Previous=p,Now_s=5,Corridors=extension), ...
    "UAV:Corridor:Unresolved")
done = scheduleFleet(p.Jobs,5,Previous=p,Now_s=20);
verifyEmpty(tc,done.Reservations)
verifyEqual(tc,done.Crossings,p.Crossings)
end

function testRepeatVisitsAndStaleRelease(tc)
d = tc.TestData;
jobs = d.jobs(1,:);
jobs.Route_m{1} = [-16 0 10;16 0 10;-16 0 10];
base = scheduleFleet(jobs,5,Corridors=flightCorridors(d.sv,d.bounds));
verifyEqual(tc,base.Reservations{:,3:4},[4 6;17 19],AbsTol=1e-10)
later = scheduleFleet(jobs,5,Previous=base,Now_s=7);
verifyEqual(tc,later.Reservations,base.Reservations(2,:))
end

function testLateClosureFailsExplicitly(tc)
d = tc.TestData;
jobs = d.jobs(1,:);
base = scheduleFleet(jobs,5,Corridors=flightCorridors(d.sv,d.bounds));
air = flightCorridors(d.sv,d.bounds,Closures_s=[1 5 7]);
verifyError(tc,@() scheduleFleet(jobs,5,Previous=base,Now_s=5,Corridors=air), ...
    "UAV:Corridor:Unresolved")
end

function testWaitLimitAndCancelledBooking(tc)
d = tc.TestData;
jobs = d.jobs;
jobs.Earliest_s(:) = 2;
base = scheduleFleet(jobs,5,Corridors=flightCorridors(d.sv,d.bounds));
air = flightCorridors(d.sv,d.bounds,Closures_s=[1 0 20],MaxWait_s=3);
p = scheduleFleet(jobs,5,Corridors=air,Previous=base,Now_s=1);
verifyTrue(tc,all(isnan(p.Schedule.Launch_s)))
verifyEqual(tc,p.Schedule.Reason,["wait limit";"wait limit"])
verifyEmpty(tc,p.Reservations)
verifyEqual(tc,p.Schedule.ConflictRejections,[4;4])
end

function testRouteAndAltitudeValidation(tc)
d = tc.TestData;
jobs = d.jobs(1,:);
jobs.Route_m{1}(2,3) = 8;
air = flightCorridors(d.sv,d.bounds);
verifyError(tc,@() scheduleFleet(jobs,5,Corridors=air),"UAV:Corridor:Altitude")
% An obstruction on the approach must block the whole route.
sv = validatorOccupancyMap3D(d.sv.StateSpace,Map=copy(d.sv.Map),ValidationDistance=0.5);
setOccupancy(sv.Map,[-11 -4 10],1);
verifyError(tc,@() scheduleFleet(d.jobs,5,Corridors=flightCorridors(sv,d.bounds)), ...
    "UAV:Corridor:Route")
verifyError(tc,@() flightCorridors(d.sv,d.bounds,Closures_s=[2 3 5]),"UAV:Corridor:Closure")
verifyError(tc,@() flightCorridors(d.sv,[0 5 2 3 11 10]),"UAV:Corridor:Bounds")
end

function testPhysicalSeparationStillRequired(tc)
d = tc.TestData;
% No shared reservation in the small box. Endpoints are 8 m apart
% laterally, so change one route to cross the other outside the box.
jobs = d.jobs;
jobs.Route_m{2} = [12 12 10;12 -12 10];
jobs.Earliest_s(2) = 3;
p = scheduleFleet(jobs,3,Corridors=flightCorridors(d.sv,d.bounds));
verifyGreaterThan(tc,p.Schedule.Launch_s(2),3)
verifyGreaterThanOrEqual(tc,p.Minimum_m,3)
verifyEqual(tc,p.Reservations.UAV,11)
end
