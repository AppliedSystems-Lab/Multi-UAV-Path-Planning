function tests = testMovingObstacle
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
routes = {[-20 0 0.5; 0 0 0.5; 20 0 0.5],[-5 15 0.5; 5 15 0.5]};
tc.TestData.routes = routes;
tc.TestData.flight = evaluateConstrainedSchedule(routes,[0 0],4,2,60);
% First vehicle reaches x=10 at 10.5 s, after a planned stop at t=7.
tc.TestData.track = struct("StartTime",2,"EndTime",18, ...
    "Position",[10 -8.5 0.5],"Velocity",[0 1 0]);
tc.TestData.validator = makeValidator(20);
end

function testBetweenFrameEncounterAndLifetime(tc)
f = tc.TestData.flight;
o = tc.TestData.track;
o.Position = [10.1 -8.525 0.5];
hit = movingSeparation(f,o);
verifyEqual(tc,hit.Vehicle,1);
verifyEqual(tc,hit.Time,10.525,"AbsTol",1e-10);
verifyEqual(tc,hit.Minimum,0,"AbsTol",1e-10);
o.EndTime = 9;
early = movingSeparation(f,o);
verifyEqual(tc,early.Time,9,"AbsTol",1e-10);
verifyGreaterThan(tc,early.Minimum,5);
o.StartTime = 15;
o.EndTime = 19;
clear = movingSeparation(f,o);
verifyEqual(tc,clear.Minimum,Inf);
end

function testNoConflictLeavesFlightUntouched(tc)
d = tc.TestData;
o = d.track;
o.Position(3) = 30;
plan = replanMovingObstacle(d.routes,d.flight,d.validator,o,2,0.5);
verifyEqual(tc,plan.Action,"unchanged");
verifyEqual(tc,plan.After,d.flight);
end

function testWaitAndDepartureContinuity(tc)
d = tc.TestData;
plan = replanMovingObstacle(d.routes,d.flight,d.validator,d.track,2,0.5,Offsets=12);
verifyEqual(tc,plan.Action,"hold");
verifyEqual(tc,plan.After.Hold,[1 2 3]);
verifyEqual(tc,plan.After.Profiles(1).WaypointDeparture(2),10);
verifyEqual(tc,plan.After.Profiles(2),d.flight.Profiles(2));
verifyEqual(tc,plan.After.ArrivalTimes-d.flight.ArrivalTimes,[3 0],"AbsTol",1e-12);
verifyGreaterThanOrEqual(tc,plan.Predicted.Minimum,2.5);
end

function testDetourPreservesInboundMotion(tc)
d = tc.TestData;
plan = replanMovingObstacle(d.routes,d.flight,d.validator,d.track,2,0.5,MaxWait=0,Offsets=8);
verifyEqual(tc,plan.Action,"detour");
verifyEqual(tc,plan.Routes{1}([1 2 end],:),d.routes{1});
verifyEqual(tc,plan.Deadline,7);
p = plan.After.Profiles(1);
idx = p.Time<=plan.Deadline;
original = d.flight.Profiles(1);
for name = ["Time","Position","Velocity"]
    verifyEqual(tc,p.(name)(idx,:),original.(name)(original.Time<=7,:));
end
verifyGreaterThanOrEqual(tc,plan.Predicted.Minimum,2.5);
end

function testLateAndBlockedReturnNoPlan(tc)
d = tc.TestData;
late = d.track;
late.StartTime = 6.5;
late.Position(2) = -4;
plan = replanMovingObstacle(d.routes,d.flight,d.validator,late,2,0.5);
verifyEqual(tc,plan.Action,"unresolved");
verifyEmpty(tc,plan.After);
blocked = replanMovingObstacle(d.routes,d.flight,makeValidator(2),d.track,2,0.5,MaxWait=1,Offsets=8);
verifyEqual(tc,blocked.Action,"unresolved");
verifyEmpty(tc,blocked.After);
end

function testPeerConflictRejectsWait(tc)
% UAV 2 crosses the stop at 10 s. A three-second hold would hit it.
d = tc.TestData;
routes = {d.routes{1},[0 -10 0.5; 0 10 0.5]};
f = evaluateConstrainedSchedule(routes,[0 6.5],4,2,60);
verifyGreaterThan(tc,f.Minimum,2);
plan = replanMovingObstacle(routes,f,makeValidator(2),d.track,2,0.5,Offsets=8);
verifyEmpty(tc,plan.After);
end

function sv = makeValidator(width)
space = stateSpaceSE3();
space.StateBounds(1:3,:) = repmat([-30 30],3,1);
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-25:25,-width:width,-3:3);
setOccupancy(map,[x(:) y(:) z(:)]+0.5,zeros(numel(x),1));
sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
end
