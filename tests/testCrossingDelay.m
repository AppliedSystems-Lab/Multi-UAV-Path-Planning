function tests = testCrossingDelay
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end

function testBetweenSampleCrossing(tc)
% At t=0 and t=0.5 both separations exceed 2 m. At t=0.25 they meet.
a = [-2 0 0; 14 0 0];
b = [0 -2 0; 0 14 0];
r = resolveCrossingDelay(a,b,8,2);
verifyGreaterThan(tc,min(interp1(r.Before.Time,r.Before.Separation,[0 0.5])),2);
verifyEqual(tc,r.Before.Minimum,0,"AbsTol",1e-12);
verifyEqual(tc,r.Before.ClosestTime,0.25,"AbsTol",1e-12);
verifyEqual(tc,r.After.Delay,1);
verifyEqual(tc,r.After.Minimum,2,"AbsTol",1e-12); % UAV 2 holding at start
end

function testFirstSuccessfulDelay(tc)
a = [-34 0 0; 34 0 0];
b = [0 -34 0; 0 34 0];
r = resolveCrossingDelay(a,b,8,10);
verifyEqual(tc,r.After.Delay,2);
verifyEqual(tc,r.After.Minimum,8*sqrt(2),"AbsTol",1e-12);
verifyEqual(tc,r.After.ArrivalTimes,[8.5 10.5]);
end

function testAltitudeSeparation(tc)
a = [-34 0 0; 34 0 0];
b = [0 -34 10; 0 34 10];
r = resolveCrossingDelay(a,b,8,10);
verifyEqual(tc,r.After.Delay,0);
verifyEqual(tc,r.After.Minimum,10);
end

function testSharedDestinationRemainsInConflict(tc)
r = resolveCrossingDelay([-12 0 0; 0 0 0],[0 -20 0; 0 0 0],8,5);
verifyEmpty(tc,r.After);
end

function testClimbAndTurnAcrossWaypoint(tc)
% Each UAV travels 2 m vertically, then crosses the other at t=5 s.
a = [-3 0 -2; -3 0 0; 0 0 0; 3 0 0];
b = [0 -3 2; 0 -3 0; 0 3 0];
r = resolveCrossingDelay(a,b,1,1);
verifyEqual(tc,r.Before.ClosestTime,5,"AbsTol",1e-12);
verifyEqual(tc,r.Before.Minimum,0,"AbsTol",1e-12);
verifyEqual(tc,r.Before.ConflictDuration,sqrt(2),"AbsTol",1e-12);
verifyEqual(tc,r.After.Delay,2);
verifyEqual(tc,r.After.Minimum,sqrt(2),"AbsTol",1e-12);
verifyEqual(tc,r.After.ConflictDuration,0);
verifyEqual(tc,r.After.Position2(r.After.Time<=2,:), ...
    repmat(b(1,:),nnz(r.After.Time<=2),1));
verifyEqual(tc,r.After.Position1(end,:),a(end,:));
verifyEqual(tc,r.After.Position2(end,:),b(end,:));
end

function testTwoEncountersWithAltitudeChanges(tc)
a = [-2 0 0; 2 0 0; -2 0 0];
b = [0 0 -2; 0 0 2; 0 0 -2];
r = resolveCrossingDelay(a,b,1,1);
verifyEqual(tc,r.Before.ConflictDuration,2*sqrt(2),"AbsTol",1e-12);
verifyEqual(tc,r.Before.ClosestTime,2,"AbsTol",1e-12);
end

function testParallelFlightAndArrivalHold(tc)
% 2 s together, then UAV 2 moves another sqrt(3) m before exiting.
r = resolveCrossingDelay([0 0 0; 2 0 0],[0 1 0; 6 1 0],1,2);
verifyEqual(tc,r.Before.ConflictDuration,2+sqrt(3),"AbsTol",1e-12);
verifyEmpty(tc,r.After);
end

function testRepeatedWaypointRejected(tc)
verifyError(tc,@() resolveCrossingDelay([0 0 0; 1 0 0; 1 0 0], ...
    [0 0 0; 1 1 1],1,1),"UAV:Crossing:ZeroLength");
end
