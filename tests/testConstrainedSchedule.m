function tests = testConstrainedSchedule
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end

function testRampsAndVerticalTurn(tc)
% First leg reaches 4 m/s, second leg peaks at 2 m/s. A 90 degree
% change of travel direction takes 1.5 s, entirely at the corner.
route = [0 0 0; 12 0 0; 12 0 2];
routes = {route,[0 20 0; 5 20 0]};
f = evaluateConstrainedSchedule(routes,[1 0],[4 3],2,60);
p = f.Profiles(1);
verifyEqual(tc,p.Time,[0; 1; 3; 4; 6; 7.5; 8.5; 9.5],"AbsTol",1e-12);
verifyEqual(tc,vecnorm(p.Velocity,2,2),[0; 0; 4; 4; 0; 0; 2; 0],"AbsTol",1e-12);
verifyEqual(tc,p.Position(5:6,:),repmat(route(2,:),2,1));
verifyLessThanOrEqual(tc,vecnorm(p.Acceleration,2,2),2);
dt = diff(p.Time);
verifyEqual(tc,diff(p.Velocity),dt.*p.Acceleration(1:end-1,:),"AbsTol",1e-12);
verifyEqual(tc,diff(p.Position),dt.*(p.Velocity(1:end-1,:)+p.Velocity(2:end,:))/2,"AbsTol",1e-12);
verifyEqual(tc,p.Position(end,:),route(end,:));
verifyEqual(tc,f.Positions{2}(end,:),routes{2}(end,:));
end

function testAcceleratingCrossingBetweenFrames(tc)
% From rest each travels t^2 metres. They meet at t=0.25, between
% playback frames, while both vehicles are still accelerating.
routes = {[-1/16 0 0; 2 0 0],[0 -1/16 0; 0 2 0]};
f = evaluateConstrainedSchedule(routes,[0 0],8,2,60);
verifyEqual(tc,f.ClosestTime,0.25,"AbsTol",1e-10);
verifyEqual(tc,f.Minimum,0,"AbsTol",1e-10);
verifyEqual(tc,min(f.Separation),f.Minimum,"AbsTol",1e-10);
end

function testHoldDuringTurn(tc)
% UAV 1 turns at t=2..5. UAV 2 passes through the corner at t=3.
routes = {[-2 0 0; 0 0 0; 0 2 0],[0 0 -2; 0 0 2]};
f = evaluateConstrainedSchedule(routes,[0 1.5],2,2,30);
verifyEqual(tc,f.ClosestTime,3,"AbsTol",1e-10);
verifyEqual(tc,f.Minimum,0,"AbsTol",1e-10);
end

function testEndpointHolds(tc)
routes = {[0 0 0; 2 0 0],[0 -4 0; 0 4 0],[2 -4 0; 2 4 0]};
f = evaluateConstrainedSchedule(routes,[4 0 5],2,2,60);
verifyEqual(tc,f.PairMinimum(1:2),[0; 0],"AbsTol",1e-10);
verifyEqual(tc,f.PairClosestTime(1:2),[2.5; 7.5],"AbsTol",1e-10);
end

function testSearchUsesMotionLimits(tc)
routes = {[-2 0 0; 2 0 0],[0 -2 0; 0 2 0],[0 0 10; 2 0 10]};
f = scheduleThreeUAVs(routes,8,1,0,Acceleration=2,TurnRate=60);
verifyEmpty(tc,f.After);
f = scheduleThreeUAVs(routes,8,1,2,Acceleration=2,TurnRate=60);
verifyGreaterThanOrEqual(tc,f.After.Minimum,1);
verifyEqual(tc,sum(f.After.Delays),1);
verifyEqual(tc,f.After,evaluateConstrainedSchedule(routes,f.After.Delays,8,2,60));
verifyError(tc,@() scheduleThreeUAVs(routes,8,1,2,Acceleration=2),"UAV:Schedule:Limits");
verifyError(tc,@() evaluateConstrainedSchedule({zeros(2,3),routes{2}},[0 0],8,2,60), ...
    "UAV:Crossing:ZeroLength");
end
