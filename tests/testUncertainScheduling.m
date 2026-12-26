function tests = testUncertainScheduling
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
tc.TestData.routes = {[-30 0 0; 30 0 0],[0 -30 0; 0 30 0],[0 0 20; 1 0 20]};
end

function testIndependentBoundsAndBudget(tc)
routes = tc.TestData.routes;
% At 3 and 5 m/s the crossing times differ by 3.5 s. Opposite launch
% errors can remove another 2 s from the planned departure gap.
nominal = scheduleThreeUAVs(routes,4,2,7,Acceleration=2,TurnRate=60);
jitter = scheduleThreeUAVs(routes,4,2,7,Acceleration=2,TurnRate=60,DepartureError=1);
speed = scheduleThreeUAVs(routes,4,2,7,Acceleration=2,TurnRate=60,SpeedError=1);
limited = scheduleThreeUAVs(routes,4,2,6,Acceleration=2,TurnRate=60,DepartureError=1,SpeedError=1);
verifyEqual(tc,sum(nominal.After.Delays),1);
verifyEqual(tc,sum(jitter.After.Delays),3);
verifyEqual(tc,sum(speed.After.Delays),5);
verifyEmpty(tc,limited.After);
end

function testAllBoundaryCombinations(tc)
routes = tc.TestData.routes;
r = scheduleThreeUAVs(routes,4,2,7,Acceleration=2,TurnRate=60,DepartureError=1,SpeedError=1);
verifyEqual(tc,sort(r.After.Delays),[0 0 7]);
corners = 2*(dec2bin(0:63,6)-'0')-1;
for i = 1:64
    d = r.After.Delays+corners(i,1:3);
    f = evaluateConstrainedSchedule(routes,d-min(d),4+corners(i,4:6),2,60);
    verifyGreaterThanOrEqual(tc,f.Minimum,r.Threshold);
end
end

function testTurnHoldAndShortLegs(tc)
% UAV 1 reaches the corner after 2 s and stays for a 3 s turn.
% UAV 2 passes through at 4.25 s at nominal speed. Delaying it costs less.
routes = {[-2 0 0; 0 0 0; 0 2 0],[0 0 -18; 0 0 18],[3 0 3; 3 0 3.05]};
r = scheduleThreeUAVs(routes,8,0.5,4,Acceleration=2,TurnRate=30,DepartureError=0.1,SpeedError=1);
verifyEqual(tc,r.After.Delays,[0 2 0]);
verifyGreaterThanOrEqual(tc,r.After.Minimum,0.5);
end

function testSharedDestinationNeverClears(tc)
routes = {[0 0 0; 1 0 0],[1 2 0; 1 0 0],[4 2 0; 4 3 0]};
r = scheduleThreeUAVs(routes,8,0.5,15,Acceleration=2,TurnRate=60,DepartureError=1,SpeedError=1);
verifyEmpty(tc,r.After);
end

function testInvalidBounds(tc)
routes = tc.TestData.routes;
verifyError(tc,@() scheduleThreeUAVs(routes,4,2,7,DepartureError=1),"UAV:Schedule:Uncertainty");
verifyError(tc,@() scheduleThreeUAVs(routes,4,2,7,Acceleration=2,TurnRate=60,SpeedError=4), ...
    "UAV:Schedule:Uncertainty");
end
