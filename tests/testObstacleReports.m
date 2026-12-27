function tests = testObstacleReports
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
routes = {[0 -20 0.5; 0 0 0.5; 20 0 0.5],[-5 35 0.5; 5 35 0.5]};
tc.TestData.routes = routes;
tc.TestData.f = evaluateConstrainedSchedule(routes,[0 0],4,2,60);
tc.TestData.track = struct("StartTime",2,"EndTime",18, ...
    "Position",[10 -8.5 0.5],"Velocity",[0 1 0]);
tc.TestData.sv = makeValidator(50);
end

function testNoiselessSamplesFollowContinuousTurns(tc)
d = tc.TestData;
state = rng;
[truth,r] = simulateObstacleReports(d.track,123,d.sv,MaxDelay=0,PositionStd=0,VelocityStd=0);
verifyEqual(tc,rng,state);
verifyEqual(tc,numel(truth),6);
verifyEqual(tc,r.Received_s-r.Sample_s,0.5*ones(height(r),1));
for i = 1:numel(truth)
    m = truth(i);
    select = r.Sample_s>=m.StartTime & r.Sample_s<m.EndTime;
    expected = m.Position+(r.Sample_s(select)-m.StartTime).*m.Velocity;
    verifyEqual(tc,r.Position_m(select,:),expected,"AbsTol",1e-12);
    if i<numel(truth)
        verifyEqual(tc,m.Position+(m.EndTime-m.StartTime)*m.Velocity,truth(i+1).Position,"AbsTol",1e-12);
    end
end
verifyEqual(tc,truth(end).Velocity,[0 0 0]);
end

function testReproducibleNoiseAndDelay(tc)
d = tc.TestData;
[a,r,cleanFirst] = simulateObstacleReports(d.track,78,d.sv);
[b,s] = simulateObstacleReports(d.track,78,d.sv);
[c,clean] = simulateObstacleReports(d.track,78,d.sv,VelocityStd=0,PositionStd=0);
verifyEqual(tc,a,b);
verifyEqual(tc,a,c);
verifyEqual(tc,r,s);
verifyNotEqual(tc,r.Position_m,clean.Position_m);
verifyNotEqual(tc,r.Velocity_mps,clean.Velocity_mps);
verifyEqual(tc,cleanFirst.Position,clean.Position_m(1,:));
verifyEqual(tc,cleanFirst.Velocity,clean.Velocity_mps(1,:));
verifyEqual(tc,cleanFirst.StartTime,r.Received_s(1));
verifyGreaterThanOrEqual(tc,r.Sample_s(1),d.track.StartTime);
verifyLessThanOrEqual(tc,r.Sample_s(1),d.track.StartTime+9);
end

function testLateFallbackCannotEarnPass(tc)
d = tc.TestData;
tracking.Fleet.After = d.f;
tracking.Fleet.Threshold = 2;
tracking.Map = d.sv.Map;
tracking.Margin = 0.5;
tracking.Routes = d.routes;
tracking.Trials = table(1,10001,max(d.f.ArrivalTimes),d.f.Delays,[4 4], ...
    max(d.f.ArrivalTimes)-d.f.Delays, ...
    VariableNames=["Trial","Seed","RevisedFinish_s","RevisedDeparture_s","Speed_mps","ReferenceDurations_s"]);
dynamic.Trials = table(1,10001,30,true,VariableNames=["Trial","Seed","After_m","Passed"]);
dynamic.Obstacle = d.track;
dynamic.Obstacle.StartTime = 10;
dynamic.Obstacle.Position = [0 -35 0.5];
result = uncertainObstacleExperiment(tracking,dynamic,d.sv.StateSpace,0.5);
verifyGreaterThan(tc,result.Trials.UpdatedMin_m,2);
verifyEqual(tc,result.Trials.UpdatedAction,"late");
verifyFalse(tc,result.Trials.UpdatedPassed);
verifyFalse(tc,result.Trials.UpdatedResolved);
end

function testTrueDistanceIncludesBlindIntervalAndTurns(tc)
d = tc.TestData;
first = d.track;
first.Position = [10 -10 0.5];
first.EndTime = 12;
next = first;
next.StartTime = 12;
next.EndTime = Inf;
next.Position = [10 0 0.5];
next.Velocity = [2 0 0];
encounter = movingSeparation(d.f,[first next]);
verifyEqual(tc,encounter.Minimum,0,"AbsTol",1e-10);
verifyEqual(tc,encounter.Time,12,"AbsTol",1e-10);
end

function testLateAndFutureReports(tc)
d = tc.TestData;
r = logOfPositions([7; 8; 9],[50; 10; 10]);
plan = guardFinalLeg(d.routes,d.f,1,r,2,0.5,d.sv);
verifyEqual(tc,plan.Action,"release");
verifyEqual(tc,plan.DecisionTime,7.5);
verifyEqual(tc,plan.LastSample,6.5);
truncated = guardFinalLeg(d.routes,d.f,1,r(1,:),2,0.5,d.sv);
verifyEqual(tc,plan,truncated);
late = guardFinalLeg(d.routes,d.f,1,r(2:end,:),2,0.5,d.sv);
verifyFalse(tc,late.Resolved);
verifyEqual(tc,late.Action,"late");
verifyEqual(tc,late.Flight,d.f);
verifyEmpty(tc,late.History);
end

function testHistoryIncludesOnlyDeliveredObservations(tc)
d = tc.TestData;
r = logOfPositions((2:0.5:10)',10*ones(17,1));
% Block the early detour so that all three decision times are exercised.
plan = guardFinalLeg(d.routes,d.f,1,r,2,0.5,makeValidator(3),MaxWait=1);
verifyEqual(tc,plan.History.Decision_s,[6;7.5;8.5]);
for i = 1:height(plan.History)
    row = plan.History(i,:);
    expected = find(r.Received_s<=row.Decision_s,4,"last");
    verifyEqual(tc,(row.FirstIndex:row.LastIndex)',expected);
end
end

function testInvalidTrialRejectedBeforeSurvey(tc)
verifyError(tc,@() replayObstacleTrial(101),"UAV:Replay:Trial");
end

function testBypassAfterWaitingPreservesSpentTime(tc)
d = tc.TestData;
r = logOfPositions([7;8],[10;10]);
plan = guardFinalLeg(d.routes,d.f,1,r,2,0.5,d.sv,MaxWait=1);
verifyEqual(tc,plan.Action,"hold-detour");
verifyEqual(tc,plan.Wait,1);
verifyEqual(tc,plan.Flight.Profiles(1).WaypointArrival(2),7);
verifyGreaterThan(tc,plan.Flight.Profiles(1).WaypointDeparture(2),9.5);
verifyEqual(tc,plan.Flight.Profiles(2),d.f.Profiles(2));
end

function testNoReleaseAfterWaitBudget(tc)
d = tc.TestData;
r = logOfPositions([7;8],[10;10]);
plan = guardFinalLeg(d.routes,d.f,1,r,2,0.5,makeValidator(3),MaxWait=1);
verifyEqual(tc,plan.Action,"exhausted");
verifyFalse(tc,plan.Resolved);
verifyEqual(tc,plan.Wait,1);
end

function r = logOfPositions(received,x)
r = table(received-0.5,received,[x zeros(size(x)) 0.5*ones(size(x))], ...
    zeros(numel(x),3),VariableNames=["Sample_s","Received_s","Position_m","Velocity_mps"]);
end

function sv = makeValidator(width)
space = stateSpaceSE3();
space.StateBounds(1:3,:) = repmat([-60 60],3,1);
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-50:50,-width:width,-2:2);
setOccupancy(map,[x(:) y(:) z(:)]+0.5,zeros(numel(x),1));
sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
end
