function tests = testRecovery
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
routes = {[-20 0 0.5;0 0 0.5;40 0 0.5],[-5 35 0.5;5 35 0.5]};
tc.TestData.flight = evaluateConstrainedSchedule(routes,[0 0],4,2,60);
space = stateSpaceSE3();
space.StateBounds(1:3,:) = repmat([-60 60],3,1);
map = occupancyMap3D(1);
[x,y,z] = ndgrid(-50:50,-4:4,-2:2);
setOccupancy(map,[x(:) y(:) z(:)]+0.5,zeros(numel(x),1));
tc.TestData.sv = validatorOccupancyMap3D(space,Map=map,ValidationDistance=0.5);
received = (6:0.5:35)';
tc.TestData.reports = table(received-0.5,received,repmat([35 20 0.5],numel(received),1), ...
    zeros(numel(received),3),VariableNames=["Sample_s","Received_s","Position_m","Velocity_mps"]);
tc.TestData.site = [0 0 0.5];
end

function testTemporaryLossAndFreshRelease(tc)
d = tc.TestData;
r = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,Outage=[0 5],Sites=d.site);
verifyEqual(tc,r.Outcome,"delivered");
verifyEqual(tc,r.History.State,["committed";"stale";"braking";"holding";"resume";"delivered"]);
verifyEqual(tc,r.History.Time_s(2:5),[8;8.5;10;12],AbsTol=1e-10);
verifyEqual(tc,r.History.Sample_s(2:5),[6.5;6.5;6.5;11.5]);
verifyTrue(tc,all(r.History.Received_s<=r.History.Time_s));
verifyEqual(tc,r.Wait_s,2);
verifyEqual(tc,r.Flight.Profiles(1).Position(end,:),[40 0 0.5]);
verifyEqual(tc,r.Flight.Profiles(2),d.flight.Profiles(2));
end

function testPermanentLossAndAlternateSite(tc)
d = tc.TestData;
sites = [5 10 0.5;200 0 0.5;d.site]; % Unknown, out of bounds, then reachable.
r = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,Outage=[0 Inf],MaxWait=2,Sites=sites);
verifyEqual(tc,r.Outcome,"aborted");
verifyEqual(tc,r.Reason,"fallback site 3");
verifyEqual(tc,r.Wait_s,2);
verifyEqual(tc,r.Flight.Profiles(1).Position(end,:),d.site);
verifyEqual(tc,r.History.Sample_s(end),6.5);
verifyFalse(tc,any(r.History.State=="delivered"));
end

function testUnreachableSiteAndExpiredPackets(tc)
d = tc.TestData;
r = d.reports;
r.Sample_s(r.Received_s>7) = r.Received_s(r.Received_s>7)-2;
plan = recoverFinalLeg(d.flight,1,r,7,d.sv,2,0.5,Sites=[5 10 0.5],MaxWait=1);
verifyEqual(tc,plan.Outcome,"unresolved");
verifyEqual(tc,plan.Reason,"no feasible fallback");
verifyEqual(tc,plan.Wait_s,1);
verifyEqual(tc,plan.History.Sample_s(end),6.5);
end

function testBlockedRouteWithLiveReports(tc)
d = tc.TestData;
d.reports.Position_m(:,:) = repmat([24 0 0.5],height(d.reports),1);
plan = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,Sites=d.site);
verifyEqual(tc,plan.Trigger,"blocked");
verifyEqual(tc,plan.Outcome,"aborted");
verifyEqual(tc,plan.Wait_s,4);
end

function testStopBlockedByObstacle(tc)
d = tc.TestData;
d.reports.Position_m(:,1:2) = repmat([4 0],height(d.reports),1);
r = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,Outage=[0 Inf],Sites=d.site);
verifyEqual(tc,r.Outcome,"unresolved");
verifyEqual(tc,r.Reason,"unsafe stop");
verifyFalse(tc,any(r.History.State=="holding"));
end

function testExactExpiryAndNoObservation(tc)
d = tc.TestData;
r = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,MaxAge=1);
verifyEqual(tc,r.Trigger,"none");
verifyEqual(tc,r.Flight,d.flight);
missing = recoverFinalLeg(d.flight,1,d.reports([],:),7,d.sv,2,0.5);
verifyEqual(tc,missing.Outcome,"unresolved");
verifyTrue(tc,isnan(missing.History.Sample_s(end)));
end

function testNoFutureRecoveryLeak(tc)
d = tc.TestData;
a = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,Outage=[0 5]);
d.reports.Position_m(d.reports.Received_s>12,:) = 0;
b = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,Outage=[0 5]);
verifyEqual(tc,b.Flight,a.Flight);
verifyEqual(tc,b.History,a.History);
end

function testNewLossAfterReleaseCannotEarnPass(tc)
d = tc.TestData;
r = d.reports(d.reports.Received_s<=12,:);
plan = recoverFinalLeg(d.flight,1,r,7,d.sv,2,0.5,Outage=[0 5],Sites=d.site);
verifyTrue(tc,any(plan.History.State=="resume"));
verifyEqual(tc,plan.Outcome,"unresolved");
verifyEqual(tc,plan.Reason,"updates lost again");
verifyEqual(tc,plan.History.Time_s(end),13);
end

function testInvalidOutageAndAgeLimit(tc)
d = tc.TestData;
verifyError(tc,@() recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5, ...
    Outage=[5 2]),"UAV:Recovery:Outage");
verifyError(tc,@() replayObstacleTrial(1,Outage=[1 3]),"UAV:Replay:Outage");
plan = recoverFinalLeg(d.flight,1,d.reports,7,d.sv,2,0.5,Outage=[0 Inf], ...
    MaxAge=2,MaxWait=0,Sites=d.site);
verifyEqual(tc,plan.History.Time_s(2),8.5);
verifyEqual(tc,plan.Wait_s,0);
verifyEqual(tc,plan.Outcome,"aborted");
end
