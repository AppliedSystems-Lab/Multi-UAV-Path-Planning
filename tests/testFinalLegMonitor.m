function tests = testFinalLegMonitor
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
routes = {[-20 0 0; 0 0 0; 20 0 0],[-5 35 0; 5 35 0]};
tc.TestData.flight = evaluateConstrainedSchedule(routes,[0 0],4,2,60);
end

function testDecisionGapAndStaleMeasurement(tc)
% UAV 1 leaves at 7 s and reaches x=10 at 10.5 s. A one-second-old
% measurement at y=-5 must be projected to y=-4 at receipt.
f = tc.TestData.flight;
r = reports([6;6.5],[10 -5.5 0;10 -5 0]);
r.Velocity_mps(:,2) = 1;
events = monitorFinalLeg(f,1,r,6,2,0.5);
verifyEqual(tc,events.Received_s,6.5);
verifyEqual(tc,events.PredictedMin_m,0,AbsTol=1e-10);
verifyEqual(tc,events.PredictedClosest_s,10.5,AbsTol=1e-10);
verifyEqual(tc,events.Lead_s,4,AbsTol=1e-10);
verifyEqual(tc,events.Reason,"clearance");
end

function testFutureReportsCannotChangeEarlierAlerts(tc)
f = tc.TestData.flight;
r = reports([10;8;9],[100 0 0;10 2.3 0;10 2.3 0]);
events = monitorFinalLeg(f,1,r,7,2,0.5);
verifyEqual(tc,events.Received_s,[8;9;10]);
verifyEqual(tc,events.Reason,["tracking margin";"tracking margin";"clear"]);
r.Position_m(1,:) = [10 0 0];
changed = monitorFinalLeg(f,1,r,7,2,0.5);
verifyEqual(tc,events(1:2,:),changed(1:2,:));
verifyTrue(tc,changed.Alert(3));
end

function testNoWarningTimeAndNoReports(tc)
f = tc.TestData.flight;
r = reports([10.5;15],[10 0 0;20 0 0]);
events = monitorFinalLeg(f,1,r,7,2,0.5);
verifyEqual(tc,height(events),1);
verifyTrue(tc,events.Alert);
verifyEqual(tc,events.Lead_s,0,AbsTol=1e-10);
verifyLessThan(tc,events.BrakeSlack_s,0);
verifyEmpty(tc,monitorFinalLeg(f,1,r,11,2,0.5));
end

function testMonitorDoesNotChangeBaseline(tc)
original = tc.TestData.flight;
r = reports([8;9],[10 0 0;10 0 0]);
before = movingSeparation(original,struct("StartTime",8,"EndTime",14, ...
    "Position",[10 0 0],"Velocity",[0 0 0]));
events = monitorFinalLeg(original,1,r,7,2,0.5);
verifyEqual(tc,events.PredictedClosest_s,repmat(before.Time,2,1),AbsTol=1e-10);
verifyEqual(tc,original,tc.TestData.flight);
end

function r = reports(received,position)
r = table(received-1,received,position,zeros(size(position)), ...
    VariableNames=["Sample_s","Received_s","Position_m","Velocity_mps"]);
end
