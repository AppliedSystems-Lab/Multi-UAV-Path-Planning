function tests = testReplanningSummary
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
trial = (1:5)';
a = table(trial,10000+trial,20000+trial,VariableNames=["Trial","Seed","ObstacleSeed"]);
a.Set = repmat("Primary",5,1);
a.Policy = repmat("Monitor",5,1);
a.Outcome = ["delivered";"delivered";"delivered";"violation";"unresolved"];
a.Finish_s = [20;40;60;70;NaN];
a.PairedDelta_s = [0;0;0;NaN;NaN];
a.Below10 = [0;0;0;1;NaN];
a.MapInvalid = [0;0;0;0;NaN];
a.LateReport = [false;false;false;false;true];
a.ShortWarning = false(5,1);
a.DeadlineMiss = false(5,1);
a.Planning_s = nan(5,1);
a.Budget_s = nan(5,1);
a.Reaction_s = nan(5,1);
a.SlowestStage = strings(5,1);
a.DenseFleet_m = 20*ones(5,1);
a.DenseObstacle_m = [13;14;16;9;NaN];
a.FleetMin_m = a.DenseFleet_m;
a.ObstacleMin_m = a.DenseObstacle_m;
b = a;
b.Policy(:) = "Recovery";
b.Outcome(3:4) = ["aborted";"delivered"];
b.Below10(4) = 0;
b.DenseObstacle_m(4) = 12;
b.ObstacleMin_m(4) = 12.0001;
b.Finish_s = [22;44;42;75;NaN];
b.PairedDelta_s = [2;4;NaN;NaN;NaN];
b.Reaction_s(1:4) = 0.5;
b.Planning_s(1:4) = [0.01;0.05;0.03;0.04];
b.Budget_s(1:4) = [0.5;0.3;0.5;0.5];
b.SlowestStage(2) = "stop";
tc.TestData.rows = [a;flipud(b)];
end

function testPairBySeedAndExcludeAborts(tc)
s = summarizeReplanning(tc.TestData.rows);
verifyEqual(tc,s.Common,[3;2]);
verifyEqual(tc,s.MedianDelta_s,[0;3]);
verifyEqual(tc,s.Gained,[0;1]);
verifyEqual(tc,s.Lost,[0;1]);
verifyEqual(tc,s.Aborted,[0;1]);
verifyEqual(tc,s.Unresolved,[1;1]);
verifyEqual(tc,s.Below10,[1;0]);
verifyEqual(tc,s.SlowestTrial(2),2);
verifyEqual(tc,s.MaxPlanning_ms(2),50);
verifyEqual(tc,s.Deadline_ms(2),300);
verifyTrue(tc,isnan(s.MaxPlanning_ms(1)));
end

function testRejectMissingOrMismatchedFlight(tc)
t = tc.TestData.rows;
verifyError(tc,@() summarizeReplanning(t(1:end-1,:)),"UAV:Benchmark:Pairing");
t.ObstacleSeed(end) = 30001;
verifyError(tc,@() summarizeReplanning(t),"UAV:Benchmark:Pairing");
end

function testRejectDuplicateBaseline(tc)
t = tc.TestData.rows;
verifyError(tc,@() summarizeReplanning([t;t(1,:)]),"UAV:Benchmark:Baseline");
end
