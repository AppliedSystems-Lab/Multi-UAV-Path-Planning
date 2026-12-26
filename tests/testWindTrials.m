function tests = testWindTrials
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
routes = {[-6 0 0; 0 0 0; 0 6 0],[0 -5 1; 0 5 1],[8 2 3; 9 2 3]};
tc.TestData.routes = routes;
tc.TestData.flight = evaluateConstrainedSchedule(routes,[0 1.25 0],[7 8 9],2,60);
end

function testZeroDisturbance(tc)
f = tc.TestData.flight;
w = evaluateWindTrial(f,4,MaxWind=0,GustStd=0,BiasStd=0);
verifyEqual(tc,w.Error_m,zeros(size(w.Error_m)));
verifyEqual(tc,w.Reference,w.Combined.Positions);
verifyEqual(tc,w.Combined.Minimum,f.Minimum,"AbsTol",1e-10);
verifyEqual(tc,w.Combined.ClosestTime,f.ClosestTime,"AbsTol",1e-9);
end

function testReproducibleAndIndependent(tc)
f = tc.TestData.flight;
before = rng;
w = evaluateWindTrial(f,202);
verifyEqual(tc,rng,before);
verifyEqual(tc,w,evaluateWindTrial(f,202));
noWind = evaluateWindTrial(f,202,MaxWind=0,GustStd=0);
noBias = evaluateWindTrial(f,202,BiasStd=0);
verifyEqual(tc,w.Tracking,noWind.Combined);
verifyEqual(tc,w.Wind,noBias.Combined);
verifyNotEqual(tc,w.Wind.Minimum,w.Tracking.Minimum);
for k = 1:3
    expected = w.Wind.Positions{k}+w.Tracking.Positions{k}-w.Reference{k};
    verifyEqual(tc,w.Combined.Positions{k},expected,"AbsTol",1e-12);
end
end

function testSteadyWindAndEndpointHolds(tc)
f = tc.TestData.flight;
w = evaluateWindTrial(f,9,GustStd=0,BiasStd=0);
verifyEqual(tc,w.Error_m(w.Time<=1.25,2),zeros(nnz(w.Time<=1.25),1));
% The first 0.1 s use acceleration 0.6 times the steady wind.
pos = w.Wind.Positions{1}-w.Reference{1};
verifyEqual(tc,pos(11,:),0.003*w.Wind_mps,"AbsTol",1e-12);
verifyEqual(tc,pos(:,3),zeros(size(w.Time)));
verifyGreaterThan(tc,min(w.Error_m(w.Time>f.ArrivalTimes(3),3)),0);
end

function testContinuousSeparationIndependentOfPlotGrid(tc)
f = tc.TestData.flight;
w = evaluateWindTrial(f,5,SampleStep=0.37);
dense = evaluateWindTrial(f,5,SampleStep=0.001);
verifyEqual(tc,w.Combined.Minimum,dense.Combined.Minimum);
verifyEqual(tc,w.Combined.ClosestTime,dense.Combined.ClosestTime);
pair = w.Combined.Pair;
p = dense.Combined.Positions;
sampled = min(vecnorm(p{pair(1)}-p{pair(2)},2,2));
verifyEqual(tc,w.Combined.Minimum,sampled,"AbsTol",1e-5);
end

function testReplayAndMapClassification(tc)
f = tc.TestData.flight;
trials = table(55,f.Delays,[7 8 9],f.Minimum, ...
    VariableNames=["Trial","RobustDeparture_s","Speed_mps","RobustMin_m"]);
space = stateSpaceSE3();
space.StateBounds(1:3,:) = repmat([-20 20],3,1);
map = occupancyMap3D(1);
setOccupancy(map,tc.TestData.routes{1}(1,:),1);
validator = validatorOccupancyMap3D(space,Map=map);
[r,w] = runWindTrials(tc.TestData.routes,trials,10,2,60,validator);
verifyEqual(tc,w.Trial,55);
verifyEqual(tc,r.Seed,10055);
verifyEqual(tc,r.CombinedMin_m,w.Combined.Minimum);
verifyTrue(tc,r.CombinedViolation);
verifyTrue(tc,r.CombinedOccupied(1));
verifyTrue(tc,r.CombinedUnknown(2));
verifyEqual(tc,r.FirstInvalidTime_s(1),0);
trials.RobustMin_m = f.Minimum+1;
verifyError(tc,@() runWindTrials(tc.TestData.routes,trials,10),"UAV:Wind:Baseline");
verifyError(tc,@() runWindTrials(tc.TestData.routes,table(),10),"UAV:Wind:MissingSchedule");
end
