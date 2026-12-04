function tests = testValidatePlannedPath
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
projectRoot = fileparts(fileparts(mfilename("fullpath")));
addpath(projectRoot);
testCase.TestData.ProjectRoot = projectRoot;
end

function teardownOnce(testCase)
rmpath(testCase.TestData.ProjectRoot);
end

function testValidPathReportsMetrics(testCase)
[ss, validator] = createValidator(false);
states = [ ...
    -2 0 0 1 0 0 0
     0 0 0 1 0 0 0
     2 0 0 1 0 0 0];
pathObj = navPath(ss,states);

metrics = validatePlannedPath(pathObj,validator,states(1,:),states(end,:));

verifyEqual(testCase,metrics.NumStates,3);
verifyEqual(testCase,metrics.NumSegments,2);
verifyEqual(testCase,metrics.PathLength,4,"AbsTol",1e-12);
verifyTrue(testCase,metrics.AllStatesValid);
verifyTrue(testCase,metrics.AllMotionsValid);
end

function testEmptyPathFailsClearly(testCase)
[ss, validator] = createValidator(false);
pathObj = navPath(ss);
state = [0 0 0 1 0 0 0];

verifyError(testCase, ...
    @() validatePlannedPath(pathObj,validator,state,state), ...
    "UAV:PathValidation:NoPath");
end

function testBlockedSegmentIsRejected(testCase)
[ss, validator] = createValidator(true);
states = [ ...
    -2 0 0 1 0 0 0
     2 0 0 1 0 0 0];
pathObj = navPath(ss,states);

verifyError(testCase, ...
    @() validatePlannedPath(pathObj,validator,states(1,:),states(2,:)), ...
    "UAV:PathValidation:InvalidMotion");
end

function testGoalToleranceIsEnforced(testCase)
[ss, validator] = createValidator(false);
states = [ ...
    -2 0 0 1 0 0 0
     1 0 0 1 0 0 0];
requestedGoal = [2 0 0 1 0 0 0];
pathObj = navPath(ss,states);

verifyError(testCase, ...
    @() validatePlannedPath(pathObj,validator,states(1,:),requestedGoal, ...
        GoalTolerance=0.5), ...
    "UAV:PathValidation:GoalMismatch");
end

function [ss, validator] = createValidator(addObstacle)
ss = stateSpaceSE3([ ...
    -10 10
    -10 10
    -10 10
    inf inf
    inf inf
    inf inf
    inf inf]);

map3D = occupancyMap3D(1);
freePoints = [(-3:0.25:3)' zeros(25,2)];
setOccupancy(map3D,freePoints,0);

if addObstacle
    setOccupancy(map3D,[0 0 0],1);
end

validator = validatorOccupancyMap3D( ...
    ss, Map=map3D, ValidationDistance=0.25);
end
