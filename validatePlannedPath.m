function metrics = validatePlannedPath(pathObj, stateValidator, startState, goalState, options)
%VALIDATEPLANNEDPATH Verify that a geometric path is usable before flight.
%   METRICS = VALIDATEPLANNEDPATH(PATHOBJ, STATEVALIDATOR, STARTSTATE,
%   GOALSTATE) checks path existence, finite state values, endpoint
%   agreement, state validity, and collision-free motion between every pair
%   of consecutive states. Positions are interpreted from state columns 1:3.

arguments
    pathObj (1,1) navPath
    stateValidator (1,1)
    startState (1,:) double {mustBeFinite}
    goalState (1,:) double {mustBeFinite}
    options.StartTolerance (1,1) double {mustBeNonnegative} = 1e-6
    options.GoalTolerance (1,1) double {mustBeNonnegative} = 1e-6
end

states = pathObj.States;

if isempty(states)
    error("UAV:PathValidation:NoPath", ...
        "The planner did not return a path.");
end

if size(states,2) < 3
    error("UAV:PathValidation:InvalidStateDimension", ...
        "Path states must contain at least three position columns.");
end

if any(~isfinite(states),"all")
    error("UAV:PathValidation:NonfiniteState", ...
        "The planned path contains non-finite state values.");
end

startError = norm(states(1,1:3) - startState(1:3));
goalError = norm(states(end,1:3) - goalState(1:3));

if startError > options.StartTolerance
    error("UAV:PathValidation:StartMismatch", ...
        "Path start is %.3f m from the requested start (limit %.3f m).", ...
        startError, options.StartTolerance);
end

if goalError > options.GoalTolerance
    error("UAV:PathValidation:GoalMismatch", ...
        "Path end is %.3f m from the requested goal (limit %.3f m).", ...
        goalError, options.GoalTolerance);
end

validStates = isStateValid(stateValidator, states);
if ~all(validStates)
    firstInvalid = find(~validStates,1);
    error("UAV:PathValidation:InvalidState", ...
        "Planned path state %d is occupied or outside the valid map.", ...
        firstInvalid);
end

if size(states,1) > 1
    numSegments = size(states,1) - 1;
    validMotions = false(numSegments,1);
    for segmentIndex = 1:numSegments
        validMotions(segmentIndex) = isMotionValid( ...
            stateValidator, states(segmentIndex,:), states(segmentIndex + 1,:));
    end
    if ~all(validMotions)
        firstInvalid = find(~validMotions,1);
        error("UAV:PathValidation:InvalidMotion", ...
            "Path segment %d to %d is not collision-free.", ...
            firstInvalid, firstInvalid + 1);
    end
else
    validMotions = true(0,1);
end

segmentLengths = vecnorm(diff(states(:,1:3)),2,2);

metrics = struct( ...
    "NumStates", size(states,1), ...
    "NumSegments", numel(segmentLengths), ...
    "PathLength", sum(segmentLengths), ...
    "StartError", startError, ...
    "GoalError", goalError, ...
    "AllStatesValid", all(validStates), ...
    "AllMotionsValid", all(validMotions));
end
