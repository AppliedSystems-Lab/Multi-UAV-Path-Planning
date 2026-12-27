function result = dynamicObstacleExperiment(tracking,space,validationDistance)
%DYNAMICOBSTACLEEXPERIMENT Reveal one moving track during a Budapest flight.
% Construct the crossing once from the nominal plan, before any trial.
routes = tracking.Routes;
nominal = tracking.Fleet.After;
minimum = tracking.Fleet.Threshold;
validator = validatorOccupancyMap3D(space,Map=tracking.Map,ValidationDistance=validationDistance);
leg = routes{1}(end-1:end,:);
side = cross([0 0 1],diff(leg));
if norm(side)==0
    error("UAV:Obstacle:VerticalLeg","The crossing needs a horizontal travel direction.")
end
velocity = 2*side/norm(side);
crossing = mean([nominal.Profiles(1).WaypointDeparture(end-1) nominal.ArrivalTimes(1)]);
obstacle = struct("StartTime",crossing-15,"EndTime",crossing+15, ...
    "Position",mean(leg)-15*velocity,"Velocity",velocity);
states = [obstacle.Position; obstacle.Position+30*velocity];
states = [states repmat([1 0 0 0],2,1)];
validatePlannedPath(navPath(space,states),validator,states(1,:),states(2,:));

result.Obstacle = obstacle;
result.Threshold = minimum;
result.Nominal = nominal;
result.Decision = replanMovingObstacle(routes,nominal,validator,obstacle,minimum,tracking.Margin);
cases = tracking.Trials;
n = height(cases);
trials = cases(:,["Trial","Seed","RevisedFinish_s","RevisedMin_m"]);
trials.Action = strings(n,1);
trials.Planning_s = zeros(n,1);
trials.Available_s = nan(n,1);
trials.Before_m = nan(n,1);
trials.After_m = nan(n,1);
trials.FleetMin_m = nan(n,1);
trials.Finish_s = nan(n,1);
trials.MapInvalid = false(n,1);
trials.Resolved = false(n,1);
for i = 1:n
    flight = evaluateConstrainedSchedule(routes,cases.RevisedDeparture_s(i,:), ...
        cases.Speed_mps(i,:),nominal.Acceleration,nominal.TurnRate);
    % Detection is the only trigger. The decision uses the reported
    % obstacle state and current schedule, before generating tracking noise.
    clockStart = tic;
    plan = replanMovingObstacle(routes,flight,validator,obstacle,minimum,tracking.Margin);
    trials.Planning_s(i) = toc(clockStart);
    trials.Action(i) = plan.Action;
    trials.Available_s(i) = plan.Deadline-obstacle.StartTime;
    seed = cases.Seed(i);
    durations = cases.ReferenceDurations_s(i,:);
    [original,errors] = evaluateWindTrial(flight,seed,ReferenceDurations=durations);
    if abs(original.Combined.Minimum-cases.RevisedMin_m(i)) > 1e-8
        error("UAV:Obstacle:Baseline","Tracking baseline changed at trial %d.",cases.Trial(i))
    end
    before = movingSeparation(flight,obstacle,errors);
    trials.Before_m(i) = before.Minimum;
    if isempty(plan.After) || trials.Planning_s(i) >= trials.Available_s(i)
        % No timely solution. Never count an unavailable plan as a success.
        continue
    end
    [actual,errors] = evaluateWindTrial(plan.After,seed,ReferenceDurations=durations);
    after = movingSeparation(plan.After,obstacle,errors);
    trials.After_m(i) = after.Minimum;
    trials.FleetMin_m(i) = actual.Combined.Minimum;
    trials.Finish_s(i) = max(plan.After.ArrivalTimes);
    xyz = vertcat(actual.Combined.Positions{:});
    trials.MapInvalid(i) = ~all(isStateValid(validator,[xyz repmat([1 0 0 0],size(xyz,1),1)]));
    trials.Resolved(i) = true;
end
trials.Passed = trials.Resolved & trials.After_m>=minimum & ...
    trials.FleetMin_m>=minimum & ~trials.MapInvalid;
result.Trials = trials;
end
