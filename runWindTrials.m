function [results,worst] = runWindTrials(routes,trials,threshold,acceleration,turnRate,validator)
%RUNWINDTRIALS Hold each robust schedule, launch error and speed cap fixed.
% Pass the planner's validator to flag sampled departures from free space.
arguments
    routes (1,3) cell
    trials table
    threshold (1,1) double {mustBePositive,mustBeFinite}
    acceleration (1,1) double {mustBePositive,mustBeFinite} = 2
    turnRate (1,1) double {mustBePositive,mustBeFinite} = 60
    validator = []
end
if isempty(trials) || ~ismember("RobustDeparture_s",trials.Properties.VariableNames)
    error("UAV:Wind:MissingSchedule","Provide nonempty trials with a robust schedule.")
end
n = height(trials);
results = trials(:,["Trial","RobustDeparture_s","Speed_mps","RobustMin_m"]);
results.RobustViolation = results.RobustMin_m < threshold;
results.Seed = 10000+results.Trial;
wind = zeros(n,3);
minima = zeros(n,3);
pair = zeros(n,2);
closest = zeros(n,1);
rmsError = zeros(n,1);
peak = zeros(n,1);
labels = ["Wind","Tracking","Combined"];
if ~isempty(validator)
    for label = ["Reference",labels]
        results.(label+"Invalid") = false(n,3);
    end
    results.CombinedUnknown = false(n,3);
    results.CombinedOccupied = false(n,3);
    results.FirstInvalidTime_s = nan(n,3);
    results.FirstInvalidLeg = nan(n,3);
end
worstDistance = Inf;
for i = 1:n
    f = evaluateConstrainedSchedule(routes,results.RobustDeparture_s(i,:), ...
        results.Speed_mps(i,:),acceleration,turnRate);
    if abs(f.Minimum-results.RobustMin_m(i)) > 1e-8
        error("UAV:Wind:Baseline","Trial %d does not match the supplied routes and motion limits.",results.Trial(i))
    end
    durations = [];
    if ismember("ReferenceDurations_s",trials.Properties.VariableNames)
        durations = trials.ReferenceDurations_s(i,:);
    end
    w = evaluateWindTrial(f,results.Seed(i),ReferenceDurations=durations);
    wind(i,:) = w.Wind_mps;
    minima(i,:) = [w.Wind.Minimum w.Tracking.Minimum w.Combined.Minimum];
    pair(i,:) = w.Combined.Pair;
    closest(i) = w.Combined.ClosestTime;
    active = w.Time >= f.Delays;
    rmsError(i) = sqrt(mean(w.Error_m(active).^2));
    peak(i) = max(w.Error_m,[],"all");
    if ~isempty(validator)
        % Sample both paths at identical times. These flags are separate
        % from the continuous inter-UAV separation tests.
        for k = 1:3
            results.ReferenceInvalid(i,k) = any(invalidSamples(validator,w.Reference{k}));
            for label = labels
                bad = invalidSamples(validator,w.(label).Positions{k});
                results.(label+"Invalid")(i,k) = any(bad);
                if label == "Combined" && any(bad)
                    % Unknown space is invalid for planning but distinct
                    % from a cell the map classifies as occupied.
                    status = checkOccupancy(validator.Map,w.Combined.Positions{k}(bad,:));
                    results.CombinedUnknown(i,k) = any(status == -1);
                    results.CombinedOccupied(i,k) = any(status == 1);
                    t = w.Time(find(bad,1));
                    results.FirstInvalidTime_s(i,k) = t;
                    starts = f.Profiles(k).WaypointDeparture(1:end-1);
                    results.FirstInvalidLeg(i,k) = sum(starts <= t);
                end
            end
        end
    end
    if w.Combined.Minimum < worstDistance
        worstDistance = w.Combined.Minimum;
        worst = w;
        worst.Trial = results.Trial(i);
    end
end
results.WindEast_mps = wind(:,1);
results.WindNorth_mps = wind(:,2);
for k = 1:3
    results.(labels(k)+"Min_m") = minima(:,k);
    results.(labels(k)+"Violation") = minima(:,k) < threshold;
end
results.CombinedPair = pair;
results.ClosestTime_s = closest;
results.RmsError_m = rmsError;
results.PeakError_m = peak;
end

function flag = invalidSamples(validator,positions)
states = [positions repmat([1 0 0 0],size(positions,1),1)];
flag = ~isStateValid(validator,states);
end
