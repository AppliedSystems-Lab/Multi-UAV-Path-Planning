function [summary,logs] = replayObstacleTrial(trials,options)
%REPLAYOBSTACLETRIAL Recompute selected Budapest encounters without graphics.
% [t,log] = replayObstacleTrial(43,SeedBase=30000)
% [t,logs] = replayObstacleTrial([5 43])  % primary late and exhausted cases
arguments
    trials (1,:) double {mustBeNonempty,mustBePositive,mustBeInteger,mustBeFinite}
    options.SeedBase (1,1) double {mustBeNonnegative,mustBeInteger,mustBeFinite} = 20000
    options.Monitor (1,1) logical = true
end
% Freeze the validated routes and flight inputs, never the scored outcomes.
root = fullfile(fileparts(mfilename("fullpath")),"Results");
inputs = readtable(fullfile(root,"Budapest_Tracking_Trials.csv"));
[found,rows] = ismember(trials,inputs.Trial);
if ~all(found)
    error("UAV:Replay:Trial","No saved flight inputs for trial %d.",trials(find(~found,1)))
end
inputs = inputs(rows,:);
cases = inputs(:,["Trial","Seed","RevisedFinish_s","RevisedMin_m"]);
for name = ["Speed_mps","ReferenceDurations_s","RevisedDeparture_s"]
    cases.(name) = inputs{:,name+"_"+(1:3)};
end
points = readmatrix(fullfile(root,"Budapest_Tracking_Routes.csv"));
routes = arrayfun(@(k) points(points(:,1)==k,2:4),1:3,UniformOutput=false);
[map,h] = budapestSurvey();
extra = budapestSurvey(CrossPasses=true);
bounds = [-180 180; -180 180; h+10 h+80];
space = stateSpaceSE3([bounds; inf(4,2)]);
tracking.Map = combineSurveyMaps(map,extra,bounds);
tracking.Margin = 4;
tracking.Fleet.Threshold = 10;
tracking.Fleet.After = evaluateConstrainedSchedule(routes,[6 0 3],8,2,60);
tracking.Routes = routes;
tracking.Trials = cases;
dynamic = dynamicObstacleExperiment(tracking,space,0.5);
[study,logs] = uncertainObstacleExperiment(tracking,dynamic,space,0.5,SeedBase=options.SeedBase);
summary = study.Trials;
summary.Departure_s = nan(height(summary),1);
summary.NextChange_s = nan(height(summary),1);
summary.Closest_s = nan(height(summary),1);
summary.FirstAlert_s = nan(height(summary),1);
summary.PredictedLead_s = nan(height(summary),1);
for i = 1:numel(logs)
    reports = logs(i).Reports;
    decisions = logs(i).Decisions;
    decisions.Sample_s = reports.Sample_s(decisions.LastIndex);
    decisions.Received_s = reports.Received_s(decisions.LastIndex);
    assert(issorted(reports.Received_s) && all(decisions.Received_s<=decisions.Decision_s) ...
        && height(decisions)==summary.Decisions(i),"UAV:Replay:History","Invalid report history.")
    logs(i).Decisions = decisions;
    % A detour adds a waypoint. Always use departure from the original stop.
    stop = size(routes{1},1)-1;
    summary.Departure_s(i) = logs(i).Flight.Profiles(1).WaypointDeparture(stop);
    changes = [logs(i).Truth(2:end).StartTime];
    next = find(changes>summary.LastDecision_s(i),1);
    if ~isempty(next)
        summary.NextChange_s(i) = changes(next);
    end
    summary.Closest_s(i) = logs(i).Closest.Time;
    % The monitor has no access to the realized track or scoring errors.
    % For unresolved cases it observes the diagnostic fallback only.
    if options.Monitor
        events = monitorFinalLeg(logs(i).Flight,1,reports,summary.LastDecision_s(i), ...
            tracking.Fleet.Threshold,tracking.Margin);
        logs(i).Monitor = events;
        first = find(events.Alert,1);
        if ~isempty(first)
            summary.FirstAlert_s(i) = events.Received_s(first);
            summary.PredictedLead_s(i) = events.Lead_s(first);
        end
    end
end
assert(~any(~summary.UpdatedResolved & summary.UpdatedPassed), ...
    "UAV:Replay:Unresolved","A diagnostic fallback cannot count as a successful flight.")
end
