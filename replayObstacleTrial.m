function [summary,logs] = replayObstacleTrial(trials,options)
%REPLAYOBSTACLETRIAL Recompute selected Budapest encounters without graphics.
% [t,log] = replayObstacleTrial(43,SeedBase=30000)
% [t,logs] = replayObstacleTrial([5 43])  % primary late and exhausted cases
% [t,log] = replayObstacleTrial(43,SeedBase=30000,Respond=true)
% [t,log] = replayObstacleTrial(1,Recover=true,Outage=[0 5])
arguments
    trials (1,:) double {mustBeNonempty,mustBePositive,mustBeInteger,mustBeFinite}
    options.SeedBase (1,1) double {mustBeNonnegative,mustBeInteger,mustBeFinite} = 20000
    options.Monitor (1,1) logical = true
    options.Respond (1,1) logical = false
    options.Recover (1,1) logical = false
    options.Outage (1,2) double {mustBeNonnegative} = [0 0]
    options.MaxAge (1,1) double {mustBePositive,mustBeFinite} = 1.5
    options.MaxWait (1,1) double {mustBeNonnegative,mustBeInteger,mustBeFinite} = 4
    options.Sites (:,3) double {mustBeFinite} = zeros(0,3)
end
if (options.Respond || options.Recover) && ~options.Monitor
    error("UAV:Replay:Monitor","Enable the monitor to test in-flight responses.")
end
if any(options.Outage) && ~options.Recover
    error("UAV:Replay:Outage","Enable recovery to model an outage after commitment.")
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
if options.Respond || options.Recover
    sv = validatorOccupancyMap3D(space,Map=tracking.Map,ValidationDistance=0.5);
    results = cell(height(summary),1);
end
if options.Recover
    recovery = cell(height(summary),1);
    if isempty(options.Sites)
        options.Sites = routes{1}(end-1:-1:end-2,:);
    end
end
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
    if options.Respond || options.Recover
        logs(i).ReferenceDurations_s = cases.ReferenceDurations_s(i,:);
    end
    if options.Respond
        [results{i},logs(i).Response] = scoreResponse(logs(i),summary(i,:), ...
            cases.ReferenceDurations_s(i,:),sv,tracking.Fleet.Threshold,tracking.Margin);
    end
    if options.Recover
        [recovery{i},logs(i).Recovery] = scoreRecovery(logs(i),summary(i,:), ...
            sv,tracking.Fleet.Threshold,tracking.Margin,options);
    end
end
if options.Respond
    summary = [summary vertcat(results{:})];
end
if options.Recover
    summary = [summary vertcat(recovery{:})];
end
assert(~any(~summary.UpdatedResolved & summary.UpdatedPassed), ...
    "UAV:Replay:Unresolved","A diagnostic fallback cannot count as a successful flight.")
end

function [row,response] = scoreResponse(log,baseline,durations,sv,threshold,margin)
% An unresolved dispatch has no approved flight to revise. Retain the
% diagnostic distance for comparison without treating it as a recovery.
events = log.Monitor;
if ~baseline.UpdatedResolved
    events = events([],:);
end
response = respondToAlert(log.Flight,1,log.Reports,events,sv,threshold,margin);
if ~baseline.UpdatedResolved
    response.Action = "unresolved";
    response.Reason = baseline.UpdatedAction;
    response.Resolved = false;
end
minimum = baseline.UpdatedMin_m;
peer = baseline.UpdatedFleetMin_m;
invalid = baseline.UpdatedMapInvalid;
closest = baseline.Closest_s;
if response.Resolved && response.Action~="unchanged"
    [minimum,closest,peer,invalid] = scoreFlight(response.Flight,baseline.Seed,durations,log.Truth,sv);
end
passed = response.Resolved && minimum>=threshold && peer>=threshold && ~invalid;
row = table(response.Action,response.Reason,response.Planning_s,response.Budget_s, ...
    response.Command_s,response.Stop_s,response.PredictedMin_m,minimum,closest,peer, ...
    invalid,max(response.Flight.ArrivalTimes),response.Resolved,passed, ...
    VariableNames=["ResponseAction","ResponseReason","Planning_s","Budget_s", ...
    "Command_s","Stop_s","PredictedMin_m","ResponseMin_m","ResponseClosest_s", ...
    "ResponseFleetMin_m","ResponseMapInvalid","ResponseFinish_s","ResponseResolved","ResponsePassed"]);
end

function [row,plan] = scoreRecovery(log,baseline,sv,threshold,margin,options)
if baseline.UpdatedResolved
    plan = recoverFinalLeg(log.Flight,1,log.Reports,baseline.LastDecision_s,sv,threshold,margin, ...
        Outage=options.Outage,MaxAge=options.MaxAge,MaxWait=options.MaxWait,Sites=options.Sites);
else
    % A failed dispatch has no approved flight on which to start recovery.
    plan = struct("Outcome","unresolved","Trigger","dispatch","Reason",baseline.UpdatedAction, ...
        "Flight",log.Flight,"Wait_s",0,"Dropped",0,"History",table(),"Reports",log.Reports,"Response",[]);
end
minimum = NaN;
peer = NaN;
invalid = NaN;
finish = NaN;
if plan.Outcome~="unresolved"
    [minimum,~,peer,invalid] = scoreFlight(plan.Flight,baseline.Seed, ...
        log.ReferenceDurations_s,log.Truth,sv);
    finish = max(plan.Flight.ArrivalTimes);
    if minimum<threshold || peer<threshold || invalid
        plan.Outcome = "unresolved";
        plan.Reason = "replay violation";
        plan.History.State(end) = "unresolved";
    end
end
row = table(plan.Trigger,plan.Outcome,plan.Reason,plan.Dropped,plan.Wait_s, ...
    minimum,peer,double(invalid),finish,plan.Outcome=="delivered", ...
    VariableNames=["RecoveryTrigger","RecoveryOutcome","RecoveryReason","DroppedReports", ...
    "RecoveryWait_s","RecoveryMin_m","RecoveryFleetMin_m","RecoveryMapInvalid", ...
    "RecoveryFinish_s","RecoveryPassed"]);
end

function [minimum,closest,peer,invalid] = scoreFlight(flight,seed,durations,truth,sv)
[actual,errors] = evaluateWindTrial(flight,seed,ReferenceDurations=durations);
encounter = movingSeparation(flight,truth,errors);
minimum = encounter.Minimum;
closest = encounter.Time;
peer = actual.Combined.Minimum;
xyz = vertcat(actual.Combined.Positions{:});
invalid = ~all(isStateValid(sv,[xyz repmat([1 0 0 0],size(xyz,1),1)]));
end
