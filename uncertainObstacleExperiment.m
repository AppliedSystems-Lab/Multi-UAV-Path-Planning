function [result,logs] = uncertainObstacleExperiment(tracking,dynamic,space,validationDistance,options)
%UNCERTAINOBSTACLEEXPERIMENT Compare a single report with repeated updates.
% Both strategies receive the same delayed sensor log. Neither sees truth.
arguments
    tracking (1,1) struct
    dynamic (1,1) struct
    space (1,1) stateSpaceSE3
    validationDistance (1,1) double {mustBePositive,mustBeFinite}
    options.SeedBase (1,1) double {mustBeNonnegative,mustBeInteger,mustBeFinite} = 20000
end
sv = validatorOccupancyMap3D(space,Map=tracking.Map,ValidationDistance=validationDistance);
cases = tracking.Trials;
routes = tracking.Routes;
nominal = tracking.Fleet.After;
threshold = tracking.Fleet.Threshold;
margin = tracking.Margin;
if ~isequal(cases.Trial,dynamic.Trials.Trial) || ~isequal(cases.Seed,dynamic.Trials.Seed)
    error("UAV:Obstacle:Mismatch","The baseline must use the same flight and wind trials.")
end
t = cases(:,["Trial","Seed","RevisedFinish_s"]);
t.ObstacleSeed = options.SeedBase+t.Trial;
t.IdealMin_m = dynamic.Trials.After_m;
t.IdealPassed = dynamic.Trials.Passed;
n = height(t);
logs = struct([]);
t.DetectionDelay_s = zeros(n,1);
t.FirstReport_s = zeros(n,1);
t.DecisionDeadline_s = zeros(n,1);
t.Decisions = zeros(n,1);
t.LastDecision_s = zeros(n,1);
t.LastSample_s = nan(n,1);
t.Wait_s = zeros(n,1);
t.NoActionMin_m = zeros(n,1);
% Keep the single-report planner fixed while introducing one factor at
% a time. Only the last comparison changes the decision policy.
policies = ["Turns","Delayed","Single","Updated"];
for label = policies
    t.(label+"Action") = strings(n,1);
    t.(label+"Resolved") = false(n,1);
    t.(label+"Min_m") = zeros(n,1);
    t.(label+"FleetMin_m") = zeros(n,1);
    t.(label+"MapInvalid") = false(n,1);
    t.(label+"Finish_s") = zeros(n,1);
end
result.Example = [];
for i = 1:n
    f = evaluateConstrainedSchedule(routes,cases.RevisedDeparture_s(i,:), ...
        cases.Speed_mps(i,:),nominal.Acceleration,nominal.TurnRate);
    [truth,reports,cleanFirst] = simulateObstacleReports(dynamic.Obstacle,t.ObstacleSeed(i),sv);
    t.DetectionDelay_s(i) = reports.Sample_s(1)-dynamic.Obstacle.StartTime;
    t.FirstReport_s(i) = reports.Received_s(1);
    t.DecisionDeadline_s(i) = f.Profiles(1).WaypointDeparture(end-1)-1;
    first = struct("StartTime",reports.Received_s(1),"EndTime",Inf, ...
        "Position",reports.Position_m(1,:),"Velocity",reports.Velocity_mps(1,:));
    prompt = dynamic.Obstacle;
    prompt.EndTime = Inf;
    for label = policies(1:3)
        initial = first;
        if label=="Turns"
            initial = prompt;
        elseif label=="Delayed"
            initial = cleanFirst;
        end
        decision = replanMovingObstacle(routes,f,sv,initial,threshold,margin);
        t.(label+"Action")(i) = decision.Action;
        t.(label+"Resolved")(i) = ~isempty(decision.After);
        if isempty(decision.After)
            decision.After = f;
        end
        candidates.(label) = decision.After;
    end
    updated = guardFinalLeg(routes,f,1,reports,threshold,margin,sv);
    candidates.Updated = updated.Flight;
    t.UpdatedAction(i) = updated.Action;
    t.UpdatedResolved(i) = updated.Resolved;
    t.Wait_s(i) = updated.Wait;
    t.Decisions(i) = updated.Updates;
    t.LastDecision_s(i) = updated.DecisionTime;
    t.LastSample_s(i) = updated.LastSample;
    if i==1 || (updated.Action=="hold-detour" && result.Example.Action~="hold-detour")
        result.Example = struct("Trial",cases.Trial(i),"Truth",truth, ...
            "Reports",reports(reports.Received_s<=updated.DecisionTime,:), ...
            "Action",updated.Action,"Flight",updated.Flight);
    end
    % Score from physical entry, including the blind interval. Unresolved
    % cases keep a diagnostic fallback distance and always fail the trial.
    durations = cases.ReferenceDurations_s(i,:);
    [~,errors] = evaluateWindTrial(f,t.Seed(i),ReferenceDurations=durations);
    unmodified = movingSeparation(f,truth,errors);
    t.NoActionMin_m(i) = unmodified.Minimum;
    for label = policies
        candidate = candidates.(label);
        [actual,errors] = evaluateWindTrial(candidate,t.Seed(i),ReferenceDurations=durations);
        encounter = movingSeparation(candidate,truth,errors);
        if nargout>1 && label=="Updated"
            logs(i).Trial = cases.Trial(i);
            logs(i).Reports = reports;
            logs(i).Decisions = updated.History;
            logs(i).Truth = truth;
            logs(i).Flight = candidate;
            logs(i).Closest = encounter;
        end
        xyz = vertcat(actual.Combined.Positions{:});
        states = [xyz repmat([1 0 0 0],size(xyz,1),1)];
        t.(label+"MapInvalid")(i) = ~all(isStateValid(sv,states));
        t.(label+"Min_m")(i) = encounter.Minimum;
        t.(label+"FleetMin_m")(i) = actual.Combined.Minimum;
        t.(label+"Finish_s")(i) = max(candidate.ArrivalTimes);
    end
end
for label = policies
    t.(label+"Passed") = t.(label+"Resolved") & t.(label+"Min_m")>=threshold & ...
        t.(label+"FleetMin_m")>=threshold & ~t.(label+"MapInvalid");
end
result.Trials = t;
result.Threshold = threshold;
end
