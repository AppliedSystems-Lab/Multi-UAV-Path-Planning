function rows = analyzeReplanningSet(t,logs,setName)
%ANALYZEREPLANNINGSET Keep one row per policy and matched flight.
% Diagnostic paths from rejected decisions are never counted as flights.
arguments
    t table
    logs (1,:) struct
    setName (1,1) string {mustBeMember(setName,["Primary","Validation","Fresh"])}
end
names = ["Primary","Validation","Fresh"];
base = 10000*(1+find(names==setName));
assert(isequal(t.Trial,(1:100)') && isequal(t.Seed,10000+t.Trial) && ...
    isequal(t.ObstacleSeed,base+t.Trial) && isequal([logs.Trial]',t.Trial))
if setName~="Fresh"
    suffix = "Trials";
    if setName=="Validation"
        suffix = "Validation";
    end
    root = fullfile(fileparts(mfilename("fullpath")),"Results");
    saved = readtable(fullfile(root,"Budapest_Uncertain_"+suffix+".csv"));
    assert(isequal(t.Seed,saved.Seed) && isequal(t.ObstacleSeed,saved.ObstacleSeed))
    assert(isequal(t.UpdatedPassed,logical(saved.UpdatedPassed)) && ...
        isequal(t.UpdatedAction,string(saved.UpdatedAction)))
    for field = ["UpdatedMin_m","UpdatedFleetMin_m","UpdatedFinish_s"]
        assert(max(abs(t.(field)-saved.(field)))<1e-6,"Baseline changed in %s.",field)
    end
end

policies = ["Monitor","Response","Recovery","Outage"];
prefix = ["Updated","Response","Recovery","Outage"];
parts = cell(size(policies));
n = height(t);
for j = 1:numel(policies)
    tag = prefix(j);
    a = t(:,["Trial","Seed","ObstacleSeed","UpdatedAction","FirstReport_s","DecisionDeadline_s"]);
    a.Set = repmat(setName,n,1);
    a.Policy = repmat(policies(j),n,1);
    a.Outcome = repmat("unresolved",n,1);
    a.Outcome(t.(tag+"Passed")) = "delivered";
    a.Reason = t.UpdatedAction;
    a.Trigger_s = nan(n,1);
    a.PredictedLead_s = nan(n,1);
    a.Reaction_s = nan(n,1);
    a.SlowestStage = strings(n,1);
    a.Planning_s = nan(n,1);
    a.Budget_s = nan(n,1);
    a.DroppedReports = zeros(n,1);
    if j==1
        flown = t.UpdatedResolved;
        a.Trigger_s(flown) = t.FirstAlert_s(flown);
        a.PredictedLead_s(flown) = t.PredictedLead_s(flown);
    elseif j==2
        flown = t.ResponseResolved;
        a.Reason = t.ResponseReason;
        a.Reason(t.ResponseResolved) = t.ResponseAction(t.ResponseResolved);
        active = isfinite(t.Budget_s);
        a.Trigger_s(active) = t.FirstAlert_s(active);
        a.PredictedLead_s(active) = t.PredictedLead_s(active);
        a.SlowestStage(active) = "alert";
        a.Planning_s(active) = t.Planning_s(active);
        a.Budget_s(active) = t.Budget_s(active);
        acted = active & flown;
        a.Reaction_s(acted) = t.Command_s(acted)-a.Trigger_s(acted);
    else
        flown = isfinite(t.(tag+"Finish_s"));
        a.Reason = t.(tag+"Reason");
        a.Outcome(t.(tag+"Outcome")=="aborted") = "aborted";
        if tag=="Outage"
            a.DroppedReports = t.OutageDroppedReports;
        end
        for i = find(t.UpdatedResolved)'
            plan = logs(i).(tag);
            timings = plan.Timing;
            if isempty(timings)
                continue
            end
            [a.Planning_s(i),idx] = max(timings.Planning_s);
            a.SlowestStage(i) = timings.Stage(idx);
            a.Budget_s(i) = timings.Budget_s(idx);
            a.Trigger_s(i) = timings.Trigger_s(1);
            a.PredictedLead_s(i) = plan.Response.Lead_s;
            first = find(ismember(plan.History.State,["braking","holding"]),1);
            if plan.Response.Resolved && isfinite(plan.Response.Command_s)
                a.Reaction_s(i) = plan.Response.Command_s-a.Trigger_s(i);
            elseif ~isempty(first)
                % At rest, the hold begins after the current turn finishes.
                a.Reaction_s(i) = plan.History.Time_s(first)-a.Trigger_s(i);
            end
        end
    end
    a.LateReport = t.UpdatedAction=="late";
    a.DeadlineMiss = a.Reason=="deadline missed";
    a.ShortWarning = a.Reason=="insufficient warning";
    a.ObstacleMin_m = t.(tag+"Min_m");
    a.FleetMin_m = t.(tag+"FleetMin_m");
    a.MapInvalid = double(t.(tag+"MapInvalid"));
    a.Finish_s = t.(tag+"Finish_s");
    a.Below10 = double(min(a.ObstacleMin_m,a.FleetMin_m)<10);
    a{~flown,["ObstacleMin_m","FleetMin_m","MapInvalid","Finish_s","Below10"]} = ...
        nan(nnz(~flown),5);
    violation = a.Below10==1 | a.MapInvalid==1;
    a.Outcome(violation) = "violation";
    assert(isequal(a.Outcome=="delivered",t.(tag+"Passed")))
    a.PairedDelta_s = a.Finish_s-t.UpdatedFinish_s;
    a.PairedDelta_s(~t.UpdatedPassed | a.Outcome~="delivered") = NaN;
    a.DenseObstacle_m = nan(n,1);
    a.DenseFleet_m = nan(n,1);
    parts{j} = a;
end

% Reuse samples only when the entire reference flight is identical.
for i = 1:n
    log = logs(i);
    flights = {log.Flight,log.Response.Flight,log.Recovery.Flight,log.Outage.Flight};
    sampled = false(1,4);
    for j = 1:4
        if parts{j}.Outcome(i)=="unresolved"
            continue
        end
        same = find(sampled & cellfun(@(f) isequaln(f.Profiles,flights{j}.Profiles),flights),1);
        if isempty(same)
            [gap,peer] = denseFlightMinima(flights{j},t.Seed(i),log.ReferenceDurations_s,log.Truth);
            sampled(j) = true;
        else
            gap = parts{same}.DenseObstacle_m(i);
            peer = parts{same}.DenseFleet_m(i);
        end
        parts{j}.DenseObstacle_m(i) = gap;
        parts{j}.DenseFleet_m(i) = peer;
        assert(abs(gap-parts{j}.ObstacleMin_m(i))<0.005 && ...
            abs(peer-parts{j}.FleetMin_m(i))<0.005 && ...
            (min(gap,peer)<10)==parts{j}.Below10(i), ...
            "Dense check failed for %s trial %d, %s.",setName,i,policies(j))
    end
end
rows = vertcat(parts{:});
end
