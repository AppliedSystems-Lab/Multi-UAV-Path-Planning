function results = verifyRecovery()
%VERIFYRECOVERY Replay matched post-commit outages on the Budapest map.
% These are targeted regression cases, not a fleet success-rate estimate.
scenarios = ["connected","temporary","permanent","in flight","unreachable"];
outages = [0 0;0 5;0 Inf;3 Inf;0 Inf];
sets = cell(numel(scenarios),1);
for i = 1:numel(scenarios)
    sites = zeros(0,3); % Default to the preceding two surveyed waypoints.
    if scenarios(i)=="unreachable"
        sites = [200 0 195]; % Outside the validated map limits.
    end
    [t,logs] = replayObstacleTrial([1 5 16 32 43 53],Recover=true, ...
        Outage=outages(i,:),Sites=sites);
    assert(isequal(t.RecoveryPassed,t.RecoveryOutcome=="delivered"))
    assert(all(t.RecoveryWait_s<=4))
    assert(all(t.RecoveryOutcome(~t.UpdatedResolved)=="unresolved"))
    completed = t.RecoveryOutcome~="unresolved";
    assert(all(t.RecoveryMin_m(completed)>=10 & t.RecoveryFleetMin_m(completed)>=10 ...
        & t.RecoveryMapInvalid(completed)==0))
    t.Scenario = repmat(scenarios(i),height(t),1);
    t.Trigger_s = nan(height(t),1);
    t.LastUsableSample_s = nan(height(t),1);
    t.LastReceipt_s = nan(height(t),1);
    for j = find(t.UpdatedResolved)'
        h = logs(j).Recovery.History;
        assert(issorted(h.Time_s) && all(h.Received_s<=h.Time_s))
        idx = find(ismember(h.State,["blocked","stale"]),1);
        if ~isempty(idx)
            t.Trigger_s(j) = h.Time_s(idx);
            t.LastUsableSample_s(j) = h.Sample_s(idx);
            t.LastReceipt_s(j) = h.Received_s(idx);
        end
        if t.RecoveryTrigger(j)=="stale"
            assert(abs(t.Trigger_s(j)-t.LastUsableSample_s(j)-1.5)<1e-8)
        end
        if t.RecoveryReason(j)=="fresh clearance"
            release = h(h.State=="resume",:);
            assert(height(release)==1 && release.Time_s-release.Sample_s<1.5)
        end
    end
    sets{i} = t(:,["Scenario","Trial","Seed","ObstacleSeed","LastDecision_s", ...
        "Trigger_s","LastUsableSample_s","LastReceipt_s","RecoveryTrigger", ...
        "RecoveryOutcome","RecoveryReason","DroppedReports","RecoveryWait_s", ...
        "RecoveryMin_m","RecoveryFleetMin_m","RecoveryMapInvalid","RecoveryFinish_s","RecoveryPassed"]);
    disp(sets{i}(:,["Scenario","Trial","RecoveryOutcome","RecoveryReason","RecoveryWait_s"]))
end
results = vertcat(sets{:});
first = results(results.Trial==1,:);
assert(first.RecoveryOutcome(1)=="delivered" && first.RecoveryReason(2)=="fresh clearance")
assert(first.RecoveryOutcome(3)=="aborted" && first.RecoveryWait_s(3)==4)
assert(first.RecoveryReason(5)=="no feasible fallback" && ~first.RecoveryPassed(5))
end
