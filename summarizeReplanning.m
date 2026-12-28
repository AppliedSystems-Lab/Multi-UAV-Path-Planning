function summary = summarizeReplanning(rows)
%SUMMARIZEREPLANNING Aggregate outcomes by set, always pairing against
% monitor-only flights by both seeds rather than by table position.
summaries = struct([]);
for name = unique(rows.Set,"stable")'
    data = rows(rows.Set==name,:);
    base = data(data.Policy=="Monitor",:);
    keys = ["Trial","Seed","ObstacleSeed"];
    assert(~isempty(base) && height(unique(base(:,keys)))==height(base), ...
        "UAV:Benchmark:Baseline","A unique monitor run is required for every trial.")
    for policy = unique(data.Policy,"stable")'
        t = data(data.Policy==policy,:);
        [found,idx] = ismember(t(:,keys),base(:,keys));
        assert(all(found) && numel(unique(idx))==height(base) && height(t)==height(base), ...
            "UAV:Benchmark:Pairing","Missing or duplicate paired flight.")
        original = base.Outcome(idx)=="delivered";
        delivered = t.Outcome=="delivered";
        common = delivered & original;
        delta = t.Finish_s(common)-base.Finish_s(idx(common));
        assert(all(isfinite(delta)) && all(isnan(t.PairedDelta_s(~common))) && ...
            all(abs(t.PairedDelta_s(common)-delta)<1e-8))
        s.Set = name;
        s.Policy = policy;
        s.Trials = height(t);
        s.Delivered = nnz(delivered);
        s.Aborted = nnz(t.Outcome=="aborted");
        s.Unresolved = nnz(t.Outcome=="unresolved");
        s.Violations = nnz(t.Outcome=="violation");
        s.Below10 = nnz(t.Below10==1);
        s.MapInvalid = nnz(t.MapInvalid==1);
        assert(s.Delivered+s.Aborted+s.Unresolved+s.Violations==s.Trials)
        assert(isequal(t.Outcome=="violation",t.Below10==1 | t.MapInvalid==1))
        s.LateReports = nnz(t.LateReport);
        s.ShortWarnings = nnz(t.ShortWarning);
        s.DeadlineMisses = nnz(t.DeadlineMiss);
        s.Common = nnz(common);
        s.Gained = nnz(delivered & ~original);
        s.Lost = nnz(original & ~delivered);
        s.MedianDelta_s = median(delta);
        s.MeanDelta_s = mean(delta);
        s.MaxDelta_s = max([NaN;delta],[],"omitnan");
        s.Actions = nnz(isfinite(t.Reaction_s));
        s.MedianReaction_s = median(t.Reaction_s,"omitnan");
        s.MaxReaction_s = max(t.Reaction_s,[],"omitnan");
        s.MedianPlanning_ms = 1000*median(t.Planning_s,"omitnan");
        [s.MaxPlanning_ms,worst] = max(1000*t.Planning_s,[],"omitnan");
        s.SlowestTrial = NaN;
        s.SlowestStage = "";
        s.Deadline_ms = NaN;
        if isfinite(s.MaxPlanning_ms)
            s.SlowestTrial = t.Trial(worst);
            s.SlowestStage = t.SlowestStage(worst);
            s.Deadline_ms = 1000*t.Budget_s(worst);
        end
        s.MaxDenseError_m = max(abs([t.DenseObstacle_m-t.ObstacleMin_m; ...
            t.DenseFleet_m-t.FleetMin_m]),[],"omitnan");
        summaries = [summaries;s]; %#ok<AGROW>
    end
end
summary = struct2table(summaries);
end
