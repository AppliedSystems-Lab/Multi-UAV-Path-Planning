function verifyObstacleReplay(fullRun)
%VERIFYOBSTACLEREPLAY Check four regression cases or both complete sets.
arguments
    fullRun (1,1) logical = false
end
root = fullfile(fileparts(mfilename("fullpath")),"Results");
for base = [20000 30000]
    if base==20000
        file = "Budapest_Uncertain_Trials.csv";
        trials = [1 5 43];
        expectedPasses = 82;
    else
        file = "Budapest_Uncertain_Validation.csv";
        trials = 43;
        expectedPasses = 86;
    end
    saved = readtable(fullfile(root,file),TextType="string");
    if fullRun
        trials = 1:100;
    end
    [t,logs] = replayObstacleTrial(trials,SeedBase=base);
    [found,rows] = ismember(t.Trial,saved.Trial);
    assert(all(found))
    expected = saved(rows,:);
    assert(isequal(t.ObstacleSeed,expected.ObstacleSeed) && isequal(t.Seed,expected.Seed))
    assert(isequal(t.UpdatedAction,expected.UpdatedAction))
    assert(isequal(t.UpdatedPassed,logical(expected.UpdatedPassed)))
    assert(isequal(t.UpdatedResolved,logical(expected.UpdatedResolved)))
    for field = ["FirstReport_s","LastDecision_s","LastSample_s","UpdatedMin_m","UpdatedFinish_s"]
        a = t.(field);
        b = expected.(field);
        assert(all(abs(a-b)<0.01 | (isnan(a) & isnan(b))),"Replay mismatch in %s",field)
    end
    for i = 1:numel(logs)
        history = logs(i).Decisions;
        for j = 1:height(history)
            received = logs(i).Reports.Received_s;
            observed = find(received<=history.Decision_s(j),4,"last");
            assert(isequal(observed,(history.FirstIndex(j):history.LastIndex(j))'))
        end
    end
    if base==20000
        assert(t.UpdatedAction(t.Trial==5)=="late" && t.UpdatedAction(t.Trial==43)=="exhausted")
        assert(~any(t.UpdatedPassed(ismember(t.Trial,[5 43]))))
        assert(isnan(t.FirstAlert_s(t.Trial==1)) && t.UpdatedPassed(t.Trial==1))
        assert(abs(t.FirstAlert_s(t.Trial==5)-63.3479)<0.01)
    else
        event = t(t.Trial==43,:);
        times = [event.LastSample_s event.LastDecision_s event.NextChange_s ...
            event.Departure_s event.Closest_s];
        assert(all(abs(times-[70.5151 71.0862 71.7936 72.0862 78.3396])<0.01))
        assert(abs(event.UpdatedMin_m-9.6347)<0.01 && event.UpdatedResolved && ~event.UpdatedPassed)
        assert(abs(event.FirstAlert_s-73.0151)<0.01 && abs(event.PredictedLead_s-5.3912)<0.01)
    end
    if fullRun
        assert(nnz(t.UpdatedPassed)==expectedPasses)
        % Include unresolved fallback trajectories when counting exposures.
        close = t.UpdatedMin_m<10;
        early = t.FirstAlert_s<t.Closest_s;
        fprintf("Alerts before closest approach in %d of %d sub-10 m replays. " + ...
            "Alerts on %d of %d passing flights.\n",nnz(close & early),nnz(close), ...
            nnz(t.UpdatedPassed & ~isnan(t.FirstAlert_s)),expectedPasses);
    end
    fprintf("%s verified for %d trials (%d passed).\n",file,height(t),nnz(t.UpdatedPassed));
end
end
