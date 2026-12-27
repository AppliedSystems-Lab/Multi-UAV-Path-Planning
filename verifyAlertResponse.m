function [primary,validation] = verifyAlertResponse(fullRun)
%VERIFYALERTRESPONSE Compare active maneuvers with the frozen monitor runs.
% Set fullRun=true to return both 100-row comparisons for export.
arguments
    fullRun (1,1) logical = false
end
primary = checkSet(20000,"Trials",[1 5 53],fullRun);
validation = checkSet(30000,"Validation",43,fullRun);
end

function result = checkSet(base,name,trials,fullRun)
if fullRun
    trials = 1:100;
end
[t,logs] = replayObstacleTrial(trials,SeedBase=base,Respond=true);
file = fullfile(fileparts(mfilename("fullpath")),"Results","Budapest_Uncertain_"+name+".csv");
saved = readtable(file);
[found,rows] = ismember(t.Trial,saved.Trial);
assert(all(found) && isequal(t.ObstacleSeed,saved.ObstacleSeed(rows)))
assert(isequal(t.UpdatedPassed,logical(saved.UpdatedPassed(rows))))
assert(max(abs(t.UpdatedMin_m-saved.UpdatedMin_m(rows)))<1e-6)
assert(~any(t.ResponsePassed & (~t.ResponseResolved | ~t.UpdatedResolved)))
active = ismember(t.ResponseAction,["brake","divert"]);
assert(all(t.Planning_s(active)<t.Budget_s(active)))
for i = 1:numel(logs)
    if ~active(i)
        assert(isequaln(logs(i).Response.Flight,logs(i).Flight))
        continue
    end
    % Independent 1 ms check of the actual path, from entry through the
    % last delivery, including the reaction interval and braking phase.
    log = logs(i);
    after = log.Response.Flight;
    assert(isequaln(after.Profiles(2:end),log.Flight.Profiles(2:end)))
    old = log.Flight.Profiles(1);
    new = after.Profiles(1);
    knots = unique([old.Time;new.Time;t.Command_s(i)]);
    knots = knots(knots<=t.Command_s(i));
    [x,v] = statesAt(old,knots);
    [y,w] = statesAt(new,knots);
    assert(max(abs([x-y v-w]),[],"all")<1e-8)
    actual = evaluateWindTrial(after,t.Seed(i),ReferenceDurations=log.ReferenceDurations_s, ...
        SampleStep=0.001);
    valid = actual.Time>=log.Truth(1).StartTime;
    times = actual.Time(valid);
    starts = [log.Truth.StartTime];
    segment = discretize(times,[starts Inf]);
    positions = vertcat(log.Truth.Position);
    velocities = vertcat(log.Truth.Velocity);
    obstacle = positions(segment,:)+(times-reshape(starts(segment),[],1)).*velocities(segment,:);
    distances = cellfun(@(p) min(vecnorm(p(valid,:)-obstacle,2,2)),actual.Combined.Positions);
    assert(abs(min(distances)-t.ResponseMin_m(i))<0.005)
end
if base==30000
    missed = t(t.Trial==43,:);
    assert(missed.ResponsePassed && missed.ResponseAction=="brake")
    assert(abs(missed.ResponseMin_m-12.324)<0.01)
else
    assert(t.ResponseAction(t.Trial==1)=="unchanged" && ~t.ResponsePassed(t.Trial==5))
    assert(t.ResponseAction(t.Trial==53)=="divert" && t.ResponsePassed(t.Trial==53))
end
result = t(:,["Trial","Seed","ObstacleSeed","UpdatedResolved","UpdatedPassed", ...
    "UpdatedMin_m","UpdatedFinish_s","FirstAlert_s","PredictedLead_s","ResponseAction", ...
    "ResponseReason","Planning_s","Budget_s","Command_s","Stop_s","PredictedMin_m", ...
    "ResponseMin_m","ResponseClosest_s","ResponseFleetMin_m","ResponseMapInvalid", ...
    "ResponseFinish_s","ResponseResolved","ResponsePassed"]);
fprintf("%s | %d trials | %d baseline passes | %d with response | %d maneuvers\n", ...
    name,height(t),nnz(t.UpdatedPassed),nnz(t.ResponsePassed),nnz(active));
end
