function [audit,replay] = replayFleetEvents(events,s,sv,requests,sites,homes,varargin)
%REPLAYFLEETEVENTS Replay the same inputs in detailed mode without shortcuts.
% Supply the original shift options except Mode. The second output retains
% the detailed profiles, close approaches and decisions on unresolved orders.
limits = struct("Time_s",0.001,"Energy_Wh",0.001,"Distance_m",0.001);
clock = tic;
[detail,timing] = runDeliveryShift(s,sv,requests,sites,homes,varargin{:},Mode="detailed");
elapsed = toc(clock);
a = events.Attempts;
b = detail.Attempts;
keys = ["Time_s","RequestID","UAV"];
assert(isequaln(a(:,keys),b(:,keys)) && isequaln(events.Orders.RequestID,detail.Orders.RequestID) ...
    && isequal(events.Separation{:,1:2},detail.Separation{:,1:2}), ...
    "UAV:Replay:Mismatch","The two event histories do not align.")
missed = nnz(b.Decision=="separation" & a.Decision~="separation");
time = maxError(events.Orders{:,["Launch_s","Dropoff_s","Landing_s"]}, ...
    detail.Orders{:,["Launch_s","Dropoff_s","Landing_s"]});
energy = maxError([events.Orders.ReturnCharge_Wh;events.Aircraft.Remaining_Wh;flightUse(events)], ...
    [detail.Orders.ReturnCharge_Wh;detail.Aircraft.Remaining_Wh;flightUse(detail)]);
distance = maxError(events.Separation.Minimum_m,detail.Separation.Minimum_m);
% Compare every attempted booking, including rejected proposals. Exact
% equality of the logs is stronger than comparing shift totals.
same = isequaln(events.Orders,detail.Orders) && isequaln(a,b) && ...
    isequaln(events.Energy,detail.Energy) && isequaln(events.Aircraft,detail.Aircraft);
assert(same && time<=limits.Time_s && energy<=limits.Energy_Wh && ...
    distance<=limits.Distance_m && missed==0,"UAV:Replay:Mismatch", ...
    "Event mode changed a decision, log or metric outside the replay limits.")
audit = table(time,energy,distance,nnz(b.Decision=="separation"),missed,same,elapsed, ...
    timing.Planning_s,timing.Separation_s,timing.Logging_s, ...
    VariableNames=["TimeError_s","EnergyError_Wh","ClearanceError_m","Conflicts", ...
    "MissedConflicts","LogsMatch","Detailed_s","DetailedPlanning_s", ...
    "DetailedSeparation_s","DetailedLogging_s"]);
if nargout>1
    replay.Detailed = detail;
    replay.Close = detail.Separation(detail.Separation.Minimum_m<=detail.Required_m+2,:);
    replay.Unresolved = detail.Orders(detail.Orders.Status~="delivered",:);
    replay.Attempts = b(ismember(b.RequestID,replay.Unresolved.RequestID),:);
end
end

function used = flightUse(shift)
trace = shift.Energy(shift.Energy.State=="flight",:);
used = -sum((trace.End_s-trace.Start_s).*trace.Power_W)/3600;
end

function delta = maxError(x,y)
x = x(:);
y = y(:);
assert(isequal(isnan(x),isnan(y)) && ~any(isinf(x) | isinf(y)), ...
    "UAV:Replay:Mismatch","Missing events or nonfinite metrics differ.")
delta = max([0;abs(x(isfinite(x))-y(isfinite(x)))]);
end
