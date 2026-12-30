function [summary,orders,replay] = verifyFleetRecovery(seeds,options)
%VERIFYFLEETRECOVERY Match four localized disruptions and their combination.
% verifyFleetRecovery([42 48 49],SaveResults=true) reproduces the study.
arguments
    seeds (1,:) double {mustBeNonempty,mustBeInteger,mustBeNonnegative,mustBeLessThan(seeds,4294967296)} = [42 48 49]
    options.SaveResults (1,1) logical = false
end
assert(numel(unique(seeds))==numel(seeds),"Use distinct workload seeds.")
[s,sv] = budapestDeliveryScenario();
homes = [s.Depot_m;-10 -70 s.Depot_m(3);50 -70 s.Depot_m(3)];
hub = chargingHub("South",1:3,1,Power_W=900);
names = ["Clear","Wind","Position","Reports","Link","Combined"];
scores = cell(numel(names),numel(seeds));
logs = cell(size(scores));
worst = [Inf Inf];
selected = cell(1,2);
warnings = cell(size(scores));
for j = 1:numel(seeds)
    [batch,sites] = budapestDeliveryRequests(s,Seed=seeds(j));
    extra = table("URG-001",1080,"P1","D3",0.5,"urgent",1260, ...
        VariableNames=batch.Properties.VariableNames);
    requests = [batch;extra];
    args = {s,sv,requests,sites,homes,'Duration_s',2500,'Hubs',hub};
    for i = 1:numel(names)
        [observe,events] = fleetDisruptions(names(i));
        f = runDeliveryShift(args{:},Mode="events",Observe=observe);
        if i==1
            base = f;
            original = runDeliveryShift(args{:},Mode="events");
            assert(isequaln(rmfield(base,'Recovery'),original),"Monitoring changed a clean shift.")
        else
            first = events.Start_s+5*ismember(events.Kind,["Wind","Position"]);
            start = min(first);
            assert(isequaln(f.Attempts(f.Attempts.Time_s<start,:), ...
                base.Attempts(base.Attempts.Time_s<start,:)),"A future event changed an earlier decision.")
        end
        [actual,peak] = disruptedProfiles(f,events);
        [scores{i,j},logs{i,j}] = score(f,base,events,actual,peak,seeds(j),names(i));
        actions = f.Recovery;
        actions.Seed = repmat(seeds(j),height(actions),1);
        actions.Scenario = repmat(names(i),height(actions),1);
        warnings{i,j} = actions;
        if i==1
            continue
        end
        c = scores{i,j};
        distance = [c.Encounter_m c.Minimum_m];
        for rank = find(distance<worst)
            worst(rank) = distance(rank);
            selected{rank} = struct("Shift",f,"Inputs",{[args {'Observe',observe}]}, ...
                "Events",events,"Case",c);
        end
    end
    fprintf("Verified six matched shifts for seed %d.\n",seeds(j))
end
summary = vertcat(scores{:});
orders = vertcat(logs{:});
replay = struct([]);
scope = ["During event","Full shift"];
for rank = find(isfinite(worst))
    run = selected{rank};
    [~,audit] = replayFleetEvents(run.Shift,run.Inputs{:});
    detail = audit.Detailed;
    assert(isequaln(detail.Recovery,run.Shift.Recovery))
    profiles = disruptedProfiles(detail,run.Events);
    c = run.Case;
    if rank==2
        [dist,times,pairs] = profileMinima(profiles);
        [~,idx] = min(dist);
        c.UAV1 = pairs(idx,1);
        c.UAV2 = pairs(idx,2);
        c.Closest_s = times(idx);
        c.Encounter_m = dist(idx);
    end
    result = encounterTrace(detail,profiles,c);
    result.Trace.Scope = repmat(scope(rank),height(result.Trace),1);
    assert(abs(result.Trace.Distance_m(result.Trace.Time_s==c.Closest_s)-worst(rank))<1e-8)
    replay = [replay result]; %#ok<AGROW>
end
if options.SaveResults
    folder = fullfile(fileparts(mfilename('fullpath')),'Results');
    plotFleetRecovery(summary,replay,fullfile(folder,'figures','Budapest_Fleet_Recovery.png'))
    writetable(summary,fullfile(folder,'Budapest_Fleet_Recovery.csv'))
    writetable(orders,fullfile(folder,'Budapest_Recovery_Orders.csv'))
    writetable(vertcat(warnings{:}),fullfile(folder,'Budapest_Recovery_Decisions.csv'))
    writetable(vertcat(replay.Trace),fullfile(folder,'Budapest_Closest_Encounter.csv'))
end
end

function [row,log] = score(f,base,events,actual,peak,seed,name)
o = f.Orders;
b = base.Orders;
assert(isequal(o.RequestID,b.RequestID) && all(ismember(o.Status,["delivered","failed","expired"])))
done = o.Status=="delivered";
lost = b.Status=="delivered" & ~done;
delay = o.Dropoff_s-b.Dropoff_s;
blocked = f.Attempts(f.Attempts.Decision=="disruption",:);
[~,idx] = ismember(blocked.RequestID,o.RequestID);
deferred = isnan(o.Launch_s(idx)) | o.Launch_s(idx)>blocked.Time_s;
held = ismember(o.RequestID,blocked.RequestID(deferred));
% Queue recovery ends when the last held order launches or expires.
released = o.Launch_s;
released(o.Status=="expired") = o.Deadline_s(o.Status=="expired");
for k = find(held & isnan(released))'
    released(k) = max(f.Attempts.Time_s(f.Attempts.RequestID==o.RequestID(k)));
end
recovery = max([0;released(held)-max([0;events.End_s])]);
actions = f.Recovery;
[dist,at,pair] = closestEncounter(f,actual,events);
minima = profileMinima(actual);
reserve = nnz(o.ReturnCharge_Wh<f.Reserve_Wh-1e-9);
urgent = o.RequestID=="URG-001";
row = table(seed,name,nnz(done),nnz(o.OnTime),nnz(lost),nnz(delay>1e-8), ...
    sum(max(0,delay),"omitnan"),done(urgent),o.OnTime(urgent),nnz(held),recovery, ...
    nnz(actions.Action=="divert"),nnz(actions.Stale), ...
    nnz(actions.Action=="no clear return"),nnz(actions.Action=="return below reserve"), ...
    reserve,nnz(minima<10),min(minima),max(peak),pair(1),pair(2),at,dist, ...
    VariableNames=["Seed","Scenario","Delivered","OnTime","Lost","Delayed", ...
    "AddedDelay_s","PriorityDelivered","PriorityOnTime","HeldOrders","Recovery_s", ...
    "Diversions","StaleDecisions","BlockedReturns","ReserveRejections","ReserveFailures", ...
    "SeparationViolations","Minimum_m","PeakDrift_m","UAV1","UAV2","Closest_s","Encounter_m"]);
log = table(repmat(seed,height(o),1),repmat(name,height(o),1),o.RequestID,o.UAV, ...
    b.UAV,o.Status,o.Reason,b.Status,o.Launch_s,o.Dropoff_s,b.Dropoff_s,delay,held,lost, ...
    VariableNames=["Seed","Scenario","RequestID","UAV","BaseUAV","Status","Reason", ...
    "BaseStatus","Launch_s","Dropoff_s","BaseDropoff_s","Delay_s","Held","Lost"]);
end

function [gap,when,pair] = closestEncounter(f,actual,events)
% Restrict ranking to simultaneous flights during a disturbance. The
% separate full-shift violation count includes parked peers and returns.
gap = Inf;
when = NaN;
pair = [NaN NaN];
o = f.Orders;
flown = find(isfinite(o.Launch_s));
for i = flown'
    for j = flown(flown>i & o.UAV(flown)~=o.UAV(i))'
        for k = 1:height(events)
            first = max([o.Launch_s(i) o.Launch_s(j) events.Start_s(k)]);
            last = min([o.Landing_s(i) o.Landing_s(j) events.End_s(k)]);
            if first>=last
                continue
            end
            ids = [o.UAV(i) o.UAV(j)];
            p = actual(ids(1));
            q = actual(ids(2));
            knots = [p.Time;q.Time];
            t = unique([first;knots(knots>first & knots<last);last]);
            [x,v,a] = statesAt(p,t);
            [y,w,b] = statesAt(q,t);
            [d,at] = closestApproach(t,x-y,v-w,a-b);
            if d<gap
                gap = d;
                when = at;
                pair = ids;
            end
        end
    end
end
if isinf(gap)
    gap = NaN;
end
end

function replay = encounterTrace(f,actual,c)
t = unique([c.Closest_s+(-15:0.1:15)';c.Closest_s]);
t = t(t>=0);
p = statesAt(actual(c.UAV1),t);
q = statesAt(actual(c.UAV2),t);
x = statesAt(f.Profiles(c.UAV1),t);
y = statesAt(f.Profiles(c.UAV2),t);
n = numel(t);
replay.Case = c;
replay.Recovery = f.Recovery;
replay.Trace = table(repmat(c.Seed,n,1),repmat(c.Scenario,n,1),t, ...
    repmat(c.UAV1,n,1),p,repmat(c.UAV2,n,1),q,vecnorm(p-q,2,2), ...
    vecnorm(x-y,2,2),vecnorm(p-x,2,2),vecnorm(q-y,2,2), ...
    VariableNames=["Seed","Scenario","Time_s","UAV1","Position1_m","UAV2","Position2_m", ...
    "Distance_m","Planned_m","Error1_m","Error2_m"]);
end
