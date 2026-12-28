function plan = recoverFinalLeg(flight,k,reports,decision,sv,threshold,margin,options)
%RECOVERFINALLEG React to lost updates or a blocked crossing after commitment.
% Outage is a half-open interval of receipt times relative to the decision.
arguments
    flight (1,1) struct
    k (1,1) double {mustBePositive,mustBeInteger}
    reports table
    decision (1,1) double {mustBeFinite,mustBeNonnegative}
    sv (1,1) validatorOccupancyMap3D
    threshold (1,1) double {mustBePositive,mustBeFinite}
    margin (1,1) double {mustBeNonnegative,mustBeFinite}
    options.Outage (1,2) double {mustBeNonnegative} = [0 0]
    options.MaxAge (1,1) double {mustBePositive,mustBeFinite} = 1.5
    options.MaxWait (1,1) double {mustBeNonnegative,mustBeInteger,mustBeFinite} = 4
    options.Sites (:,3) double {mustBeFinite} = zeros(0,3)
end
if options.Outage(2)<options.Outage(1) || ~isfinite(options.Outage(1))
    error("UAV:Recovery:Outage","Provide an ordered outage interval with a finite start.")
end
delay = 0.5;
elapsed = reports.Received_s-decision;
lost = elapsed>0 & elapsed>=options.Outage(1) & elapsed<options.Outage(2);
lostTimes = reports.Received_s(lost);
reports = sortrows(reports(~lost,:),["Received_s","Sample_s"]);
age = reports.Received_s-reports.Sample_s;
assert(all(age>=0),"UAV:Recovery:Time","A report cannot arrive before sampling.")
% A late packet cannot refresh the clock or roll the track backwards.
reports = reports(age<options.MaxAge,:);
if ~isempty(reports)
    reports = reports([true;diff(cummax(reports.Sample_s))>0],:);
end
history = table('Size',[0 4],'VariableTypes',["double","string","double","double"], ...
    'VariableNames',["Time_s","State","Sample_s","Received_s"]);
plan = struct("Flight",flight,"Outcome","unresolved","Reason","", ...
    "Trigger","none","Wait_s",0,"Dropped",nnz(lost),"Reports",reports, ...
    "History",history,"Response",[]);
plan.Timing = table('Size',[0 4],'VariableTypes',["double","string","double","double"], ...
    'VariableNames',["Trigger_s","Stage","Planning_s","Budget_s"]);
record(decision,"committed")
if ~any(reports.Received_s<=decision)
    finish(decision,"unresolved","no usable observation")
    return
end

% A timer fires even if no more packets arrive. A fresh packet exactly
% at the expiry time takes priority over the timer.
expiry = firstExpiry(reports,decision,options.MaxAge);
events = monitorFinalLeg(flight,k,reports(reports.Received_s<expiry,:),decision,threshold,margin);
response = respondToAlert(flight,k,reports,events,sv,threshold,margin);
plan.Response = response;
if isfinite(response.Alert_s)
    plan.Timing(end+1,:) = {response.Alert_s,"alert",response.Planning_s,response.Budget_s};
end
if ~response.Resolved
    trigger = response.Alert_s;
    plan.Trigger = "blocked";
    record(trigger,"blocked")
    if ismember(response.Reason,["insufficient warning","deadline missed","already braking to destination"])
        finish(trigger,"unresolved",response.Reason)
        return
    end
else
    flight = response.Flight;
    plan.Flight = flight;
    if response.Action~="unchanged"
        plan.Trigger = "alert";
        record(response.Alert_s,response.Action)
    end
    if expiry>=flight.ArrivalTimes(k)
        finish(flight.ArrivalTimes(k),"delivered",response.Action)
        return
    end
    trigger = expiry;
    plan.Trigger = "stale";
    record(trigger,"stale")
end

stopTimer = tic;
p = flight.Profiles(k);
command = trigger+delay;
if command>=flight.ArrivalTimes(k)
    finish(trigger,"unresolved","insufficient warning")
    return
end
[x,v] = statesAt(p,command);
brake = norm(v)/flight.Acceleration;
stop = x+0.5*brake*v;
if norm(stop-p.Position(end,:))<1e-8
    finish(trigger,"unresolved","already braking to destination")
    return
end
held = candidate(stop,0);
ready = held.ArrivalTimes(k);
canStop = corridorClear([x;stop],sv,margin) && clearUntil(held,trigger,ready);
% A blocked alert and its fallback share the same command deadline.
elapsedStop = toc(stopTimer);
if plan.Trigger=="blocked"
    elapsedStop = elapsedStop+response.Planning_s;
end
if missed(trigger,"stop",elapsedStop)
    return
end
if ~canStop
    finish(trigger,"unresolved","unsafe stop")
    return
end
if brake>0
    record(command,"braking")
end
record(ready,"holding")
plan.Flight = held;
% Keep the remaining waypoints of a previously approved bypass.
waypoints = p.WaypointArrival(p.WaypointArrival>ready+1e-8);
delivery = [stop;statesAt(p,waypoints)];
deadline = ready+options.MaxWait;
for now = ready:delay:deadline
    reviewTimer = tic;
    if now==ready
        deliveryOpen = corridorClear(delivery,sv,margin);
    end
    plan.Wait_s = now-ready;
    last = find(reports.Received_s<=now,1,"last");
    fresh = now-reports.Sample_s(last)<options.MaxAge;
    if fresh && deliveryOpen
        resumed = candidate(delivery,plan.Wait_s+delay);
        if clearUntil(resumed,now,max(resumed.ArrivalTimes))
            if missed(now,"resume",toc(reviewTimer))
                return
            end
            record(now,"resume")
            plan.Flight = resumed;
            nextExpiry = firstExpiry(reports,now,options.MaxAge);
            if nextExpiry<resumed.ArrivalTimes(k)
                finish(nextExpiry,"unresolved","updates lost again")
            else
                finish(resumed.ArrivalTimes(k),"delivered","fresh clearance")
            end
            return
        end
    end
    if now>=deadline || ~clearUntil(held,now,now+delay)
        break
    end
    if missed(now,"hold",toc(reviewTimer))
        return
    end
end
% Sites are in priority order. A stale estimate can screen an abort,
% but it can never release the aircraft to continue a delivery.
for j = 1:size(options.Sites,1)
    site = options.Sites(j,:);
    if norm(site-p.Position(end,:))<1e-8
        continue
    end
    route = stop;
    if norm(stop-site)>1e-8
        route = [stop;site];
    end
    if ~corridorClear(route,sv,margin)
        continue
    end
    abort = candidate(route,plan.Wait_s+delay);
    if clearUntil(abort,now,max(abort.ArrivalTimes))
        if missed(now,"divert",toc(reviewTimer))
            return
        end
        plan.Flight = abort;
        record(now,"divert")
        finish(abort.ArrivalTimes(k),"aborted","fallback site "+j)
        return
    end
end
if ~missed(now,"divert",toc(reviewTimer))
    finish(now,"unresolved","no feasible fallback")
end

    function late = missed(time,stage,seconds)
        plan.Timing(end+1,:) = {time,stage,seconds,delay};
        late = seconds>=delay;
        if late
            finish(time,"unresolved","deadline missed")
        end
    end

    function f = candidate(route,wait)
        profiles = flight.Profiles;
        profiles(k) = spliceStop(p,command,x,v,brake,route,wait,flight.Acceleration,flight.TurnRate);
        f = assembleFlight(profiles,flight.Delays,flight.Acceleration,flight.TurnRate,flight.Hold);
    end

    function ok = clearUntil(f,start,stopTime)
        % After an outage, old measurements must not dilute a fresh fix.
        recent = reports(reports.Received_s<=start & start-reports.Sample_s<options.MaxAge,:);
        if isempty(recent)
            % For holding or abort only, extrapolate the last known track.
            recent = reports(reports.Received_s<=start,:);
        end
        [estimate,indices] = forecastObstacle(recent,start);
        estimate.EndTime = stopTime;
        % Include stationary time even if all other flights have finished.
        f.ArrivalTimes(k) = stopTime;
        encounter = movingSeparation(f,estimate);
        sample = recent.Sample_s(indices(end));
        buffer = 2*hypot(1,0.3*(encounter.Time-sample));
        ok = encounter.Minimum>=threshold+margin+buffer && ...
            peersClear(f,k,start,threshold+2*margin,stopTime);
    end

    function record(time,state)
        idx = find(reports.Received_s<=time,1,"last");
        sample = NaN;
        received = NaN;
        if ~isempty(idx)
            sample = reports.Sample_s(idx);
            received = reports.Received_s(idx);
        end
        plan.History(end+1,:) = {time,state,sample,received};
    end

    function finish(time,outcome,reason)
        plan.Outcome = outcome;
        plan.Reason = reason;
        plan.Dropped = nnz(lostTimes<=time);
        record(time,outcome)
    end
end

function ok = corridorClear(route,sv,margin)
% Reject out-of-map sites before allocating a voxel grid for the leg.
bounds = sv.StateSpace.StateBounds(1:3,:);
if any(route-margin<bounds(:,1)' | route+margin>bounds(:,2)',"all")
    ok = false;
    return
end
route = route([true;vecnorm(diff(route,1,1),2,2)>1e-8],:);
if size(route,1)==1
    % A stationary hold still needs the entire tracking volume.
    point = route(1,:);
    [~,status] = legVoxels(sv.Map,point,point,margin);
    ok = ~isempty(status) && all(status==0) && isStateValid(sv,[point 1 0 0 0]);
    return
end
try
    trackingAwareRoute(route,sv,margin,0);
    ok = true;
catch err
    if err.identifier~="UAV:Tracking:NoRoute"
        rethrow(err)
    end
    ok = false;
end
end

function expiry = firstExpiry(reports,decision,limit)
i = find(reports.Received_s<=decision,1,"last");
expiry = max(decision,reports.Sample_s(i)+limit);
for j = i+1:height(reports)
    if reports.Received_s(j)>expiry
        break
    end
    expiry = reports.Sample_s(j)+limit;
end
end
