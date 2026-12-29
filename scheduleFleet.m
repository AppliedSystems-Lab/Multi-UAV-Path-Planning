function plan = scheduleFleet(jobs,required,options)
%SCHEDULEFLEET Book one stop-and-turn route per aircraft, in priority order.
% jobs is a table with UAV (unique positive integer), Route_m (cell of ENU
% waypoints), Earliest_s, Latest_s, Speed_mps and numeric Priority (high first).
% Optional Holds cells contain [interior waypoint, extra seconds] rows.
% Previous and Now_s preserve launches through Now_s. A changed route or
% hold on an active flight must preserve all motion up to the planning time.
% Pass Corridors=flightCorridors(...) to validate routes and book crossings.
% Otherwise prevalidate routes against the map. Endpoints remain occupied.
arguments
    jobs table
    required (1,1) double {mustBePositive,mustBeFinite}
    options.Acceleration (1,1) double {mustBePositive,mustBeFinite} = 2
    options.TurnRate (1,1) double {mustBePositive,mustBeFinite} = 60
    options.Now_s (1,1) double {mustBeNonnegative,mustBeFinite} = 0
    options.Previous (1,1) struct
    options.Corridors (1,1) struct
end
jobs = validateJobs(jobs);
n = height(jobs);
now = options.Now_s;
launch = nan(n,1);
finish = nan(n,1);
reason = strings(n,1);
conflicts = zeros(n,1);
revised = false(n,1);
if isfield(options,"Previous") && isfield(options.Previous,"Corridors") && ~isfield(options,"Corridors")
    options.Corridors = options.Previous.Corridors;
end
controlled = isfield(options,"Corridors");
visits = repmat({zeros(0,3)},n,1);
mustHold = false(n,1);
if controlled
    air = options.Corridors;
    for k = 1:n
        if ~corridorClear(jobs.Route_m{k},air.Validator,air.Margin_m)
            error("UAV:Corridor:Route","UAV %d has a blocked or unsurveyed leg.",jobs.UAV(k))
        end
    end
end
% Deferred aircraft remain parked. Every accepted flight must also clear
% all lower-priority starting pads, even if those aircraft never leave.
for k = 1:n
    route = jobs.Route_m{k};
    profiles(k) = struct("Time",0,"Position",route(1,:), ...
        "Velocity",zeros(1,3),"Acceleration",zeros(1,3)); %#ok<AGROW>
end
if isfield(options,"Previous")
    prior = options.Previous;
    if now<prior.Now_s || ~isequal(prior.Schedule.UAV,jobs.UAV)
        error("UAV:Fleet:Replan","Keep the same aircraft IDs and advance the planning clock.")
    end
    locked = prior.Schedule.Launch_s<=now;
    for k = 1:n
        if ~isequal(profiles(k).Position,prior.Profiles(k).Position(1,:))
            error("UAV:Fleet:Replan","Keep starting pads unchanged.")
        end
        if locked(k)
            profiles(k) = prior.Profiles(k);
            launch(k) = prior.Schedule.Launch_s(k);
            finish(k) = prior.Schedule.Finish_s(k);
            if controlled
                % Reconstruct only committed bookings. Future launches may
                % change priority and must never block their replacements.
                visits{k} = corridorWindows(profiles(k),air.Bounds);
                mustHold(k) = isfinite(firstConflict(visits{k},air.Closures_s,now));
            end
            revised(k) = ~isequal(jobs(k,:),prior.Jobs(k,:));
            fixed = ["Earliest_s","Latest_s","Speed_mps","Priority"];
            if revised(k) && (finish(k)<=now || ~isequal(jobs(k,fixed),prior.Jobs(k,fixed)))
                error("UAV:Fleet:Replan","Only future route legs and holds may change during flight.")
            end
        end
    end
end
[~,order] = sortrows(jobs,["Priority","Latest_s","Earliest_s","UAV"], ...
    ["descend","ascend","ascend","ascend"]);
% Check revisions against all other commitments before assigning new work.
pending = order(isnan(launch(order)));
for k = [order(revised(order) | mustHold(order));pending]'
    first = max(now,jobs.Earliest_s(k));
    if isnan(launch(k)) && first>jobs.Latest_s(k)
        reason(k) = "window expired";
        continue
    end
    holds = jobs.Holds{k};
    motion = buildMotionProfile(jobs.Route_m{k},0,jobs.Speed_mps(k), ...
        options.Acceleration,options.TurnRate,holds(:,1),holds(:,2));
    if controlled
        blocked = air.Closures_s;
        if air.Exclusive
            blocked = [blocked;vertcat(visits{(1:n)~=k})]; %#ok<AGROW>
        end
    end
    candidate.Profiles = profiles;
    if ~isnan(launch(k))
        p = delayProfile(motion,launch(k));
        if controlled
            [p,holds] = protectCrossing(p,motion,launch(k),jobs(k,:),blocked, ...
                options,profiles,k,required);
        end
        if ~isempty(p)
            checkHistory(profiles(k),p,now)
            candidate.Profiles(k) = p;
        end
        if ~isempty(p) && peersClear(candidate,k,now,required)
            profiles(k) = p;
            finish(k) = p.Time(end);
            if controlled
                visits{k} = corridorWindows(p,air.Bounds);
                jobs.Holds{k} = holds;
            end
        else
            if mustHold(k)
                error("UAV:Corridor:Unresolved","UAV %d cannot wait safely before the closure.",jobs.UAV(k))
            end
            jobs(k,:) = prior.Jobs(k,:);
            reason(k) = "replan rejected, original flight retained";
            conflicts(k) = 1;
        end
        continue
    end
    reason(k) = "separation";
    % Try one-second increments and include a fractional closing boundary.
    last = jobs.Latest_s(k);
    if controlled
        windows = corridorWindows(motion,air.Bounds);
        last = min(last,jobs.Earliest_s(k)+air.MaxWait_s);
        if first>last
            reason(k) = "wait limit";
            continue
        end
    end
    t = first;
    while true
        candidate.Profiles(k) = delayProfile(motion,t);
        occupied = false;
        if controlled
            proposed = windows+[0 t t];
            occupied = isfinite(firstConflict(proposed,blocked,now));
        end
        if ~occupied && peersClear(candidate,k,t,required)
            profiles(k) = candidate.Profiles(k);
            if controlled
                visits{k} = proposed;
            end
            launch(k) = t;
            finish(k) = profiles(k).Time(end);
            reason(k) = "";
            break
        end
        conflicts(k) = conflicts(k)+1;
        if t==last
            if controlled && last==jobs.Earliest_s(k)+air.MaxWait_s
                reason(k) = "wait limit";
            elseif occupied
                reason(k) = "corridor unavailable";
            end
            break
        end
        t = min(t+1,last);
    end
end
[minimum,closest,pairs] = profileMinima(profiles);
if any(minimum<required)
    error("UAV:Fleet:Conflict","Initial pads or committed flights violate the requested separation.")
end
plan.Now_s = now;
plan.Jobs = jobs;
plan.Schedule = table(jobs.UAV,launch,finish,reason,conflicts, ...
    VariableNames=["UAV","Launch_s","Finish_s","Reason","ConflictRejections"]);
plan.Profiles = profiles;
plan.Separation = table(jobs.UAV(pairs(:,1)),jobs.UAV(pairs(:,2)),minimum,closest, ...
    VariableNames=["UAV1","UAV2","Minimum_m","ClosestTime_s"]);
plan.Minimum_m = min([Inf;minimum]);
plan.Required_m = required;
if controlled
    plan.Corridors = air;
    entries = vertcat(visits{:});
    ids = repelem(jobs.UAV,cellfun(@(v) size(v,1),visits));
    plan.Crossings = sortrows(table(ids(:),entries(:,1),entries(:,2),entries(:,3), ...
        VariableNames=["UAV","Segment","Enter_s","Exit_s"]),"Enter_s");
    plan.Reservations = plan.Crossings(air.Exclusive & plan.Crossings.Exit_s>now,:);
    % A change of airspace rules cannot undo two committed flights.
    for id = 1:size(air.Bounds,1)
        r = plan.Reservations(plan.Reservations.Segment==id,:);
        if any(r.Enter_s(2:end)<r.Exit_s(1:end-1))
            error("UAV:Corridor:Unresolved","Committed flights overlap on segment %d.",id)
        end
    end
end
end

function entry = firstConflict(windows,blocked,now)
% Half-open intervals permit entry at the exact reopening time.
entry = Inf;
for j = 1:size(windows,1)
    w = windows(j,:);
    if w(3)>now && any(blocked(:,1)==w(1) & blocked(:,2)<w(3) & blocked(:,3)>max(w(2),now))
        entry = w(2);
        return
    end
end
end

function [p,holds] = protectCrossing(p,motion,launch,job,blocked,options,profiles,k,required)
air = options.Corridors;
now = options.Now_s;
holds = job.Holds{1};
entry = firstConflict(corridorWindows(p,air.Bounds),blocked,now);
if isinf(entry)
    return
end
% Wait only at a stop that has not been passed. Recheck the entire
% remaining flight, since waiting for one segment can block another.
arrival = launch+motion.WaypointArrival;
stops = find(launch+motion.WaypointDeparture>=now & arrival<entry);
candidate.Profiles = profiles;
for stop = flip(stops(stops>1))'
    for delay = 1:(air.MaxWait_s-sum(holds(:,2)))
        trial = [holds;stop delay];
        m = buildMotionProfile(job.Route_m{1},0,job.Speed_mps,options.Acceleration, ...
            options.TurnRate,trial(:,1),trial(:,2));
        candidate.Profiles(k) = delayProfile(m,launch);
        w = corridorWindows(candidate.Profiles(k),air.Bounds);
        if isinf(firstConflict(w,blocked,now)) && peersClear(candidate,k,now,required)
            p = candidate.Profiles(k);
            holds = trial;
            return
        end
    end
end
p = [];
end

function checkHistory(old,new,now)
% Equal states and accelerations at every past phase start imply identical
% motion between knots. A new acceleration may begin at the decision time.
t = unique([old.Time(old.Time<now);new.Time(new.Time<now);now]);
[x,v,a] = statesAt(old,t);
[y,w,b] = statesAt(new,t);
if new.Time(end)<=now || ~isequal(x,y) || ~isequal(v,w) || ~isequal(a(1:end-1,:),b(1:end-1,:))
    error("UAV:Fleet:Replan","A proposed route changes the flight history.")
end
end

function p = delayProfile(m,t)
p = struct("Time",m.Time+t,"Position",m.Position, ...
    "Velocity",m.Velocity,"Acceleration",m.Acceleration);
if t>0
    p.Time = [0;p.Time];
    p.Position = [p.Position(1,:);p.Position];
    p.Velocity = [zeros(1,3);p.Velocity];
    p.Acceleration = [zeros(1,3);p.Acceleration];
end
end

function jobs = validateJobs(jobs)
fields = ["UAV","Route_m","Earliest_s","Latest_s","Speed_mps","Priority"];
if isempty(jobs) || ~all(ismember(fields,jobs.Properties.VariableNames))
    error("UAV:Fleet:Jobs","Provide a nonempty flight table with all required columns.")
end
if ~ismember("Holds",jobs.Properties.VariableNames)
    jobs.Holds = repmat({zeros(0,2)},height(jobs),1);
end
jobs = jobs(:,[fields "Holds"]);
for name = ["UAV","Earliest_s","Latest_s","Speed_mps","Priority"]
    validateattributes(jobs.(name),{'double'},{'column','real','finite'},mfilename,name)
end
if any(jobs.UAV<=0 | mod(jobs.UAV,1)~=0) || numel(unique(jobs.UAV))~=height(jobs)
    error("UAV:Fleet:IDs","Provide one unique positive integer ID per aircraft.")
end
if any(jobs.Earliest_s<0 | jobs.Latest_s<jobs.Earliest_s | jobs.Latest_s>=flintmax | jobs.Speed_mps<=0)
    error("UAV:Fleet:Limits","Check launch windows and positive speed limits.")
end
validateattributes(jobs.Route_m,{'cell'},{'column'})
validateattributes(jobs.Holds,{'cell'},{'column'})
for k = 1:height(jobs)
    route = jobs.Route_m{k};
    validateattributes(route,{'double'},{'2d','ncols',3,'finite','real'})
    if size(route,1)<2 || any(all(diff(route)==0,2))
        error("UAV:Fleet:Route","Supply at least two distinct consecutive waypoints.")
    end
    if isempty(jobs.Holds{k})
        jobs.Holds{k} = zeros(0,2);
    end
    h = jobs.Holds{k};
    validateattributes(h,{'double'},{'2d','ncols',2,'finite','real','nonnegative'})
    if any(h(:,1)<2 | h(:,1)>=size(route,1) | mod(h(:,1),1)~=0)
        error("UAV:Fleet:Hold","Specify holds at interior waypoints.")
    end
end
jobs = sortrows(jobs,"UAV");
end
