function [shift,timing] = runDeliveryShift(s,sv,requests,sites,homes,options)
%RUNDELIVERYSHIFT Dispatch released orders from one ENU home pad per UAV.
% Policy selects urgent-first or earliest-deadline-first queue ordering.
% Both choose the earliest feasible drop-off, breaking ties by aircraft ID.
% AircraftID defaults to row numbers. Hub pads always index rows in homes.
% Mode="events" reuses validated flight phases within this shift. Detailed
% mode plans every order independently. Both use the same event clock.
% Request the second output to time planning, separation and log writes.
% Observe(t) supplies only current warnings at launch and above pickup.
arguments
    s (1,1) struct
    sv (1,1) validatorOccupancyMap3D
    requests table
    sites table
    homes (:,3) double {mustBeFinite,mustBeReal,mustBeNonempty}
    options.AircraftID (:,1) double {mustBeInteger,mustBePositive,mustBeFinite} = (1:size(homes,1))'
    options.CruiseSpeed (:,1) double {mustBePositive,mustBeFinite} = 8
    options.Duration_s (1,1) double {mustBePositive,mustBeFinite} = 1800
    options.Battery (1,1) struct = deliveryBattery()
    options.Initial_Wh (:,1) double {mustBeNonnegative,mustBeFinite}
    options.Reserve_Wh (1,1) double {mustBeNonnegative,mustBeFinite}
    options.Hubs struct = struct([])
    options.Observe = []
    options.Mode (1,1) string {mustBeMember(options.Mode,["detailed","events"])} = "detailed"
    options.Policy (1,1) string {mustBeMember(options.Policy,["urgent-first","deadline-first"])} = "urgent-first"
end
if options.Policy=="urgent-first"
    keys = ["Priority","Deadline_s","Arrival_s","RequestID"];
    directions = ["descend","ascend","ascend","ascend"];
else
    keys = ["Deadline_s","Priority","Arrival_s","RequestID"];
    directions = ["ascend","descend","ascend","ascend"];
end
stop = options.Duration_s;
fast = options.Mode=="events";
measure = nargout>1;
timing = struct("Planning_s",0,"Separation_s",0,"Logging_s",0,"Reused",0);
b = options.Battery;
n = size(homes,1);
ids = options.AircraftID;
if numel(ids)~=n || numel(unique(ids))~=n
    error("UAV:Shift:IDs","Provide one unique aircraft ID per home pad.")
end
[~,byID] = sort(ids);
speeds = perAircraft(options.CruiseSpeed,n);
if ~isfield(options,"Initial_Wh")
    options.Initial_Wh = b.Capacity_Wh;
end
if ~isfield(options,"Reserve_Wh")
    options.Reserve_Wh = 0.2*b.Capacity_Wh;
end
initial = perAircraft(options.Initial_Wh,n);
charge = initial;
reserve = options.Reserve_Wh;
hubs = options.Hubs;
if ~isempty(hubs)
    pads = [hubs.Pads];
    if any(pads>size(homes,1)) || numel(unique(pads))~=numel(pads) || ...
            numel(unique([hubs.Name]))~=numel(hubs)
        error("UAV:Shift:Hubs","Use unique hub names and assign each mapped home pad at most once.")
    end
end
if any(charge>b.Capacity_Wh) || reserve>b.Capacity_Wh
    error("UAV:Shift:Charge","Charge and reserve cannot exceed capacity.")
end
% Allow 4 m drift toward each other on top of the 10 m minimum.
required = 10+2*4;
for k = 1:n
    if ~corridorClear(homes(k,:),sv,4) || any(vecnorm(homes(1:k-1,:)-homes(k,:),2,2)<required)
        error("UAV:Shift:Homes","Home pads must be mapped and at least %.0f m apart.",required)
    end
    profiles(k) = struct("Time",0,"Position",homes(k,:),"Velocity",zeros(1,3), ...
        "Acceleration",zeros(1,3)); %#ok<AGROW>
end
[release,rejected] = deliveryRequestStream(requests,sites,sv);
arrivals = unique(requests.Arrival_s);
available = zeros(n,1);
monitor = ~isempty(options.Observe);
checkAt = inf(n,1);
bookings = cell(n,1);
recorded = 0;
recovery = table('Size',[2*monitor*height(requests) 7],'VariableTypes',["double","string","double", ...
    "string","double","logical","string"],'VariableNames', ...
    ["Time_s","RequestID","UAV","Warning","Age_s","Stale","Action"]);
busy = zeros(n,1);
previous = zeros(n,1);
energy = table('Size',[0 9],'VariableTypes',["double","double","double","string", ...
    "double","double","string","double","double"],'VariableNames', ...
    ["UAV","Start_s","End_s","State","From_Wh","To_Wh","Hub","Port","Power_W"]);
cache = cell(height(requests),n);
if fast
    % A shift fixes the map, service times, aircraft speeds and pads.
    % Index only routes actually requested, never a full site-pair matrix.
    routes = zeros(0,6);
    templates = cell(0,n);
end
attempts = table('Size',[0 5],'VariableTypes',["double","string","double","double","string"], ...
    'VariableNames',["Time_s","RequestID","UAV","PredictedDropoff_s","Decision"]);
now = 0;
orders = newOrders(release(0));
while true
    expired = orders.Status=="pending" & orders.Deadline_s<=now;
    orders.Status(expired) = "expired";
    if now>=stop
        break
    end
    [service,change] = depotStep(hubs,now,available,charge,b.Capacity_Wh,previous);
    if monitor
        feed = options.Observe(now);
    end
    pending = find(orders.Status=="pending");
    % Only released, unassigned work can change position at an event.
    [~,rank] = sortrows(orders(pending,:),keys,directions);
    retry = Inf;
    for row = pending(rank)'
        order = orders(row,:);
        if fast
            endpoints = [order.Pickup_m order.Destination_m];
            route = find(all(routes==endpoints,2),1);
            if isempty(route)
                routes(end+1,:) = endpoints; %#ok<AGROW>
                route = size(routes,1);
                templates{route,n} = [];
            end
        end
        times = inf(n,1);
        decision = service.State;
        for k = find(service.State=="ready")'
            % Geometry and energy stay fixed across separation retries.
            % Recheck the reserve if this aircraft flew another mission.
            p = cache{row,k};
            if isempty(p) || p.Initial_Wh~=charge(k)
                if measure
                    timer = tic;
                end
                trip = s;
                trip.Depot_m = homes(k,:);
                trip.Pickup_m = order.Pickup_m;
                trip.Destination_m = order.Destination_m;
                trip.Payload_kg = order.Payload_kg;
                if fast && ~isempty(templates{route,k}) && trip.Payload_kg<=b.MaxPayload_kg
                    p = priceFlight(templates{route,k},trip.Payload_kg,b,charge(k),reserve);
                    timing.Reused = timing.Reused+1;
                else
                    [p,base] = dispatchDelivery(trip,sv,Battery=b,Initial_Wh=charge(k), ...
                        Reserve_Wh=reserve,CruiseSpeed=speeds(k));
                    if fast && ~isempty(base)
                        template.Motion = base.Motion;
                        template.Dropoff_s = base.Events.Time_s(base.Events.Event=="dropoff");
                        template.Nearby = nearbyPads(base.Motion,homes,required);
                        templates{route,k} = template;
                        p.Nearby = template.Nearby;
                    end
                end
                cache{row,k} = p;
                if measure
                    timing.Planning_s = timing.Planning_s+toc(timer);
                end
            end
            if ~p.Dispatched
                decision(k) = p.Reason;
                continue
            end
            if monitor && ~isempty(feed)
                hits = routeWarnings(feed,p.Motion.PositionENU_m);
                if any(hits.Block)
                    decision(k) = "disruption";
                    continue
                end
            end
            if measure
                timer = tic;
            end
            if fast
                % Only skip a parked peer if its pad is outside every leg.
                peers = find(available>now | p.Nearby);
                peers(peers==k) = [];
                candidate.Profiles = [appendTrip(profiles(k),p.Motion,now) profiles(peers)];
                clear = isempty(peers) || peersClear(candidate,1,now,required);
            else
                candidate.Profiles = profiles;
                candidate.Profiles(k) = appendTrip(profiles(k),p.Motion,now);
                clear = peersClear(candidate,k,now,required);
            end
            if measure
                timing.Separation_s = timing.Separation_s+toc(timer);
            end
            if ~clear
                decision(k) = "separation";
                continue
            end
            times(k) = now+p.Dropoff_s;
            decision(k) = "not selected";
        end
        [drop,index] = min(times(byID));
        k = byID(index);
        if measure
            timer = tic;
        end
        if isfinite(drop)
            p = cache{row,k};
            decision(k) = "assigned";
            profiles(k) = appendTrip(profiles(k),p.Motion,now);
            available(k) = profiles(k).Time(end);
            service.State(k) = "busy";
            busy(k) = busy(k)+min(stop,available(k))-now;
            % A booked aircraft cannot use a port until its actual landing.
            % Clip its trace at the shift boundary, including partial phases.
            trace = flightEnergy(k,now,stop,p.Trace);
            energy = [energy;trace]; %#ok<AGROW>
            charge(k) = trace.To_Wh(end);
            orders.UAV(row) = ids(k);
            orders.Launch_s(row) = now;
            orders.Dropoff_s(row) = drop;
            orders.Landing_s(row) = available(k);
            orders.ReturnCharge_Wh(row) = p.Remaining_Wh;
            orders.Status(row) = "active";
            orders.Reason(row) = "";
            if monitor
                m = p.Motion;
                i = find(m.Payload_kg>0 & m.PositionENU_m(:,3)==s.CruiseUp_m,1);
                checkAt(k) = now+m.Time_s(i);
                bookings{k} = struct("Row",row,"Motion",m,"Index",i,"Initial",p.Initial_Wh);
                if ~isempty(feed)
                    hits = routeWarnings(feed,m.PositionENU_m);
                    if ~isempty(hits)
                        recorded = recorded+1;
                        recovery(recorded,:) = warningRow(now,order.RequestID,ids(k),hits,"launch");
                    end
                end
            end
        else
            orders.Reason(row) = strjoin(unique(decision),", ");
            if order.Payload_kg>b.MaxPayload_kg
                orders.Status(row) = "failed";
                orders.Reason(row) = "overweight";
            elseif any(ismember(decision,["separation","disruption"]))
                retry = now+5;
            elseif all(service.State=="ready")
                orders.Status(row) = "failed";
            end
        end
        times(~isfinite(times)) = NaN;
        attempts(end+1:end+n,:) = table(repmat(now,n,1),repmat(order.RequestID,n,1), ...
            ids,times,decision,VariableNames=attempts.Properties.VariableNames);
        if fast && orders.Status(row)~="pending"
            cache(row,:) = {[]};
        end
        if measure
            timing.Logging_s = timing.Logging_s+toc(timer);
        end
    end
    % The simulator advances the clock. Only release() exposes order data.
    next = min([stop;retry;change;arrivals(arrivals>now);available(available>now); ...
        orders.Deadline_s(orders.Status=="pending")]);
    % Inspect booked flights in clock order without introducing extra
    % dispatch attempts on a clean shift. A return can advance the next
    % landing, but no airborne UAV can take a charger before that landing.
    while monitor && min(checkAt)<=next
        [at,k] = min(checkAt);
        checkAt(k) = Inf;
        observed = options.Observe(at);
        if isempty(observed)
            continue
        end
        trip = bookings{k};
        row = trip.Row;
        path = trip.Motion.PositionENU_m;
        drop = find(trip.Motion.Payload_kg>0,1,"last")+1;
        hits = routeWarnings(observed,path(trip.Index:drop,:));
        if isempty(hits)
            continue
        end
        launch = orders.Launch_s(row);
        [action,returned,trace] = tryReturn(trip,hits,observed,homes(k,:),sv, ...
            speeds(k),b,reserve,profiles,k,launch,at,required);
        recorded = recorded+1;
        recovery(recorded,:) = warningRow(at,orders.RequestID(row),ids(k),hits,action);
        if action=="divert"
            profiles(k) = returned;
            busy(k) = busy(k)+min(stop,returned.Time(end))-min(stop,available(k));
            available(k) = returned.Time(end);
            next = min(next,available(k));
            energy(energy.UAV==k & energy.Start_s>=launch,:) = [];
            log = flightEnergy(k,launch,stop,trace);
            energy = [energy;log]; %#ok<AGROW>
            charge(k) = log.To_Wh(end);
            orders.ReturnCharge_Wh(row) = trace.Remaining_Wh(end);
            orders.Landing_s(row) = available(k);
            orders.Dropoff_s(row) = NaN;
            orders.Status(row) = "failed";
            orders.Reason(row) = "diverted home";
        end
    end
    % Integrate only to the next event. No future booking can credit energy
    % before a port is available, or during a subsequent outage.
    ground = find(service.State~="busy");
    if ~isempty(ground)
        if measure
            timer = tic;
        end
        after = charge(ground)+service.Power_W(ground)*(next-now)/3600;
        after(service.Port(ground)>0 & after>=b.Capacity_Wh-1e-10) = b.Capacity_Wh;
        rows = table(ground,repmat(now,size(ground)),repmat(next,size(ground)), ...
            service.State(ground),charge(ground),after,service.Hub(ground), ...
            service.Port(ground),service.Power_W(ground),VariableNames=energy.Properties.VariableNames);
        energy = [energy;rows]; %#ok<AGROW>
        charge(ground) = after;
        if measure
            timing.Logging_s = timing.Logging_s+toc(timer);
        end
    end
    previous = service.Port;
    now = next;
    batch = release(now);
    if ~isempty(batch)
        orders = [orders;newOrders(batch)]; %#ok<AGROW>
    end
end

% Reconcile the original input, including invalid and unreleased rows.
future = newOrders(release(realmax));
future.Reason(:) = "not released";
reasons = rejected.Reason;
rejected.Reason = [];
rejected.Pickup_m = nan(height(rejected),3);
rejected.Destination_m = nan(height(rejected),3);
failed = newOrders(rejected);
failed.Status(:) = "failed";
failed.Reason = reasons;
orders = [orders;future;failed];
orders.Status(orders.Dropoff_s<=stop) = "delivered";
orders.Wait_s = orders.Launch_s-orders.Arrival_s;
orders.OnTime = orders.Status=="delivered" & orders.Dropoff_s<=orders.Deadline_s;
statuses = ["delivered","expired","failed","pending","active"];
counts = arrayfun(@(status) nnz(orders.Status==status),statuses);
assert(sum(counts)==height(requests))
summary = array2table(counts,VariableNames=["Delivered","Expired","Failed","Pending","Active"]);
summary.OnTime = nnz(orders.OnTime);
summary.OnTimeRate = summary.OnTime/height(requests);
summary.MeanWait_s = mean(orders.Wait_s,"omitnan");
summary.Utilization = sum(busy)/(n*stop);
% Audit all accepted profiles together, including parked periods and
% committed returns beyond the reporting cutoff.
if measure
    timer = tic;
end
[minima,closest,pairs] = profileMinima(profiles);
if measure
    timing.Separation_s = timing.Separation_s+toc(timer);
    timer = tic;
end
assert(all(minima>=required),"UAV:Shift:Separation","Shift violates the separation margin.")
shift.Orders = removevars(orders,["Pickup_m","Destination_m"]);
shift.Attempts = attempts;
shift.Aircraft = table(ids,homes,initial,charge,busy,busy/stop, ...
    VariableNames=["UAV","Home_m","Initial_Wh","Remaining_Wh","Busy_s","Utilization"]);
shift.Energy = mergeGroundIntervals(energy);
shift.Energy.UAV = ids(shift.Energy.UAV);
shift.Charging = sortrows(shift.Energy(shift.Energy.State=="charging",:),"Start_s");
if ~isempty(hubs)
    dt = energy.End_s-energy.Start_s;
    shift.Aircraft.Queue_s = accumarray(energy.UAV,dt.*(energy.State=="queued"),[n 1]);
    shift.Aircraft.Charging_s = accumarray(energy.UAV,dt.*(energy.State=="charging"),[n 1]);
    shift.Aircraft.Added_Wh = accumarray(energy.UAV,max(0,energy.To_Wh-energy.From_Wh),[n 1]);
    summary.Queue_s = sum(shift.Aircraft.Queue_s);
end
shift.Summary = summary;
shift.Policy = options.Policy;
shift.Duration_s = stop;
shift.Reserve_Wh = reserve;
shift.Separation = table(ids(pairs(:,1)),ids(pairs(:,2)),minima,closest, ...
    VariableNames=["UAV1","UAV2","Minimum_m","ClosestTime_s"]);
shift.Minimum_m = min([Inf;minima]);
shift.Required_m = required;
shift.Profiles = profiles;
if monitor
    shift.Recovery = recovery(1:recorded,:);
end
if measure
    timing.Logging_s = timing.Logging_s+toc(timer);
end
end

function row = warningRow(t,id,uav,hits,action)
row = {t,id,uav,strjoin(hits.Kind,"+"),max(hits.Age_s),any(hits.Stale),action};
end

function [action,returned,trace] = tryReturn(trip,hits,feed,home,sv,speed,b,reserve,profiles,k,launch,at,required)
% Keep the last cleared booking if a new command cannot be delivered
% or an immediate return would endanger a peer or exhaust the reserve.
returned = [];
trace = [];
action = "continue";
if ~any(hits.Block) || any(hits.Kind=="Link")
    return
end
action = "no clear return";
settings = struct("CruiseSpeed",speed,"VerticalSpeed",2,"Acceleration",2,"TurnRate",60,"Margin",4);
tail = landingProfile(trip.Motion,trip.Index,home,sv,settings);
if isempty(tail) || ~isempty(routeWarnings(feed(feed.Block,:),tail.PositionENU_m))
    return
end
motion = [trip.Motion(1:trip.Index-1,:);tail];
cost = estimateDeliveryEnergy(motion,b);
trace = cost.Trace;
trace.Remaining_Wh = trip.Initial-trace.Used_Wh;
if trace.Remaining_Wh(end)<reserve-1e-9
    action = "return below reserve";
    return
end
returned = appendTrip(profiles(k),motion,launch);
profiles(k) = returned;
if peersClear(struct("Profiles",profiles),k,at,required)
    action = "divert";
end
end

function p = priceFlight(template,payload,battery,initial,reserve)
% In this model mass changes phase power only. Requests always have a
% positive payload, so the template identifies every loaded interval.
p = template;
p.Initial_Wh = initial;
p.Motion.Payload_kg(p.Motion.Payload_kg>0) = payload;
energy = estimateDeliveryEnergy(p.Motion,battery);
p.Dispatched = initial-energy.Used_Wh-reserve>=-16*eps(battery.Capacity_Wh);
if ~p.Dispatched
    p.Reason = "undercharged";
    return
end
p.Remaining_Wh = initial-energy.Used_Wh;
p.Trace = energy.Trace;
p.Trace.Remaining_Wh = initial-p.Trace.Used_Wh;
end

function near = nearbyPads(motion,homes,required)
% Each acceleration phase traces a straight segment or a stationary hold.
% Keep borderline cases for the continuous checker, including equality.
x = motion.PositionENU_m;
near = false(size(homes,1),1);
for i = 1:size(x,1)-1
    near = near | segmentDistanceSquared(homes,x(i,:),x(i+1,:))<=(required+1e-8)^2;
end
end

function values = perAircraft(values,n)
if isscalar(values)
    values = repmat(values,n,1);
elseif numel(values)~=n
    error("UAV:Shift:Fleet","Supply a scalar or one value per aircraft.")
end
end

function log = mergeGroundIntervals(energy)
% Unrelated arrivals can split a charging session into several clock steps.
% Preserve flight phase boundaries and each change of port or ground state.
e = sortrows(energy,["UAV","Start_s"]);
first = [true;diff(e.UAV)~=0 | diff(e.Port)~=0 | e.State(2:end)~=e.State(1:end-1) ...
    | e.State(2:end)=="flight"];
last = [first(2:end);true];
log = e(first,:);
log.End_s = e.End_s(last);
log.To_Wh = e.To_Wh(last);
end

function log = flightEnergy(k,start,stop,trace)
% The launch and landing times use the same arithmetic as the route knots.
t = start+trace.Time_s;
last = min(stop,t(end));
keep = t<last;
wh = [trace.Remaining_Wh(keep);interp1(t,trace.Remaining_Wh,last)];
t = [t(keep);last];
n = numel(t)-1;
log = table(repmat(k,n,1),t(1:end-1),t(2:end),repmat("flight",n,1), ...
    wh(1:end-1),wh(2:end),strings(n,1),zeros(n,1),-trace.Power_W(keep), ...
    VariableNames=["UAV","Start_s","End_s","State","From_Wh","To_Wh","Hub","Port","Power_W"]);
end

function orders = newOrders(batch)
orders = batch;
n = height(batch);
orders.Status = repmat("pending",n,1);
orders.Reason = strings(n,1);
orders.UAV = nan(n,1);
orders.Launch_s = nan(n,1);
orders.Dropoff_s = nan(n,1);
orders.Landing_s = nan(n,1);
orders.ReturnCharge_Wh = nan(n,1);
end

function p = appendTrip(p,m,launch)
% The last landing knot holds at home until the next takeoff. Replace
% that knot when a new trip starts at the exact instant of landing.
keep = p.Time<launch;
p.Time = [p.Time(keep);launch+m.Time_s];
p.Position = [p.Position(keep,:);m.PositionENU_m];
p.Velocity = [p.Velocity(keep,:);m.VelocityENU_mps];
p.Acceleration = [p.Acceleration(keep,:);m.AccelerationENU_mps2];
end
