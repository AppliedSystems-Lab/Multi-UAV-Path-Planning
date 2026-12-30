function [result,orders] = runBudapestDay(net,seed,options)
%RUNBUDAPESTDAY Schedule one day of hub pickups on validated routes.
% A booking occupies airspace from pickup through landing. Aircraft in
% storage, turnaround and charging are outside the shared flight volume.
% HubOutage = [hub start_s end_s] suspends launches and charging. The
% landing pad stays open to recover flights that are already committed.
arguments
    net (1,1) struct
    seed (1,1) double
    options.Requests (1,1) double {mustBePositive,mustBeInteger} = 2000
    options.Duration_s (1,1) double {mustBePositive,mustBeInteger} = 86400
    options.AircraftPerHub (1,1) double {mustBePositive,mustBeInteger} = 20
    options.PortsPerHub (1,1) double {mustBePositive,mustBeInteger} = 4
    options.HubOutage (1,3) double {mustBeFinite,mustBeNonnegative} = [0 0 0]
end
clock = tic;
n = options.Requests;
stop = options.Duration_s;
outage = options.HubOutage;
down = outage(1);
if any(outage) && (down<1 || down>size(net.Hubs,1) || fix(down)~=down || outage(2)>=outage(3))
    error("UAV:Day:Outage","Specify a valid hub and an increasing outage interval.")
end
assert(net.Step<=net.Turnaround && all(net.MapClear),"UAV:Day:Network", ...
    "Use validated routes and a turnaround at least as long as a launch slot.")
hubs = size(net.Hubs,1);
orders = budapestDayOrders(seed,n,stop,hubs,numel(net.Finish)/hubs);
arrival = orders.Arrival_s;
deadline = orders.Deadline_s;
urgent = orders.Urgent;
hub = orders.Hub;
route = orders.Route;
cost = net.Empty(route)+orders.Payload_kg.*net.PerKg(route);
approved = cost<=net.Battery.Capacity_Wh-net.Reserve;
ready = zeros(options.AircraftPerHub,size(net.Hubs,1));
free = zeros(options.PortsPerHub,size(net.Hubs,1));
launch = nan(n,1);
landing = launch;
aircraft = launch;
port = launch;
plug = launch;
charged = launch;
pending = zeros(0,1);
flying = zeros(0,1);
next = 1;
rejected = 0;
peak = 0;
% Block future route/slot pairs only after a launch is committed.
step = net.Step;
slots = ceil(stop/step);
conflicts = net.Gap<net.Margin;
span = size(conflicts,3);
blocked = false(size(conflicts,1),slots+span);
for tick = 1:slots+1
    now = (tick-1)*step;
    % Assign ports by actual landing time, including the final returns.
    % Turnaround exceeds one slot, so processing at this tick cannot
    % delay a ready aircraft. A landing exactly at now still occupies space.
    back = landing(flying)<now | tick>slots;
    if any(back)
        landed = flying(back);
        [~,idx] = sort(landing(landed));
        for j = landed(idx)'
            h = hub(j);
            [t,p] = min(free(:,h));
            port(j) = p+(h-1)*options.PortsPerHub;
            plug(j) = max(t,landing(j)+net.Turnaround);
            if h==down && plug(j)>=outage(2) && plug(j)<outage(3)
                plug(j) = outage(3);
            end
            charged(j) = plug(j)+3600*cost(j)/net.Power;
            if h==down && plug(j)<outage(2) && charged(j)>outage(2)
                charged(j) = charged(j)+outage(3)-outage(2);
            end
            free(p,h) = charged(j);
            ready(aircraft(j)-(h-1)*options.AircraftPerHub,h) = charged(j);
        end
        flying = flying(~back);
    end
    if tick>slots
        break
    end
    % The release cursor exposes only orders that have already arrived.
    first = next;
    while next<=n && arrival(next)<=now
        next = next+1;
    end
    if next>first
        batch = (first:next-1)';
        pending = [pending;batch(approved(batch))]; %#ok<AGROW>
        % Arrival order breaks ties inside each priority class.
        pending = [pending(urgent(pending));pending(~urgent(pending))];
    end
    if isempty(pending)
        continue
    end
    pending = pending(deadline(pending)>now);
    for j = pending'
        h = hub(j);
        if h==down && now>=outage(2) && now<outage(3)
            continue
        end
        r = route(j);
        [t,u] = min(ready(:,h));
        if t>now
            continue
        end
        if blocked(r,tick)
            rejected = rejected+1;
            continue
        end
        launch(j) = now;
        landing(j) = now+net.Finish(r);
        aircraft(j) = u+(h-1)*options.AircraftPerHub;
        ready(u,h) = Inf;
        flying(end+1,1) = j; %#ok<AGROW>
        window = tick:tick+span-1;
        blocked(:,window) = blocked(:,window) | reshape(conflicts(r,:,:),[],span);
    end
    pending = pending(isnan(launch(pending)));
    peak = max(peak,numel(flying));
end

booked = isfinite(launch);
drop = launch+net.Drop(route);
done = drop<=stop;
onTime = done & drop<=deadline;
queue = plug-(landing+net.Turnaround);
status = repmat("pending",n,1);
status(deadline<=stop) = "expired";
status(~approved) = "rejected";
status(booked) = "active";
status(done) = "delivered";
orders.Status = status;
orders.UAV = aircraft;
orders.Launch_s = launch;
orders.Dropoff_s = drop;
orders.Landing_s = landing;
orders.Wait_s = launch-arrival;
orders.OnTime = onTime;
orders.Energy_Wh = cost.*booked;
orders.Port = port;
orders.Queue_s = queue;
orders.Plug_s = plug;
orders.Charged_s = charged;
audit = auditDay(net,orders);
assert(all(queue(booked)>=0) && all(charged(booked)>plug(booked)))
assertNoOverlap(aircraft(booked),launch(booked),charged(booked))
assertNoOverlap(port(booked),plug(booked),charged(booked))
assert(all(launch(booked)>=arrival(booked) & launch(booked)<deadline(booked)))
result = table(seed,stop,numel(ready),numel(free),n,nnz(urgent),nnz(booked), ...
    numel(unique(aircraft(booked))),nnz(done),nnz(onTime),nnz(urgent & onTime), ...
    nnz(status=="expired"),nnz(status=="pending"),nnz(status=="active"),nnz(~approved), ...
    nnz(booked & isnan(drop)),nnz(done)*3600/stop,mean(orders.Wait_s(booked)), ...
    sum(cost(booked))/1000,sum(queue(booked))/60,nnz(queue>1e-8),rejected, ...
    VariableNames=["Seed","Duration_s","Aircraft","Ports","Requests","Urgent","Launched", ...
    "AircraftUsed","Delivered","OnTime","UrgentOnTime","Expired","Pending","Active", ...
    "Rejected","Aborts","Throughput_h","MeanWait_s","Energy_kWh","Queue_min", ...
    "Queued","SeparationRejections"]);
assert(result.Delivered+result.Active+result.Expired+result.Pending+result.Rejected==n)
result.UrgentDelivered = nnz(urgent & done);
result.Unserved = n-result.Delivered;
result.PeakBooked = peak;
result.ReserveFailures = nnz(booked & cost>net.Battery.Capacity_Wh-net.Reserve);
result = [result audit];
result.Runtime_s = toc(clock);
end

function assertNoOverlap(id,start,finish)
periods = sortrows([id start finish],[1 2]);
assert(all(diff(periods(:,1))~=0 | periods(2:end,2)>=periods(1:end-1,3)), ...
    "UAV:Day:Overlap","Aircraft or charger booked twice.")
end

function audit = auditDay(net,o)
% Audit the accepted log independently of the dispatcher's blocked slots.
% Sweep launch times and compare every overlapping pair, even late returns.
[~,idx] = sort(o.Launch_s);
idx = idx(isfinite(o.Launch_s(idx)));
launch = o.Launch_s(idx);
land = o.Landing_s(idx);
route = o.Route(idx);
best = Inf;
at = NaN;
pair = [NaN NaN];
violations = 0;
for i = 1:numel(idx)
    j = i+1;
    while j<=numel(idx) && launch(j)<=land(i)
        k = 1+(launch(j)-launch(i))/net.Step;
        d = net.Gap(route(i),route(j),k);
        violations = violations+(d<10);
        if d<best
            best = d;
            at = launch(i)+net.When(route(i),route(j),k);
            pair = idx([i j]);
        end
        j = j+1;
    end
end
assert(best>=net.Margin,"UAV:Day:Conflict","Accepted flights violate the planning margin.")
% All catalog entries pass the 4 m map check before scheduling begins.
audit = table(nnz(~net.MapClear(route)),violations,best,at,pair(1),pair(2), ...
    VariableNames=["MapViolations","SeparationViolations","Minimum_m","Closest_s","Order1","Order2"]);
end
