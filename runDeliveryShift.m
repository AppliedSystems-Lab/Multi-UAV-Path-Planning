function shift = runDeliveryShift(s,sv,requests,sites,homes,options)
%RUNDELIVERYSHIFT Dispatch released orders from three separate ENU pads.
% Urgent first, then deadline, arrival and ID. Among idle feasible UAVs
% choose the earliest drop-off, breaking ties by row in homes.
arguments
    s (1,1) struct
    sv (1,1) validatorOccupancyMap3D
    requests table
    sites table
    homes (3,3) double {mustBeFinite,mustBeReal}
    options.Duration_s (1,1) double {mustBePositive,mustBeFinite} = 1800
    options.Battery (1,1) struct = deliveryBattery()
    options.Initial_Wh (3,1) double {mustBeNonnegative,mustBeFinite}
    options.Reserve_Wh (1,1) double {mustBeNonnegative,mustBeFinite}
end
stop = options.Duration_s;
b = options.Battery;
if ~isfield(options,"Initial_Wh")
    options.Initial_Wh = repmat(b.Capacity_Wh,3,1);
end
if ~isfield(options,"Reserve_Wh")
    options.Reserve_Wh = 0.2*b.Capacity_Wh;
end
charge = options.Initial_Wh;
reserve = options.Reserve_Wh;
if any(charge>b.Capacity_Wh) || reserve>b.Capacity_Wh
    error("UAV:Shift:Charge","Charge and reserve cannot exceed capacity.")
end
% Allow 4 m drift toward each other on top of the 10 m minimum.
required = 10+2*4;
for k = 1:3
    if ~corridorClear(homes(k,:),sv,4) || any(vecnorm(homes(1:k-1,:)-homes(k,:),2,2)<required)
        error("UAV:Shift:Homes","Home pads must be mapped and at least %.0f m apart.",required)
    end
    profiles(k) = struct("Time",0,"Position",homes(k,:),"Velocity",zeros(1,3), ...
        "Acceleration",zeros(1,3)); %#ok<AGROW>
end
[release,rejected] = deliveryRequestStream(requests,sites,sv);
arrivals = unique(requests.Arrival_s);
available = zeros(3,1);
busy = zeros(3,1);
finalCharge = charge;
cache = cell(height(requests),3);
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
    pending = find(orders.Status=="pending");
    [~,rank] = sortrows(orders(pending,:),["Priority","Deadline_s","Arrival_s","RequestID"], ...
        ["descend","ascend","ascend","ascend"]);
    retry = Inf;
    for row = pending(rank)'
        order = orders(row,:);
        times = inf(3,1);
        decision = repmat("busy",3,1);
        for k = find(available<=now)'
            % Geometry and energy stay fixed across separation retries.
            % Recheck the reserve if this aircraft flew another mission.
            p = cache{row,k};
            if isempty(p) || p.Initial_Wh~=charge(k)
                trip = s;
                trip.Depot_m = homes(k,:);
                trip.Pickup_m = order.Pickup_m;
                trip.Destination_m = order.Destination_m;
                trip.Payload_kg = order.Payload_kg;
                p = dispatchDelivery(trip,sv,Battery=b,Initial_Wh=charge(k),Reserve_Wh=reserve);
                cache{row,k} = p;
            end
            if ~p.Dispatched
                decision(k) = p.Reason;
                continue
            end
            candidate.Profiles = profiles;
            candidate.Profiles(k) = appendTrip(profiles(k),p.Motion,now);
            if ~peersClear(candidate,k,now,required)
                decision(k) = "separation";
                continue
            end
            times(k) = now+p.Dropoff_s;
            decision(k) = "not selected";
        end
        [drop,k] = min(times);
        if isfinite(drop)
            p = cache{row,k};
            decision(k) = "assigned";
            profiles(k) = appendTrip(profiles(k),p.Motion,now);
            available(k) = profiles(k).Time(end);
            busy(k) = busy(k)+min(stop,available(k))-now;
            % Commit the entire return, but report only energy used by stop.
            charge(k) = p.Remaining_Wh;
            finalCharge(k) = interp1(p.Trace.Time_s,p.Trace.Remaining_Wh, ...
                min(stop-now,p.Trace.Time_s(end)));
            orders.UAV(row) = k;
            orders.Launch_s(row) = now;
            orders.Dropoff_s(row) = drop;
            orders.Landing_s(row) = available(k);
            orders.ReturnCharge_Wh(row) = charge(k);
            orders.Status(row) = "active";
            orders.Reason(row) = "";
        else
            orders.Reason(row) = strjoin(unique(decision),", ");
            if order.Payload_kg>b.MaxPayload_kg
                orders.Status(row) = "failed";
                orders.Reason(row) = "overweight";
            elseif any(decision=="separation")
                retry = now+5;
            elseif ~any(decision=="busy")
                orders.Status(row) = "failed";
            end
        end
        times(~isfinite(times)) = NaN;
        attempts(end+1:end+3,:) = table(repmat(now,3,1),repmat(order.RequestID,3,1), ...
            (1:3)',times,decision,VariableNames=attempts.Properties.VariableNames);
    end
    % The simulator advances the clock. Only release() exposes order data.
    now = min([stop;retry;arrivals(arrivals>now);available(available>now); ...
        orders.Deadline_s(orders.Status=="pending")]);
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
summary.Utilization = sum(busy)/(3*stop);
% Audit all accepted profiles together, including parked periods and
% committed returns beyond the reporting cutoff.
[minima,closest,pairs] = profileMinima(profiles);
assert(all(minima>=required),"UAV:Shift:Separation","Shift violates the separation margin.")
shift.Orders = removevars(orders,["Pickup_m","Destination_m"]);
shift.Attempts = attempts;
shift.Aircraft = table((1:3)',homes,options.Initial_Wh,finalCharge,busy,busy/stop, ...
    VariableNames=["UAV","Home_m","Initial_Wh","Remaining_Wh","Busy_s","Utilization"]);
shift.Summary = summary;
shift.Duration_s = stop;
shift.Reserve_Wh = reserve;
shift.Separation = table(pairs(:,1),pairs(:,2),minima,closest, ...
    VariableNames=["UAV1","UAV2","Minimum_m","ClosestTime_s"]);
shift.Minimum_m = min(minima);
shift.Required_m = required;
shift.Profiles = profiles;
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
