function [plan,base] = dispatchDelivery(s,sv,options)
%DISPATCHDELIVERY Check a round trip and react to a required route change.
% DetourEN_m replaces the loaded leg at the stop above pickup. Measured_Wh
% optionally updates the charge at the first detour stop, before turning.
% Sites lists authorized ENU landing pads in priority order.
% The optional second output is the original mission before any diversion.
arguments
    s (1,1) struct
    sv (1,1) validatorOccupancyMap3D
    options.Battery (1,1) struct = deliveryBattery()
    options.CruiseSpeed (1,1) double {mustBePositive,mustBeFinite} = 8
    options.Initial_Wh (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    options.Reserve_Wh (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    options.Hold_s (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative} = 0
    options.DetourEN_m (:,2) double {mustBeReal,mustBeFinite} = zeros(0,2)
    options.Measured_Wh (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    options.Sites (:,3) double {mustBeReal,mustBeFinite} = [s.Pickup_m;s.Depot_m]
end
b = options.Battery;
base = [];
if ~isfield(options,"Initial_Wh")
    options.Initial_Wh = b.Capacity_Wh;
end
if ~isfield(options,"Reserve_Wh")
    options.Reserve_Wh = 0.2*b.Capacity_Wh;
end
initial = options.Initial_Wh;
reserve = options.Reserve_Wh;
measured = isfield(options,"Measured_Wh");
if initial>b.Capacity_Wh || reserve>b.Capacity_Wh || (measured && options.Measured_Wh>b.Capacity_Wh)
    error("UAV:Dispatch:Capacity","Charge and reserve cannot exceed battery capacity.")
end
if measured && isempty(options.DetourEN_m)
    error("UAV:Dispatch:Reading","A waypoint reading requires a detour stop.")
end
tol = 16*eps(b.Capacity_Wh);
checks = table('Size',[0 7],'VariableTypes',["string","double","double","double","double","logical","string"], ...
    'VariableNames',["Stage","Time_s","Available_Wh","Demand_Wh","Margin_Wh","Approved","Reason"]);
plan = struct("Outcome","rejected","Reason","","Dispatched",false,"Delivered",false, ...
    "Dropoff_s",NaN, ...
    "Initial_Wh",initial,"Reserve_Wh",reserve,"Remaining_Wh",initial,"ReserveViolation",false, ...
    "SiteIndex",0,"Checks",checks,"Motion",table(),"Trace",table());
now = 0;
available = initial;
correction = 0;
readingTime = Inf;
if s.Payload_kg>b.MaxPayload_kg
    check("dispatch",NaN,"overweight");
    plan.Reason = "overweight";
    return
end
args = {'Battery',b,'Hold_s',options.Hold_s,'CruiseSpeed',options.CruiseSpeed};
try
    [base,settings] = runDeliveryMission(s,sv,args{:});
catch err
    if ~isBlocked(err)
        rethrow(err)
    end
    check("dispatch",NaN,"blocked route");
    plan.Reason = "blocked route";
    return
end
if ~check("dispatch",base.Energy.Used_Wh,"")
    plan.Outcome = "deferred";
    plan.Reason = "undercharged";
    return
end
plan.Dispatched = true;
if isempty(options.DetourEN_m)
    plan.Dropoff_s = base.Events.Time_s(base.Events.Event=="dropoff");
    finish(base.Motion,"delivered","round trip complete")
    return
end

% Decide at rest, before paying for the turn onto the new heading.
m = base.Motion;
pickup = base.Events.Time_s(base.Events.Event=="pickup");
i = find(m.Time_s>=pickup & m.PositionENU_m(:,3)==s.CruiseUp_m,1);
now = m.Time_s(i);
spent = base.Energy.Trace.Used_Wh(i);
available = initial-spent;
try
    revised = runDeliveryMission(s,sv,args{:},ViaEN_m=options.DetourEN_m);
catch err
    if ~isBlocked(err)
        rethrow(err)
    end
    check("detour",NaN,"blocked route");
    divert()
    return
end
if ~check("detour",revised.Energy.Used_Wh-spent,"")
    divert()
    return
end
m = revised.Motion;
if measured
    now = revised.Events.Time_s(find(revised.Events.Event=="via",1));
    i = find(m.Time_s==now,1);
    spent = revised.Energy.Trace.Used_Wh(i);
    % A low reading corrects only the remaining flight. Never restore
    % charge on the strength of a higher reading.
    correction = max(0,initial-spent-options.Measured_Wh);
    readingTime = now;
    available = initial-spent-correction;
    if ~check("waypoint",revised.Energy.Used_Wh-spent,"")
        divert()
        return
    end
end
plan.Dropoff_s = revised.Events.Time_s(revised.Events.Event=="dropoff");
finish(m,"delivered","detour complete")

    function ok = check(stage,demand,reason)
        margin = available-demand-reserve;
        ok = reason=="" && margin>=-tol;
        if reason=="" && ~ok
            reason = "insufficient energy for reserve";
        end
        plan.Checks(end+1,:) = {stage,now,available,demand,margin,ok,reason};
    end

    function divert()
        % Follow the recovery policy's site priority. A rejected candidate
        % never consumes energy or changes the prefix already flown.
        prefix = m(1:i-1,:);
        for j = 1:size(options.Sites,1)
            stage = "fallback "+j;
            tail = landingProfile(m,i,options.Sites(j,:),sv,settings);
            if isempty(tail)
                check(stage,NaN,"blocked landing route");
                continue
            end
            cost = estimateDeliveryEnergy(tail,b);
            if check(stage,cost.Used_Wh,"")
                plan.SiteIndex = j;
                finish([prefix;tail],"aborted","landed at "+stage)
                return
            end
        end
        stopped = m(1:i,:);
        stopped.Phase(end) = "unresolved";
        stopped.AccelerationENU_mps2(end,:) = 0;
        finish(stopped,"unresolved","no reachable fallback")
    end

    function finish(motion,outcome,reason)
        energy = estimateDeliveryEnergy(motion,b);
        trace = energy.Trace;
        trace.Correction_Wh = correction*(trace.Time_s>=readingTime);
        trace.Remaining_Wh = initial-trace.Used_Wh-trace.Correction_Wh;
        plan.Motion = motion;
        plan.Trace = trace;
        plan.Outcome = outcome;
        plan.Reason = reason;
        plan.Delivered = outcome=="delivered";
        plan.Remaining_Wh = trace.Remaining_Wh(end);
        plan.ReserveViolation = any(trace.Remaining_Wh<reserve-tol);
    end
end

function blocked = isBlocked(err)
blocked = ismember(string(err.identifier),["UAV:Tracking:NoRoute","UAV:Tracking:Route", ...
    "UAV:Delivery:Site","UAV:Delivery:Altitude","UAV:Delivery:Route", ...
    "UAV:PathValidation:InvalidMotion","UAV:PathValidation:InvalidState"]);
end

function tail = landingProfile(m,i,site,sv,settings)
% Keep the parcel aboard through the turn, cruise and final descent.
tail = table();
start = m.PositionENU_m(i,:);
if site(3)>=start(3)
    return
end
route = [start;site(1:2) start(3);site];
caps = [settings.CruiseSpeed;settings.VerticalSpeed];
if isequal(start(1:2),site(1:2))
    route(2,:) = [];
    caps(1) = [];
end
if ~corridorClear(route,sv,settings.Margin)
    return
end
incoming = start-m.PositionENU_m(i-1,:);
outgoing = route(2,:)-start;
turn = atan2d(norm(cross(incoming,outgoing)),dot(incoming,outgoing))/settings.TurnRate;
p = buildMotionProfile(route,turn,caps,settings.Acceleration,settings.TurnRate,0,0);
phase = repmat("turn",size(p.Time));
phase(p.Time>=turn & p.Time<p.WaypointArrival(2)) = "cruise";
phase(p.Time>=p.WaypointDeparture(end-1)) = "landing";
phase(end) = "landed";
tail = table(m.Time_s(i)+p.Time,phase,p.Position,p.Velocity,p.Acceleration, ...
    repmat(m.Payload_kg(i),size(p.Time)),VariableNames=m.Properties.VariableNames);
end
