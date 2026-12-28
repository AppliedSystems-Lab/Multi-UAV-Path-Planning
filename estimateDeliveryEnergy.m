function energy = estimateDeliveryEnergy(motion,battery)
%ESTIMATEDELIVERYENERGY Integrate power over the intervals of trip.Motion.
% The last row is a boundary only. Demand includes any energy shortfall
% so a planner can price the whole route even for an undersized battery.
arguments
    motion table
    battery (1,1) struct = deliveryBattery()
end
validateattributes(battery.Capacity_Wh,{'double'},{'scalar','finite','positive','real'});
validateattributes(battery.MaxPayload_kg,{'double'},{'scalar','finite','nonnegative','real'});
validateattributes(battery.Payload_W_per_kg,{'double'},{'scalar','finite','nonnegative','real'});
defaults = deliveryBattery();
names = string(fieldnames(defaults.Power_W));
power = zeros(size(names));
for i = 1:numel(names)
    watts = battery.Power_W.(names(i));
    validateattributes(watts,{'double'},{'scalar','finite','nonnegative','real'});
    power(i) = watts;
end

t = motion.Time_s;
mass = motion.Payload_kg;
validateattributes(t,{'double'},{'column','nonempty','real','finite','nonnegative','increasing'});
validateattributes(mass,{'double'},{'column','real','finite','nonnegative'});
if any(mass>battery.MaxPayload_kg)
    error("UAV:Energy:Payload","Payload exceeds the %.2f kg limit.",battery.MaxPayload_kg)
end
% Keep the interval vectors 0-by-1 for an interruption at t = 0.
phase = motion.Phase(1:end-1,1);
phase(ismember(phase,["pickup","dropoff","hold"])) = "hover";
phase(phase=="approach") = "descent";
[known,idx] = ismember(phase,names);
if ~all(known)
    error("UAV:Energy:Phase","No power defined for motion phase %s.",phase(find(~known,1)))
end

dt = diff(t,1,1);
watts = power(idx,1)+battery.Payload_W_per_kg*mass(1:end-1,1);
wh = watts.*dt/3600;
used = [0;cumsum(wh)];
balance = battery.Capacity_Wh-used;
remaining = max(0,balance);
energy.Used_Wh = used(end);
energy.Remaining_Wh = remaining(end);
energy.Shortfall_Wh = max(0,-balance(end));
energy.Trace = table(t,[watts;0],used,remaining, ...
    VariableNames=["Time_s","Power_W","Used_Wh","Remaining_Wh"]);
energy.ByPhase = table(names,accumarray(idx,dt,size(names)),accumarray(idx,wh,size(names)), ...
    VariableNames=["Phase","Duration_s","Used_Wh"]);
end
