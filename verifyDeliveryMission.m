function [trip,sv] = verifyDeliveryMission()
%VERIFYDELIVERYMISSION Exercise the Budapest fixture without user input.
figures = findall(groot,"Type","figure");
[s,sv] = budapestDeliveryScenario();
trip = runDeliveryMission(s,sv);
repeat = runDeliveryMission(s,sv);
assert(isequal(trip.Events,repeat.Events) && isequal(trip.Motion,repeat.Motion))
assert(trip.Delivered && trip.Completed && trip.Events.Event(end)=="landed")
assert(norm(trip.Motion.PositionENU_m(end,:)-s.Depot_m)<1e-8)
assert(norm(trip.Motion.VelocityENU_mps(end,:))<1e-8)

e = trip.Events;
pickup = e.Time_s(e.Event=="pickup");
drop = e.Time_s(e.Event=="dropoff");
assert(isscalar(pickup) && isscalar(drop) && pickup<drop)
assert(all(e.Payload_kg==s.Payload_kg*(e.Time_s>=pickup & e.Time_s<drop)))
before = runDeliveryMission(s,sv,InterruptAt_s=drop-0.01);
after = runDeliveryMission(s,sv,InterruptAt_s=drop+0.01);
assert(~before.Delivered && ~before.Completed && before.Events.ParcelState(end)=="onboard")
assert(after.Delivered && ~after.Completed && after.Events.ParcelState(end)=="delivered")

invalid = s;
invalid.Destination_m(1) = sv.StateSpace.StateBounds(1,2)+1;
try
    runDeliveryMission(invalid,sv);
    error("UAV:Delivery:AcceptedInvalid","An out-of-bounds destination was accepted.")
catch err
    if err.identifier~="UAV:Delivery:Site"
        rethrow(err)
    end
end
assert(isequal(figures,findall(groot,"Type","figure")),"Mission altered the open figures.")
fprintf("Two matching runs | %.2f m | pickup %.2f s | drop-off %.2f s | landed %.2f s\n", ...
    trip.Distance_m,pickup,drop,trip.Duration_s);
end
