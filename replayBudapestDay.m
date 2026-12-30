function trace = replayBudapestDay(net,result,orders)
%REPLAYBUDAPESTDAY Independently rebuild the closest two bookings.
% Run the detailed mission planner with the actual payloads and check the
% phase boundaries as well as a 10 Hz playback including closest approach.
rows = [result.Order1 result.Order2];
trace = table();
if any(isnan(rows))
    return
end
start = max(orders.Launch_s(rows));
finish = min(orders.Landing_s(rows));
t = unique([(start:0.1:finish)';result.Closest_s;finish]);
for i = 1:2
    o = orders(rows(i),:);
    s = net.Scenarios(o.Route);
    s.Payload_kg = o.Payload_kg;
    trip = runDeliveryMission(s,net.Validator,Battery=net.Battery);
    m = trip.Motion;
    p(i) = struct("Time",m.Time_s+o.Launch_s,"Position",m.PositionENU_m, ...
        "Velocity",m.VelocityENU_mps,"Acceleration",m.AccelerationENU_mps2); %#ok<AGROW>
    drop = trip.Events.Time_s(trip.Events.Event=="dropoff");
    assert(abs(trip.Energy.Used_Wh-o.Energy_Wh)<1e-8 && ...
        abs(drop+o.Launch_s-o.Dropoff_s)<1e-8 && abs(p(i).Time(end)-o.Landing_s)<1e-8, ...
        "UAV:Day:Replay","Energy or timing mismatch on order %d.",o.ID)
end
knots = vertcat(p.Time);
t = unique([t;knots(knots>=start & knots<=finish)]);
[x,v,a] = statesAt(p(1),t);
[y,w,b] = statesAt(p(2),t);
d = closestApproach(t,x-y,v-w,a-b);
distance = vecnorm(x-y,2,2);
assert(abs(d-result.Minimum_m)<1e-7 && abs(min(distance)-d)<1e-7, ...
    "UAV:Day:Replay","Detailed encounter disagrees with the booking audit.")
n = numel(t);
trace = table(repmat(result.Seed,n,1),t,repmat(orders.UAV(rows(1)),n,1),x, ...
    repmat(orders.UAV(rows(2)),n,1),y,distance, ...
    VariableNames=["Seed","Time_s","UAV1","Position1_m","UAV2","Position2_m","Distance_m"]);
end
