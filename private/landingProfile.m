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
