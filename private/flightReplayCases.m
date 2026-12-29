function cases = flightReplayCases()
% One local ENU mission. All phase boundaries lie on the 10 Hz clock.
original = buildMotionProfile([0 0 0;0 0 12;120 0 12],0,[2;8],2,60,2,0.5);
c.Alert = 15.5;
c.Command = c.Alert+0.5;
[x,v] = statesAt(original,c.Command);
brake = norm(v)/2;
stop = x+0.5*brake*v;
p = spliceStop(original,c.Command,x,v,brake,[stop;56 40 12;96 40 12],3.5,2,60);
c.Depart = p.WaypointDeparture(3);
c.Step = 0.1;
c.Time = (0:c.Step:p.Time(end)+5)';
[c.X,c.V,c.A] = statesAt(p,c.Time);
c.Phase = repmat("hover",size(c.Time));
c.Phase(c.Time<p.WaypointArrival(2)) = "climb";
for j = 2:4
    moving = c.Time>=p.WaypointDeparture(j) & c.Time<p.WaypointArrival(j+1);
    turning = c.Time>=p.WaypointArrival(j) & c.Time<p.WaypointArrival(j)+1.5;
    c.Phase(moving) = "cruise";
    c.Phase(turning) = "turn";
end

c.Wind = zeros(size(c.X));
c.DryMass = 3;
c.Tau = 0.2;
c.Payload = 0;
c.Force = 36; % Net control force per axis, after trim (N).
c.Name = "Empty";
cases = c;
c.Name = "Loaded";
c.Payload = 1.5;
cases(2) = c;
c.Name = "Gust";
c.Wind(c.Time>=15 & c.Time<19,2) = 8;
cases(3) = c;
c.Name = "Limited";
c.Force = 8.1;
cases(4) = c;
end
