function out = spliceStop(p,command,x,v,brake,route,wait,accel,turnRate)
% Preserve all earlier polynomial phases. Insert a braking ramp from the
% instantaneous velocity, a stationary turn and a new rest-to-rest profile.
stopTime = command+brake;
out = p;
keep = p.Time<command;
prior = p.WaypointDeparture<command;
arrival = stopTime;
ready = stopTime;
heading = v;
if brake==0
    % Finish any turn already under way before turning to a new heading.
    index = find(p.WaypointDeparture>=command,1);
    arrival = p.WaypointArrival(index);
    ready = p.WaypointDeparture(index);
    [~,~,heading] = statesAt(p,ready);
end
if size(route,1)==1
    % A recovery site can coincide with the stop. End in a hover.
    depart = ready+wait;
    tail = struct("Time",0,"Position",route,"Velocity",zeros(1,3), ...
        "Acceleration",zeros(1,3),"WaypointArrival",0,"WaypointDeparture",0);
else
    direction = route(2,:)-route(1,:);
    turn = atan2d(norm(cross(heading,direction)),dot(heading,direction))/turnRate;
    depart = ready+turn+wait;
    tail = buildMotionProfile(route,0,p.SpeedCap,accel,turnRate,0,0);
end
t = zeros(0,1);
position = zeros(0,3);
velocity = position;
acceleration = position;
if brake>0
    t = command;
    position = x;
    velocity = v;
    acceleration = -v/brake;
end
if depart>stopTime
    t(end+1,1) = stopTime;
    position(end+1,:) = route(1,:);
    velocity(end+1,:) = 0;
    acceleration(end+1,:) = 0;
end
out.Time = [p.Time(keep); t; depart+tail.Time];
out.Position = [p.Position(keep,:); position; tail.Position];
out.Velocity = [p.Velocity(keep,:); velocity; tail.Velocity];
out.Acceleration = [p.Acceleration(keep,:); acceleration; tail.Acceleration];
out.WaypointArrival = [p.WaypointArrival(prior); arrival; depart+tail.WaypointArrival(2:end)];
out.WaypointDeparture = [p.WaypointDeparture(prior); depart+tail.WaypointDeparture];
end
