function flight = assembleFlight(profiles,delays,acceleration,turnRate,holdAt)
count = numel(profiles);
% On the shared time intervals each vehicle has constant acceleration.
knots = unique(vertcat(profiles.Time));
[x,v,a] = arrayfun(@(p) statesAt(p,knots),profiles,UniformOutput=false);
pairs = nchoosek(1:count,2);
minima = zeros(size(pairs,1),1);
closest = zeros(size(minima));
for j = 1:size(pairs,1)
    first = pairs(j,1);
    second = pairs(j,2);
    [minima(j),closest(j)] = closestApproach(knots,x{first}-x{second}, ...
        v{first}-v{second},a{first}-a{second});
end
flight.Profiles = profiles;
flight.Acceleration = acceleration;
flight.TurnRate = turnRate;
flight.Hold = holdAt;
flight.Delays = delays;
flight.ArrivalTimes = arrayfun(@(p) p.Time(end),profiles);
flight.Pairs = pairs;
flight.PairMinimum = minima;
flight.PairClosestTime = closest;
[flight.Minimum,index] = min(minima);
flight.ClosestTime = closest(index);
% Playback includes the exact minima even when they fall between frames.
flight.Time = unique([knots; closest; (0:0.1:knots(end))']);
flight.Positions = arrayfun(@(p) statesAt(p,flight.Time),profiles,UniformOutput=false);
flight.Separation = inf(size(flight.Time));
for j = 1:size(pairs,1)
    delta = flight.Positions{pairs(j,1)} - flight.Positions{pairs(j,2)};
    flight.Separation = min(flight.Separation,vecnorm(delta,2,2));
end
end
