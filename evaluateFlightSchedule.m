function flight = evaluateFlightSchedule(routes,delays,speed,threshold)
%EVALUATEFLIGHTSCHEDULE Check linear ENU legs and endpoint holds on one clock.
% Each row of Pairs identifies the vehicles for the corresponding metrics.
% Speed may be shared or set independently for each UAV.
arguments
    routes (1,:) cell
    delays (1,:) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    speed (1,:) double {mustBeReal,mustBeFinite,mustBePositive}
    threshold (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
end
count = numel(routes);
if count < 2 || numel(delays) ~= count
    error("UAV:Schedule:Inputs","Provide at least two routes and one delay per vehicle.")
end
if isscalar(speed)
    speed = repmat(speed,1,count);
elseif numel(speed) ~= count
    error("UAV:Schedule:Speed","Provide one speed or one per vehicle.")
end
times = cell(1,count);
for k = 1:count
    validateattributes(routes{k},{'double'},{'real','finite','2d','ncols',3});
    lengths = vecnorm(diff(routes{k},1,1),2,2);
    if isempty(lengths) || any(lengths == 0)
        error("UAV:Crossing:ZeroLength","Each route needs distinct consecutive waypoints.")
    end
    times{k} = delays(k) + [0; cumsum(lengths/speed(k))];
end
% Between consecutive events every pair has constant relative velocity.
knots = unique([0; vertcat(times{:})]);
points = cell(1,count);
for k = 1:count
    query = max(delays(k),min(knots,times{k}(end)));
    points{k} = interp1(times{k},routes{k},query);
end
pairs = nchoosek(1:count,2);
nPairs = size(pairs,1);
minima = zeros(nPairs,1);
closest = zeros(nPairs,1);
durations = zeros(nPairs,1);
for j = 1:nPairs
    delta = points{pairs(j,1)} - points{pairs(j,2)};
    [minima(j),closest(j),durations(j)] = measureConflict(knots,delta,threshold);
end

flight.Delays = delays;
flight.ArrivalTimes = cellfun(@(t) t(end),times);
flight.Pairs = pairs;
flight.PairMinimum = minima;
flight.PairClosestTime = closest;
flight.ConflictDuration = durations;
[flight.Minimum,index] = min(minima);
flight.ClosestTime = closest(index);
% Sampling is for playback only. Include every turn and pairwise minimum.
flight.Time = unique([knots; closest; (0:0.1:knots(end))']);
flight.Positions = cellfun(@(p) interp1(knots,p,flight.Time),points,UniformOutput=false);
separation = zeros(numel(flight.Time),nPairs);
for j = 1:nPairs
    separation(:,j) = vecnorm(flight.Positions{pairs(j,1)} - flight.Positions{pairs(j,2)},2,2);
end
flight.Separation = min(separation,[],2);
if count == 2
    % Preserve the public fields of the original crossing experiment.
    flight.Delay = delays(2);
    flight.Position1 = flight.Positions{1};
    flight.Position2 = flight.Positions{2};
end
end

function [minimum,closestTime,duration] = measureConflict(knots,delta,threshold)
% On each interval the relative position is r + u*step, 0 <= u <= 1.
r = delta(1:end-1,:);
step = diff(delta,1,1);
stepSquared = sum(step.^2,2);
moving = stepSquared > 0;
projection = zeros(size(stepSquared));
projection(moving) = -sum(r(moving,:).*step(moving,:),2)./stepSquared(moving);
fraction = min(1,max(0,projection));
distance = vecnorm(r + fraction.*step,2,2);
[minimum,index] = min(distance);
dt = diff(knots);
closestTime = knots(index) + fraction(index)*dt(index);

% Intersect the line with the separation sphere and clip to the interval.
% Identical velocities keep their initial separation for the full interval.
inside = distance < threshold;
duration = sum(dt(inside & ~moving));
active = inside & moving;
if ~any(active)
    return
end
center = projection(active);
offset = r(active,:) + center.*step(active,:);
halfWidth = sqrt(max(0,threshold^2-sum(offset.^2,2))./stepSquared(active));
span = min(1,center+halfWidth) - max(0,center-halfWidth);
duration = duration + sum(dt(active).*max(0,span));
end
