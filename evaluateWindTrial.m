function [trial,errors] = evaluateWindTrial(flight,seed,options)
%EVALUATEWINDTRIAL Replay a constrained flight with synthetic disturbances.
% Wind and position sensing errors drive a linear feedback model. The two
% responses can be added exactly, keeping all three comparisons matched.
% Optional second output holds continuous offset profiles for obstacle checks.
arguments
    flight (1,1) struct
    seed (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite}
    options.MaxWind (1,1) double {mustBeNonnegative,mustBeFinite} = 5
    options.GustStd (1,1) double {mustBeNonnegative,mustBeFinite} = 1
    options.BiasStd (1,1) double {mustBeNonnegative,mustBeFinite} = 0.5
    options.SampleStep (1,1) double {mustBePositive,mustBeFinite} = 0.01
    options.ReferenceDurations (1,:) double {mustBeNonnegative,mustBeFinite} = []
end
stream = RandStream('mt19937ar','Seed',seed);
heading = 2*pi*rand(stream);
trial.Wind_mps = options.MaxWind*rand(stream)*[cos(heading) sin(heading) 0];
finish = max(flight.ArrivalTimes);
profiles = flight.Profiles;
% The original random matrices depend on each flight's duration. Draw
% those same matrices in UAV order even if the revised route is shorter.
durations = options.ReferenceDurations;
if isempty(durations)
    durations = finish-flight.Delays;
elseif numel(durations) ~= numel(profiles)
    error("UAV:Wind:Durations","Provide a reference duration for each UAV.")
end
tail = RandStream('mt19937ar','Seed',mod(seed+2^31,2^32));
responses = cell(size(profiles));
for k = 1:numel(profiles)
    responses{k} = response(stream,tail,durations(k),flight.Delays(k),finish, ...
        trial.Wind_mps,options.GustStd,options.BiasStd);
end
errors = [responses{:}];

% Split at both controller updates and reference phase changes. Within
% each resulting interval the reference and the offset are quadratic.
knots = unique([vertcat(profiles.Time); vertcat(errors.Time)]);
[x,v,a] = arrayfun(@(p) statesAt(p,knots),profiles,UniformOutput=false);
[dx,dv,da] = arrayfun(@(p) statesAt(p,knots),errors,UniformOutput=false);
trial.Pairs = flight.Pairs;
for model = ["Wind","Tracking","Combined"]
    minimum = zeros(size(flight.Pairs,1),1);
    closest = zeros(size(minimum));
    for j = 1:numel(minimum)
        i1 = flight.Pairs(j,1);
        i2 = flight.Pairs(j,2);
        [minimum(j),closest(j)] = closestApproach(knots, ...
            x{i1}-x{i2}+offset(dx{i1}-dx{i2},model), ...
            v{i1}-v{i2}+offset(dv{i1}-dv{i2},model), ...
            a{i1}-a{i2}+offset(da{i1}-da{i2},model));
    end
    [trial.(model).Minimum,index] = min(minimum);
    trial.(model).Pair = flight.Pairs(index,:);
    trial.(model).ClosestTime = closest(index);
end

% The regular grid is only for tracking statistics and map samples.
trial.Time = (0:options.SampleStep:finish)';
trial.Time = unique([trial.Time; finish]);
for k = 1:numel(profiles)
    trial.Reference{k} = statesAt(profiles(k),trial.Time);
    drift = statesAt(errors(k),trial.Time);
    for model = ["Wind","Tracking","Combined"]
        trial.(model).Positions{k} = trial.Reference{k}+offset(drift,model);
    end
    trial.Error_m(:,k) = vecnorm(offset(drift,"Combined"),2,2);
end
end

function delta = offset(values,model)
switch model
    case "Wind"
        delta = values(:,1:3);
    case "Tracking"
        delta = values(:,4:6);
    case "Combined"
        delta = values(:,1:3)+values(:,4:6);
end
end

function p = response(stream,tail,duration,launch,finish,wind,gustStd,biasStd)
% No drift before release. After reaching its destination the UAV keeps
% tracking the hover position until the last scheduled arrival.
step = 0.1;
t = (launch:step:finish)';
n = numel(t);
count = numel(0:step:duration);
gust = correlated(stream,tail,count,n,2,step,2)*gustStd;
bias = correlated(stream,tail,count,n,3,step,3)*biasStd;
% e'' = 0.6*(wind - e') - 1.4*e' - 2*(e + sensor bias).
% The acceleration correction is held constant between updates.
forcing = [0.6*(wind+[gust zeros(n,1)]) -2*bias];
x = zeros(n,6);
v = zeros(n,6);
a = zeros(n,6);
for i = 1:n
    a(i,:) = forcing(i,:)-2*v(i,:)-2*x(i,:);
    if i < n
        h = t(i+1)-t(i);
        x(i+1,:) = x(i,:)+h*(v(i,:)+0.5*h*a(i,:));
        v(i+1,:) = v(i,:)+h*a(i,:);
    end
end
if launch > 0
    t = [0; t];
    x = [zeros(1,6); x];
    v = [zeros(1,6); v];
    a = [zeros(1,6); a];
end
p = struct("Time",t,"Position",x,"Velocity",v,"Acceleration",a);
end

function y = correlated(stream,tail,count,n,axes,step,tau)
% Stationary unit-variance Gaussian process with exponential correlation.
rho = exp(-step/tau);
z = randn(stream,count,axes);
if n > count
    % Extend longer runs without shifting any later baseline draws.
    z = [z; randn(tail,n-count,axes)];
else
    z = z(1:n,:);
end
z(2:end,:) = sqrt(1-rho^2)*z(2:end,:);
y = filter(1,[1 -rho],z,[],1);
end
