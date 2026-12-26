function [trials,limitedFleet,robustFleet] = runTimingTrials(routes,delays,threshold,acceleration,turnRate,nominalSpeed)
%RUNTIMINGTRIALS Replay a fixed Budapest schedule with independent errors.
% One speed per UAV per trial, uniform within 1 m/s of nominal. All
% constrained schedules use the same draws as the constant-speed baseline.
arguments
    routes (1,3) cell
    delays (1,3) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    threshold (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    acceleration (1,1) double {mustBeReal,mustBeFinite,mustBePositive} = 2
    turnRate (1,1) double {mustBeReal,mustBeFinite,mustBePositive} = 60
    nominalSpeed (1,1) double {mustBeReal,mustBeFinite,mustBeGreaterThan(nominalSpeed,1)} = 8
end
% Choose both schedules before drawing any trials. Only the uncertainty
% bounds are known to the robust scheduler.
jitter = 1;
speedError = 1;
limitedFleet = scheduleThreeUAVs(routes,nominalSpeed,threshold,15, ...
    Acceleration=acceleration,TurnRate=turnRate);
robustFleet = scheduleThreeUAVs(routes,nominalSpeed,threshold,15, ...
    Acceleration=acceleration,TurnRate=turnRate,DepartureError=jitter,SpeedError=speedError);
n = 100;
stream = RandStream('mt19937ar','Seed',42);
errors = jitter*(2*rand(stream,n,3)-1);
speeds = nominalSpeed-speedError+2*speedError*rand(stream,n,3);
% Start the clock at the first actual launch. Clipping early launches to
% zero would distort the relative timing when two UAVs start together.
departures = alignDepartures(delays,errors);
trials = table((1:n)',errors,speeds,departures, ...
    VariableNames=["Trial","Error_s","Speed_mps","Departure_s"]);
% Finish the linear baseline before replaying exactly the same draws.
linear = @(d,s) evaluateFlightSchedule(routes,d,s,threshold);
limited = @(d,s) evaluateConstrainedSchedule(routes,d,s,acceleration,turnRate);
trials = [trials, measure(linear,departures,speeds,threshold,"Linear"), ...
    measure(limited,departures,speeds,threshold,"Limited")];
limitedFleet.Original = limited(delays,nominalSpeed);
if ~isempty(limitedFleet.After)
    trials.RetimedDeparture_s = alignDepartures(limitedFleet.After.Delays,errors);
    trials = [trials, measure(limited,trials.RetimedDeparture_s,speeds,threshold,"Retimed")];
end
if ~isempty(robustFleet.After)
    trials.RobustDeparture_s = alignDepartures(robustFleet.After.Delays,errors);
    trials = [trials, measure(limited,trials.RobustDeparture_s,speeds,threshold,"Robust")];
end
end

function departures = alignDepartures(delays,errors)
departures = delays+errors;
departures = departures-min(departures,[],2);
end

function metrics = measure(evaluate,departures,speeds,threshold,label)
n = size(departures,1);
minimum = zeros(n,1);
finish = zeros(n,1);
pair = zeros(n,2);
for k = 1:n
    flight = evaluate(departures(k,:),speeds(k,:));
    [minimum(k),idx] = min(flight.PairMinimum);
    pair(k,:) = flight.Pairs(idx,:);
    finish(k) = max(flight.ArrivalTimes);
end
metrics = table(minimum,pair,finish,minimum < threshold, ...
    VariableNames=label+["Min_m","Pair","Finish_s","Violation"]);
end
