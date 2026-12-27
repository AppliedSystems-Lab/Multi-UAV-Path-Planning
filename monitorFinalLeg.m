function events = monitorFinalLeg(flight,k,reports,decisionTime,threshold,margin)
%MONITORFINALLEG Observe one committed trajectory without changing it.
% Include the gap between the last decision and departure. Forecast from
% the current reference state, with a tracking margin and no future errors.
arguments
    flight (1,1) struct
    k (1,1) double {mustBeInteger,mustBePositive}
    reports table
    decisionTime (1,1) double {mustBeFinite,mustBeNonnegative}
    threshold (1,1) double {mustBeFinite,mustBePositive}
    margin (1,1) double {mustBeFinite,mustBeNonnegative}
end
profile = flight.Profiles(k);
finish = flight.ArrivalTimes(k);
remaining = struct("Profiles",profile,"ArrivalTimes",finish);
reports = sortrows(reports,["Received_s","Sample_s"]);
times = unique(reports.Received_s(reports.Received_s>decisionTime & reports.Received_s<=finish));
n = numel(times);
sample = zeros(n,1);
distance = zeros(n,1);
closest = zeros(n,1);
brake = zeros(n,1);
for i = 1:n
    now = times(i);
    [estimate,indices] = forecastObstacle(reports,now);
    sample(i) = reports.Sample_s(indices(end));
    prediction = movingSeparation(remaining,estimate);
    distance(i) = prediction.Minimum;
    closest(i) = prediction.Time;
    [~,velocity] = statesAt(profile,now);
    brake(i) = norm(velocity)/flight.Acceleration;
end
% Lead time is measured to predicted closest approach. It is not a
% guarantee that a stop would avoid entry into the protected region.
lead = closest-times;
reason = repmat("clear",n,1);
reason(distance<threshold+margin) = "tracking margin";
reason(distance<threshold) = "clearance";
alert = reason~="clear";
events = table(sample,times,distance,closest,lead,brake,lead-brake,alert,reason, ...
    VariableNames=["Sample_s","Received_s","PredictedMin_m","PredictedClosest_s", ...
    "Lead_s","Brake_s","BrakeSlack_s","Alert","Reason"]);
end
