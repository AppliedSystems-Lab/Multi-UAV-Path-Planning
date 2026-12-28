function [obstacleMin,peerMin] = denseFlightMinima(flight,seed,durations,truth)
%DENSEFLIGHTMINIMA Sample flown positions at 1 ms without using the
% continuous closest-approach solver for either separation measurement.
actual = evaluateWindTrial(flight,seed,ReferenceDurations=durations,SampleStep=0.001);
valid = actual.Time>=truth(1).StartTime;
times = actual.Time(valid);
starts = [truth.StartTime];
segment = discretize(times,[starts Inf]);
positions = vertcat(truth.Position);
velocities = vertcat(truth.Velocity);
obstacle = positions(segment,:)+(times-reshape(starts(segment),[],1)).*velocities(segment,:);
xyz = actual.Combined.Positions;
obstacleMin = Inf;
peerMin = Inf;
for k = 1:numel(xyz)
    obstacleMin = min(obstacleMin,min(vecnorm(xyz{k}(valid,:)-obstacle,2,2)));
    for j = 1:k-1
        peerMin = min(peerMin,min(vecnorm(xyz{k}-xyz{j},2,2)));
    end
end
end
