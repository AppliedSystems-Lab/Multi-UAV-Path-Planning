function [truth,reports,cleanFirst] = simulateObstacleReports(track,seed,validator,options)
%SIMULATEOBSTACLEREPORTS Generate one physical track and a separate sensor log.
% The planner receives only the log. The truth is reserved for scoring.
arguments
    track (1,1) struct
    seed (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite}
    validator (1,1) validatorOccupancyMap3D
    options.MaxDelay (1,1) double {mustBeNonnegative,mustBeFinite} = 9
    options.Latency (1,1) double {mustBeNonnegative,mustBeFinite} = 0.5
    options.PositionStd (1,1) double {mustBeNonnegative,mustBeFinite} = 1
    options.VelocityStd (1,1) double {mustBeNonnegative,mustBeFinite} = 0.3
end
stream = RandStream('mt19937ar','Seed',seed);
duration = track.EndTime-track.StartTime;
% Resample only if the moving object's path itself leaves known free space.
% This check is independent of the delivery flights and outcomes.
valid = false;
for attempt = 1:50
    turns = ([0.1 0.3 0.5 0.7]+0.1*rand(stream,1,4))*duration;
    times = track.StartTime+[0 turns duration];
    angle = 80*rand(stream,4,1)-40;
    speed = 1.25+1.5*rand(stream,4,1);
    forward = track.Velocity/norm(track.Velocity);
    side = cross([0 0 1],forward);
    velocity = [track.Velocity; speed.*(cosd(angle).*forward+sind(angle).*side)];
    points = track.Position+[zeros(1,3); cumsum(diff(times)'.*velocity,1)];
    states = [points repmat([1 0 0 0],size(points,1),1)];
    valid = all(isStateValid(validator,states));
    for j = 1:size(velocity,1)
        valid = valid && isMotionValid(validator,states(j,:),states(j+1,:));
    end
    if valid
        break
    end
end
if ~valid
    error("UAV:Obstacle:NoTrack","No moving track passed the map check in 50 attempts.")
end
% The obstacle remains at its last position after the fourth changed leg.
truth = repmat(track,1,numel(times));
velocity(end+1,:) = 0;
ends = [times(2:end) Inf];
for j = 1:numel(times)
    truth(j).StartTime = times(j);
    truth(j).EndTime = ends(j);
    truth(j).Position = points(j,:);
    truth(j).Velocity = velocity(j,:);
end
first = track.StartTime+options.MaxDelay*rand(stream);
sample = (first:0.5:track.EndTime+30)';
idx = discretize(sample,[times Inf]);
position = points(idx,:)+(sample-reshape(times(idx),[],1)).*velocity(idx,:);
% Control case for isolating measurement noise. The first state is
% accurate at sample time but is still delivered after the same latency.
cleanFirst = struct("StartTime",first+options.Latency,"EndTime",Inf, ...
    "Position",position(1,:),"Velocity",velocity(idx(1),:));
reports = table(sample,sample+options.Latency, ...
    position+options.PositionStd*randn(stream,numel(sample),3), ...
    velocity(idx,:)+options.VelocityStd*randn(stream,numel(sample),3), ...
    VariableNames=["Sample_s","Received_s","Position_m","Velocity_mps"]);
end
