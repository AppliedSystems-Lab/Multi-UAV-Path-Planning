function [estimate,recent] = forecastObstacle(reports,now)
%FORECASTOBSTACLE Project up to four delivered observations to the same time.
recent = find(reports.Received_s<=now,4,"last");
assert(~isempty(recent) && all(reports.Sample_s(recent)<=reports.Received_s(recent)), ...
    "UAV:Obstacle:ReportTime","A forecast requires observations sampled before delivery.")
ages = now-reports.Sample_s(recent);
velocities = reports.Velocity_mps(recent,:);
estimate = struct("StartTime",now,"EndTime",Inf, ...
    "Position",mean(reports.Position_m(recent,:)+ages.*velocities,1), ...
    "Velocity",mean(velocities,1));
end
