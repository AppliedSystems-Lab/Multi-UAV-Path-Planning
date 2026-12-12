function [result,fig] = budapestCrossingExperiment(sv,groundHeight,threshold)
%BUDAPESTCROSSINGEXPERIMENT Use the inflated Budapest map from Multi_UAV_Planner.
arguments
    sv (1,1) validatorOccupancyMap3D
    groundHeight (1,1) double {mustBeFinite}
    threshold (1,1) double {mustBeFinite,mustBePositive} = 10
end
center = [0 0 groundHeight+40]; % local ENU, same vertical datum as the planner
eastLeg = center + [-34 0 0; 34 0 0];
northLeg = center + [0 -34 0; 0 34 0];
legs = {eastLeg,northLeg};
for k = 1:numel(legs)
    states = [legs{k}, repmat([1 0 0 0],2,1)];
    validatePlannedPath(navPath(sv.StateSpace,states),sv,states(1,:),states(2,:));
end
result = resolveCrossingDelay(eastLeg,northLeg,8,threshold);
before = result.Before;
fprintf("Crossing before scheduling: %.2f m at %.2f s. Arrivals: %.2f / %.2f s.\n", ...
    before.Minimum,before.ClosestTime,before.ArrivalTimes);
fig = figure("Name","Budapest crossing experiment","Color","white","Position",[80 80 830 480]);
theme(fig,"light");
ax = axes(fig);
plot(ax,before.Time,before.Separation,"LineWidth",2,"DisplayName","Simultaneous departures");
hold(ax,"on");
if ~isempty(result.After)
    after = result.After;
    fprintf("First feasible delay: %.0f s. Minimum: %.2f m at %.2f s. Arrivals: %.2f / %.2f s.\n", ...
        after.Delay,after.Minimum,after.ClosestTime,after.ArrivalTimes);
    plot(ax,after.Time,after.Separation,"--","LineWidth",2, ...
        "DisplayName",sprintf("UAV 2 delayed by %g s",after.Delay));
else
    fprintf("No whole-second delay meets the %.2f m threshold.\n",threshold);
end
yline(ax,threshold,":","LineWidth",1.5,"DisplayName",sprintf("%g m minimum required",threshold));
xlabel(ax,"Time from first departure (s)");
ylabel(ax,"Distance between UAVs (m)");
title(ax,"Budapest crossing at 8 m/s");
legend(ax,"Location","best");
grid(ax,"on");
end
