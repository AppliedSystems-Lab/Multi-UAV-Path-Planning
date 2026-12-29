function [runs,fig] = verifyFleetScaling()
%VERIFYFLEETSCALING Compare matched, uncharged Budapest shifts.
% Runtime includes planning, dispatch, logging and the continuous audit.
[s,sv] = budapestDeliveryScenario();
xy = [s.Depot_m(1:2);-10 -70;50 -70;-50 -70;30 -70; ...
    -30 -70;10 -70;-50 -50;-10 -50;50 -50];
homes = [xy repmat(s.Depot_m(3),size(xy,1),1)];
sizes = [1 3 5 10];
seeds = 42:47;
rows = cell(numel(sizes)*numel(seeds),1);
% Warm up the mission planner before timing the first shift.
[demo,sites] = budapestDeliveryRequests(s);
runDeliveryShift(s,sv,demo(1,:),sites,homes(1,:));
i = 0;
for seed = seeds
    [requests,sites] = budapestDeliveryRequests(s,Seed=seed);
    for n = sizes
        timer = tic;
        shift = runDeliveryShift(s,sv,requests,sites,homes(1:n,:));
        elapsed = toc(timer);
        o = shift.Orders;
        conflicts = nnz(shift.Attempts.Decision=="separation");
        unscheduled = nnz(isnan(o.UAV));
        assert(unscheduled+shift.Summary.Active+shift.Summary.Delivered==height(requests))
        assert(height(shift.Separation)==n*(n-1)/2 && shift.Minimum_m>=shift.Required_m)
        assert(all(shift.Aircraft.Remaining_Wh>=shift.Reserve_Wh))
        if n==3 && seed<=45
            checkReference(seed,shift)
        end
        i = i+1;
        rows{i} = [table(seed,n,VariableNames=["Seed","Aircraft"]) shift.Summary ...
            table(unscheduled,conflicts,shift.Minimum_m,elapsed, ...
            VariableNames=["Unscheduled","ConflictRejections","Minimum_m","Runtime_s"])];
        fprintf("Seed %d, %d UAVs, %d delivered, %d unscheduled, %.2f s\n", ...
            seed,n,shift.Summary.Delivered,unscheduled,elapsed)
    end
end
runs = vertcat(rows{:});
if nargout>1
    fig = plotComparison(runs,sizes);
end
end

function checkReference(seed,shift)
% Published 30-minute shifts, at the precision recorded in DEVELOPMENT_STATUS.
reference = [0 3 7 37.96 31.5 20.90;0 3 9 41.62 31.6 18.26; ...
    1 2 9 87.52 31.9 18.74;0 3 9 72.32 31.3 18.91];
s = shift.Summary;
actual = [s.Expired s.Failed s.OnTime round(s.MeanWait_s,2) ...
    round(100*s.Utilization,1) round(shift.Minimum_m,2)];
assert(s.Delivered==9 && isequal(actual,reference(seed-41,:)), ...
    "Three-aircraft reference changed for seed %d.",seed)
end

function fig = plotComparison(runs,sizes)
fig = figure(Name="Budapest | Fleet size",Position=[60 80 1060 470]);
theme(fig,"light")
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
title(layout,"Budapest  |  Same 12 orders per shift, six shifts per fleet")
totals = @(x) sum(reshape(x,numel(sizes),[]),2);
ax = nexttile(layout);
bars = bar(ax,[totals(runs.OnTime) totals(runs.Delivered-runs.OnTime) ...
    totals(runs.Active) totals(runs.Unscheduled)],"stacked",EdgeColor="none");
colors = [0 0.41 0.41;0.86 0.46 0.08;0.43 0.61 0.81;0.8 0.82 0.86];
for j = 1:numel(bars)
    bars(j).FaceColor = colors(j,:);
end
title(ax,"Order outcomes at 30 minutes")
ylabel(ax,"Orders across six shifts")
legend(ax,["On time","Late","In flight to customer","Unscheduled"], ...
    Location="southoutside",NumColumns=2)
ax2 = nexttile(layout);
bar(ax2,totals(runs.ConflictRejections),FaceColor=[0.27 0.36 0.5],EdgeColor="none")
title(ax2,"Launch attempts refused for separation")
ylabel(ax2,"Aircraft checks across six shifts")
subtitle(ax2,"Includes repeat attempts for the same order")
for a = [ax ax2]
    xticks(a,1:numel(sizes))
    xticklabels(a,string(sizes))
    xlabel(a,"Aircraft")
    a.YGrid = "on";
end
end
