function [runs,fig] = summarizeFleetSimulation()
%SUMMARIZEFLEETSIMULATION Combine isolated benchmark runs from benchmarkFleet.ps1.
folder = fullfile(fileparts(mfilename("fullpath")),"cache","budapest");
sizes = [10 25 50];
rows = cell(numel(sizes),1);
for i = 1:numel(sizes)
    stored = load(fullfile(folder,"fleet"+sizes(i)+".mat"),"row");
    assert(stored.row.Aircraft==sizes(i) && stored.row.Seed==42 && stored.row.LogsMatch)
    rows{i} = stored.row;
end
runs = vertcat(rows{:});
if nargout<2
    return
end
fig = figure(Name="Budapest | Fleet simulation",Position=[60 80 1140 490]);
theme(fig,"light")
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
title(layout,"Budapest  |  Same 12 requests over 30 simulated minutes")
ax = nexttile(layout);
bars = bar(ax,[runs.Detailed_s runs.Events_s],EdgeColor="none");
bars(1).FaceColor = [0.28 0.37 0.5];
bars(2).FaceColor = [0 0.43 0.41];
title(ax,"Shift runtime")
ylabel(ax,"Seconds")
legend(ax,["Detailed","Events"],Location="northwest")
ax2 = nexttile(layout);
other = runs.Events_s-runs.Planning_s-runs.Separation_s-runs.Logging_s;
bars = bar(ax2,[runs.Planning_s runs.Separation_s runs.Logging_s other], ...
    "stacked",EdgeColor="none");
colors = [0 0.43 0.41;0.84 0.38 0.06;0.30 0.44 0.66;0.76 0.80 0.85];
for i = 1:4
    bars(i).FaceColor = colors(i,:);
end
title(ax2,"Where event mode spent its time")
ylabel(ax2,"Seconds")
legend(ax2,["Flight planning","Separation","Logging","Other"],Location="northwest")
for a = [ax ax2]
    xticks(a,1:numel(sizes))
    xticklabels(a,string(sizes))
    xlabel(a,"Available aircraft")
    a.YGrid = "on";
end
end
