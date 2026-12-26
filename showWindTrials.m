function fig = showWindTrials(trials,threshold)
%SHOWWINDTRIALS Separate continuous vehicle spacing from sampled map flags.
fig = figure(Name="Budapest | Wind and tracking",Position=[60 80 1140 465]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
blue = [0.20 0.30 0.50];
green = [0 0.44 0.43];
orange = [0.79 0.30 0.06];
ax = nexttile(layout);
[ref,idx] = sort(trials.RobustMin_m);
plot(ax,ref,LineWidth=2,Color=blue,DisplayName="Reference");
hold(ax,"on");
scatter(ax,1:height(trials),trials.CombinedMin_m(idx),22,green,"filled", ...
    DisplayName="Wind and tracking error");
yline(ax,threshold,"--",sprintf("%g m threshold",threshold), ...
    Color=orange,HandleVisibility="off");
title(ax,"Closest pass on each matched flight");
xlabel(ax,"Trials ordered by reference separation");
ylabel(ax,"Minimum separation (m)");
xlim(ax,[0 height(trials)+1]);
ylim(ax,[0 1.1*max([ref;trials.CombinedMin_m;threshold])]);
grid(ax,"on");
legend(ax,Location="southeast");

ax = nexttile(layout);
flags = [any(trials.ReferenceInvalid,2) any(trials.WindInvalid,2) ...
    any(trials.TrackingInvalid,2) any(trials.CombinedInvalid,2)];
counts = sum(flags,1);
bars = barh(ax,counts,0.55,FaceColor="flat",EdgeColor="none");
bars.CData = [blue; orange; 0.42 0.32 0.66; green];
ax.YDir = "reverse";
yticks(ax,1:4);
yticklabels(ax,["Reference","Wind only","Tracking only","Both"]);
xlim(ax,[0 max(5,ceil(1.2*max(counts)))]);
for i = 1:4
    text(ax,counts(i),i,sprintf("  %d",counts(i)),FontWeight="bold");
end
title(ax,"Flights with a map warning");
xlabel(ax,sprintf("Trials with an invalid map sample (out of %d)",height(trials)));
ax.XGrid = "on";
end
