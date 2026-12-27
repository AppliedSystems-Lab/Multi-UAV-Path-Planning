function fig = showUncertainObstacle(study)
%SHOWUNCERTAINOBSTACLE Plot one sensor history and the matched outcomes.
example = study.Example;
t = study.Trials;
fig = figure(Name="Budapest | Delayed detection",Position=[60 80 1140 490]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
blue = [0.20 0.30 0.50];
green = [0.00 0.44 0.40];
orange = [0.82 0.29 0.06];
ax = nexttile(layout);
hold(ax,"on");
points = vertcat(example.Truth.Position);
active = example.Flight.Time>=example.Truth(1).StartTime;
route = example.Flight.Positions{1}(active,:);
plot(ax,route(:,1),route(:,2),Color=green,LineWidth=2.3);
plot(ax,points(:,1),points(:,2),"-o",Color=orange,LineWidth=1.8,MarkerSize=5);
obs = example.Reports.Position_m;
scatter(ax,obs(:,1),obs(:,2),18,blue,"filled");
title(ax,sprintf("Trial %d | obstacle motion and reports",example.Trial));
axis(ax,"equal");
axis(ax,"padded");
grid(ax,"on");
xlabel(ax,"East (m)");
ylabel(ax,"North (m)");
legend(ax,["UAV 1 plan","Obstacle","Reports received"], ...
    Location="southoutside",Orientation="horizontal");

ax = nexttile(layout);
counts = [nnz(t.IdealPassed) nnz(~t.IdealPassed) 0; ...
    nnz(t.TurnsPassed) nnz(~t.TurnsPassed & t.TurnsResolved) nnz(~t.TurnsResolved); ...
    nnz(t.DelayedPassed) nnz(~t.DelayedPassed & t.DelayedResolved) nnz(~t.DelayedResolved); ...
    nnz(t.SinglePassed) nnz(~t.SinglePassed & t.SingleResolved) nnz(~t.SingleResolved); ...
    nnz(t.UpdatedPassed) nnz(~t.UpdatedPassed & t.UpdatedResolved) nnz(~t.UpdatedResolved)];
bars = barh(ax,counts,0.62,"stacked",EdgeColor="none");
bars(1).FaceColor = green;
bars(2).FaceColor = orange;
bars(3).FaceColor = blue;
for i = 1:size(counts,1)
    for j = 1:3
        if counts(i,j)>0
            x = sum(counts(i,1:j))-counts(i,j)/2;
            text(ax,x,i,string(counts(i,j)),HorizontalAlignment="center", ...
                Color="white",FontWeight="bold",FontSize=12);
        end
    end
end
ax.YDir = "reverse";
yticks(ax,1:size(counts,1));
yticklabels(ax,["Ideal crossing","Turns","Turns + delay","All, first report","All, updates"]);
xlim(ax,[0 height(t)]);
title(ax,"Decisions across matched flights");
xlabel(ax,"Number of trials");
legend(ax,["Passed","Failed after decision","Unresolved"], ...
    Location="southoutside",Orientation="horizontal");
end
