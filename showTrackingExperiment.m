function fig = showTrackingExperiment(routes,tracking)
%SHOWTRACKINGEXPERIMENT Compare a corrected leg and matched map warnings.
fig = figure(Name="Budapest | Tracking clearance",Position=[60 80 1140 450]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
blue = [0.20 0.30 0.50];
green = [0 0.44 0.43];
orange = [0.79 0.30 0.06];
ax = nexttile(layout);
hold(ax,"on");
original = routes{2};
revised = tracking.Routes{2};
[~,i] = max(vecnorm(revised-original,2,2));
i = min(i,size(original,1)-1);
leg = i:i+1;
[points,status] = legVoxels(tracking.Map,original(i,:),original(i+1,:),tracking.Margin);
plot(ax,original(leg,2),original(leg,1),"--o",Color=blue,LineWidth=2,DisplayName="Original");
plot(ax,revised(leg,2),revised(leg,1),"-o",Color=green,LineWidth=2,DisplayName="Revised");
scatter(ax,points(status~=0,2),points(status~=0,1),22,orange,"filled", ...
    DisplayName="Non-free cells near original leg");
grid(ax,"on");
axis(ax,"equal");
axis(ax,"padded");
title(ax,sprintf("UAV 2, leg %d | plan view",i));
xlabel(ax,"North (m)");
ylabel(ax,"East (m)");
legend(ax,Location="southoutside",Orientation="horizontal");

ax = nexttile(layout);
t = tracking.Trials;
counts = [nnz(any(t.OriginalInvalid,2)) nnz(any(t.SurveyOnlyInvalid,2)) ...
    nnz(any(t.RevisedInvalid,2))];
bars = bar(ax,counts,0.55,FaceColor="flat",EdgeColor="none");
bars.CData = [blue; 0.42 0.32 0.66; green];
xticks(ax,1:3);
xticklabels(ax,["Original","Extra scans","Scans + rerouting"]);
title(ax,sprintf("Map warnings across %d matched trials",height(t)));
ylabel(ax,"Trials with at least one invalid sample");
ylim(ax,[0 max(5,ceil(1.2*max(counts)))]);
ax.YGrid = "on";
for k = 1:3
    text(ax,k,counts(k)+0.02*ax.YLim(2),string(counts(k)), ...
        HorizontalAlignment="center",VerticalAlignment="bottom",FontWeight="bold");
end
end
