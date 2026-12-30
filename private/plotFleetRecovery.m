function plotFleetRecovery(summary,replay,file)
%PLOTFLEETRECOVERY Keep outcomes and recovery times paired by order seed.
fig = figure(Visible="off",Position=[100 100 1180 710]);
cleanup = onCleanup(@() close(fig));
theme(fig,"light")
tiles = tiledlayout(fig,2,2,TileSpacing="compact",Padding="compact");
title(tiles,"Budapest   |   Fleet recovery under disruption",FontSize=17)
subtitle(tiles,"Three aircraft, one charger and the same 13 orders in each matched shift")
names = unique(summary.Scenario,'stable');
seeds = unique(summary.Seed,'stable');
blue = [0.05 0.39 0.60];
orange = [0.80 0.29 0.08];
green = [0.06 0.52 0.38];
nexttile
done = sum(reshape(summary.Delivered,numel(names),[]),2);
onTime = sum(reshape(summary.OnTime,numel(names),[]),2);
b = bar([onTime done-onTime 13*numel(seeds)-done],'stacked',EdgeColor="none");
b(1).FaceColor = green;
b(2).FaceColor = blue;
b(3).FaceColor = [0.77 0.81 0.85];
xticks(1:numel(names))
xticklabels(names)
ylabel("Orders across all seeds")
title("Delivery outcomes")
legend("On time","Late","Unserved",Location="northoutside",Orientation="horizontal",Box="off")
nexttile
values = reshape(summary.Recovery_s,numel(names),[]);
bar(values(2:end,:)/60,EdgeColor="none")
colororder([blue;orange;green])
xticks(1:numel(names)-1)
xticklabels(names(2:end))
ylabel("Minutes after disruption ended")
title("Time to clear the held queue")
legend("Seed "+string(seeds),Location="northoutside",Orientation="horizontal",Box="off")
grid on
for j = 1:numel(replay)
    nexttile
    c = replay(j).Case;
    t = replay(j).Trace;
    plot(t.Time_s,t.Distance_m,Color=blue,LineWidth=2)
    hold on
    yline(10,'--','10 m minimum',Color=orange,LineWidth=1.5)
    scatter(c.Closest_s,c.Encounter_m,45,orange,"filled")
    text(c.Closest_s,c.Encounter_m+4,sprintf(' %.2f m',c.Encounter_m), ...
        HorizontalAlignment="center",VerticalAlignment="bottom",FontWeight="bold")
    title(t.Scope(1)+"   |   "+c.Scenario+", seed "+c.Seed)
    subtitle("UAV "+c.UAV1+" and UAV "+c.UAV2+" at "+compose("%.2f",c.Closest_s)+" s")
    xlabel("Shift time (s)")
    ylabel("3D separation (m)")
    xlim([t.Time_s(1) t.Time_s(end)])
    ylim([0 max(40,max(t.Distance_m)*1.1)])
    grid on
end
exportgraphics(fig,file,Resolution=130)
end
