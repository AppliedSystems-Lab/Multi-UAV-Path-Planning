function plotBudapestDay(net,days,example,file)
%PLOTBUDAPESTDAY Show the tested footprint and the busiest interactions.
fig = figure(Visible="off",Position=[60 60 1240 800]);
cleanup = onCleanup(@() close(fig));
theme(fig,"light")
layout = tiledlayout(fig,2,2,TileSpacing="compact",Padding="compact");
title(layout,"Budapest   |   "+height(days)+" simulated days",FontSize=18)
subtitle(layout,"100 aircraft, 5 hubs, 20 charging ports and 2,000 orders per day")
blue = [0.02 0.39 0.62];
green = [0.02 0.52 0.41];
orange = [0.83 0.30 0.07];
nexttile
hold on
for p = net.Profiles
    xy = p.Position(:,1:2);
    plot(xy(:,1),xy(:,2),Color=[0.60 0.70 0.78],LineWidth=1.6)
end
xline(150,':','Survey edge',LabelOrientation="horizontal")
h = net.Hubs;
d = net.Pads;
a = scatter(h(:,1),h(:,2),80,orange,"s","filled");
b = scatter(d(:,1),d(:,2),55,blue,"filled");
text(h(:,1),h(:,2)+[-18;17;-18;-18;17],"H"+(1:size(h,1))',HorizontalAlignment="center",FontWeight="bold")
xlim(net.Map(1,:))
ylim(net.Map(2,:))
daspect([1 1 1])
xlabel("East (m)")
ylabel("North (m)")
title("15 round trips across two survey tiles")
legend([a b],"Pickup hub","Delivery pad",Location="south",Orientation="horizontal",Box="off")
grid on

nexttile
o = example.Orders;
edges = 0:24;
arrivals = histcounts(o.Arrival_s/3600,edges);
drops = histcounts(o.Dropoff_s(o.Status=="delivered")/3600,edges);
bar(0.5:23.5,[arrivals;drops]',1,EdgeColor="none")
colororder([blue;green])
xlim([0 24])
xticks(0:3:24)
xlabel("Hour of the day")
ylabel("Orders")
title("Orders received and delivered   |   Seed "+example.Seed)
legend("Received","Delivered",Location="northwest",Box="off")
grid on

nexttile
plot(days.Delivered,'.',Color=blue,MarkerSize=12)
hold on
plot(days.OnTime,'.',Color=green,MarkerSize=12)
ylim([min(days.OnTime)-15 2005])
xlim([0 height(days)+1])
xlabel("Day (seeds "+days.Seed(1)+" to "+days.Seed(end)+")")
ylabel("Orders per day")
title("Variation across independent workloads")
legend("Delivered","On time",Location="southoutside",Orientation="horizontal",Box="off")
grid on

nexttile
t = example.Trace;
elapsed = t.Time_s-t.Time_s(1);
plot(elapsed,t.Distance_m,Color=blue,LineWidth=2)
hold on
[gap,i] = min(t.Distance_m);
scatter(elapsed(i),gap,55,orange,"filled")
yline(10,'--','10 m minimum',Color=orange,LabelVerticalAlignment="top")
ylim([0 max(t.Distance_m)*1.12])
xlim([-1 elapsed(end)])
xlabel("Time since second booking began (s)")
ylabel("3D separation (m)")
title("Closest pair   |   UAV "+t.UAV1(i)+" and UAV "+t.UAV2(i))
subtitle(compose("%.2f m at %.2f s, seed %d",gap,t.Time_s(i),example.Seed))
grid on
exportgraphics(fig,file,Resolution=125)
end
