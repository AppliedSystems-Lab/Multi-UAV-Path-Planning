function fig = showDeliveryMission(trip,sv)
%SHOWDELIVERYMISSION Show the completed trip and the two parcel handoffs.
if ~trip.Completed || ~trip.Delivered
    error("UAV:Delivery:Incomplete","Select a completed round trip for this comparison.")
end
fig = figure(Name="Budapest | Delivery mission",Position=[60 80 1140 490]);
theme(fig,"light")
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
title(layout,sprintf("Budapest   |   %.1f m round trip   |   %.1f s",trip.Distance_m,trip.Duration_s))
e = trip.Events;
m = trip.Motion;
loaded = e.Time_s(e.Event=="pickup");
delivered = e.Time_s(e.Event=="dropoff");
teal = [0 0.41 0.41];
orange = [0.80 0.30 0.04];

ax = nexttile(layout);
xy = m.PositionENU_m(:,1:2);
east = (floor(min(xy(:,1)))-30:ceil(max(xy(:,1)))+30)+0.5;
north = (floor(min(xy(:,2)))-20:ceil(max(xy(:,2)))+20)+0.5;
[x,y] = meshgrid(east,north);
pad = e.Up_m(end);
cells = checkOccupancy(sv.Map,[x(:) y(:) repmat(pad,numel(x),1)]);
imagesc(ax,east,north,reshape(cells,size(x)),[-1 1])
colormap(ax,[0.84 0.88 0.91; 0.97 0.98 0.98; 0.38 0.46 0.54])
axis(ax,"xy")
axis(ax,"equal")
axis(ax,"tight")
hold(ax,"on")
plot(ax,xy(:,1),xy(:,2),Color=teal,LineWidth=2.5)
sites = ["landed","pickup","dropoff"];
labels = ["Depot","Pickup","Delivery"];
for i = 1:numel(sites)
    point = e(e.Event==sites(i),:);
    if i==2 && point.East_m==e.East_m(end) && point.North_m==e.North_m(end)
        continue
    end
    plot(ax,point.East_m,point.North_m,"o",MarkerEdgeColor="white", ...
        MarkerFaceColor=orange,MarkerSize=9,LineWidth=1.5)
    text(ax,point.East_m,point.North_m+9,labels(i),HorizontalAlignment="center", ...
        BackgroundColor="white",Margin=2,FontWeight="bold")
end
title(ax,sprintf("Route over the LiDAR map at %.1f m Up",pad))
xlabel(ax,"East (m)")
ylabel(ax,"North (m)")

ax = nexttile(layout);
hold(ax,"on")
% Sample the exact constant-acceleration phases between motion knots.
t = unique([m.Time_s;(0:0.1:trip.Duration_s)']);
idx = discretize(t,[m.Time_s;Inf]);
dt = t-m.Time_s(idx);
up = m.PositionENU_m(idx,3)+dt.*(m.VelocityENU_mps(idx,3)+0.5*dt.*m.AccelerationENU_mps2(idx,3));
plot(ax,t,up,Color=teal,LineWidth=2.5,DisplayName="Empty")
onboard = t>=loaded & t<=delivered;
plot(ax,t(onboard),up(onboard),Color=orange,LineWidth=2.5, ...
    DisplayName=sprintf("%.1f kg onboard",max(e.Payload_kg)))
for event = ["pickup","dropoff"]
    point = e(e.Event==event,:);
    xline(ax,point.Time_s,":",HandleVisibility="off")
    text(ax,point.Time_s,point.Up_m-2,sprintf("%.2f s",point.Time_s), ...
        HorizontalAlignment="center",VerticalAlignment="top",FontWeight="bold")
end
title(ax,"Pickup, drop-off and return")
xlabel(ax,"Simulation time (s)")
ylabel(ax,"Map Up (m)")
ylim(ax,[min(up)-7 max(up)+4])
xlim(ax,[0 trip.Duration_s])
grid(ax,"on")
legend(ax,Location="southoutside",Orientation="horizontal")
end
