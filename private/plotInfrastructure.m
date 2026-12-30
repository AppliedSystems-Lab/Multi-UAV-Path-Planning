function plotInfrastructure(nets,summary,bands,file)
%PLOTINFRASTRUCTURE Same survey extent, same orders and fixed delivery pads.
fig = figure(Visible="off",Position=[40 40 1480 840]);
cleanup = onCleanup(@() close(fig));
theme(fig,"light")
tiledlayout(fig,2,3,TileSpacing="compact",Padding="compact");
blue = [0.02 0.38 0.60];
green = [0.04 0.48 0.37];
orange = [0.84 0.29 0.05];
screen = summary(summary.Stage=="Screen",:);
for k = 1:numel(nets)
    net = nets(k);
    nexttile
    hold on
    for p = net.Profiles
        plot(p.Position(:,1),p.Position(:,2),Color=[0.60 0.70 0.78],LineWidth=1.6)
    end
    hubs = net.Hubs;
    pad = scatter(net.Pads(:,1),net.Pads(:,2),50,blue,"filled");
    hub = scatter(hubs(:,1),hubs(:,2),72,orange,"s","filled");
    dy = [-24 24 -24 -24 24;-24 24 -24 -24 24;-24 24 24 -24 24];
    text(hubs(:,1),hubs(:,2)+dy(k,:)',"H"+(1:5)', ...
        FontWeight="bold",HorizontalAlignment="center")
    if k==1
        legend([hub pad],"Pickup hub","Delivery pad",Location="south",Orientation="horizontal",Box="off")
    end
    xlim(net.Map(1,:))
    ylim(net.Map(2,:))
    daspect([1 1 1])
    xlabel("East (m)")
    ylabel("North (m)")
    title(screen.Layout(k)+" hubs")
    subtitle(compose("%.1f deliveries per day, 100 UAVs and 20 ports",screen.Delivered(k)))
    grid on
end

nexttile
fleet = sortrows(screen(ismember(screen.Factor,["Reference","Fleet"]),:),"Aircraft");
plot(fleet.Aircraft,fleet.Delivered,'-o',Color=blue,LineWidth=2,MarkerFaceColor=blue)
hold on
plot(fleet.Aircraft,fleet.OnTime,'-o',Color=green,LineWidth=2,MarkerFaceColor=green)
title("Fleet size")
subtitle("Reference hubs and 20 ports")
ylabel("Orders per day")
xlabel("Aircraft")
xlim([5 105])
ylim([1640 2000])
legend("Delivered","On time",Location="southeast",Box="off")
grid on

nexttile
ports = sortrows(screen(ismember(screen.Factor,["Reference","Charging"]),:),"Ports");
bar(ports.Ports,ports.Queued,0.65,FaceColor=blue,EdgeColor="none")
text(ports.Ports,ports.Queued,compose("%.1f",ports.Queued), ...
    HorizontalAlignment="center",VerticalAlignment="bottom")
ylim([0 max(1,max(ports.Queued)*1.15)])
xticks(ports.Ports)
title("Charging capacity")
subtitle("Reference hubs and 100 aircraft")
ylabel("Visits that waited per day")
xlabel("Installed charging ports")
grid on

nexttile
labels = bands.Layout+" "+bands.Aircraft+"/"+bands.Ports;
[choices,~,y] = unique(labels,'stable');
lo = min([0.1;bands.From_EUR(bands.From_EUR>0)/2]);
hi = max([100;2*bands.From_EUR]);
hold on
colors = [green;orange];
stages = ["Fresh","Outage"];
for k = 1:2
    keep = bands.Stage==stages(k);
    x = max(lo,bands.From_EUR(keep));
    level = y(keep)+(1.5-k)*0.12;
    lines(k) = stairs([x;hi],[level;level(end)],Color=colors(k,:),LineWidth=2.5); %#ok<AGROW>
end
set(gca,'XScale','log')
xticks([0.1 1 10 100])
xticklabels(["0.10","1","10","100"])
xlim([lo hi])
ylim([0.5 numel(choices)+0.5])
yticks(1:numel(choices))
yticklabels(choices)
xlabel("Penalty per unserved order (EUR)")
title("Lowest daily cost with penalties")
subtitle("Labels give layout and aircraft/ports")
legend(lines,["Fresh demand","Hub 3 outage"],Location="southoutside",Orientation="horizontal",Box="off")
grid on
exportgraphics(fig,file,Resolution=120)
end
