function [report,fig] = verifyDepotCharging()
%VERIFYDEPOTCHARGING Compare port capacity and an interruption on seed 42.
% Request the second output to plot port use and the outage battery traces.
[s,sv] = budapestDeliveryScenario();
homes = [s.Depot_m;-10 -70 s.Depot_m(3);50 -70 s.Depot_m(3)];
[orders,sites] = budapestDeliveryRequests(s,Seed=42);
outage = [850 1100 0];
hubs = [chargingHub("South",1:3,1),chargingHub("South",1:3,2), ...
    chargingHub("South",1:3,1,Outages_s=outage)];
names = ["One port","Two ports","Station outage"];
for i = 1:numel(hubs)
    f = runDeliveryShift(s,sv,orders,sites,homes,Hubs=hubs(i));
    auditShift(f,hubs(i))
    summary = f.Summary;
    summary.Minimum_m = f.Minimum_m;
    summary.Added_Wh = sum(f.Aircraft.Added_Wh);
    pieces(i).Summary = label(summary,names(i)); %#ok<AGROW>
    pieces(i).Aircraft = label(f.Aircraft,names(i)); %#ok<AGROW>
    pieces(i).Orders = label(f.Orders,names(i)); %#ok<AGROW>
    depot = f.Energy(ismember(f.Energy.State,["turnaround","queued","charging"]),:);
    pieces(i).Depot = label(sortrows(depot,["Start_s","UAV"]),names(i)); %#ok<AGROW>
    if i==1
        normal = f;
    end
end
report.Summary = vertcat(pieces.Summary);
report.Aircraft = vertcat(pieces.Aircraft);
report.Orders = vertcat(pieces.Orders);
report.Depot = vertcat(pieces.Depot);
assert(report.Summary.Queue_s(1)>report.Summary.Queue_s(2))
% The outage interrupts a live session. It cannot change earlier decisions.
assert(any(normal.Charging.Start_s<outage(1) & normal.Charging.End_s>outage(1)))
assert(isequaln(normal.Attempts(normal.Attempts.Time_s<outage(1),:), ...
    f.Attempts(f.Attempts.Time_s<outage(1),:)))
assert(~isequaln(normal.Orders.Launch_s,f.Orders.Launch_s))
if nargout>1
    fig = plotCharging(report.Depot,f.Energy,names,outage);
end
end

function t = label(t,name)
t = addvars(t,repmat(name,height(t),1),Before=1,NewVariableNames="Case");
end

function auditShift(f,hub)
% Check the independent power integral, the occupancy of every port and
% a continuous timeline per aircraft, including any flight at the cutoff.
b = deliveryBattery();
for k = 1:3
    e = f.Energy(f.Energy.UAV==k,:);
    dt = e.End_s-e.Start_s;
    assert(all(dt>0) && e.Start_s(1)==0 && e.End_s(end)==f.Duration_s)
    assert(all(e.Start_s(2:end)==e.End_s(1:end-1)))
    assert(all(abs(e.From_Wh(2:end)-e.To_Wh(1:end-1))<1e-8))
    assert(all(abs(e.To_Wh-e.From_Wh-e.Power_W.*dt/3600)<1e-8))
    assert(all(e.To_Wh>=f.Reserve_Wh-1e-8 & e.To_Wh<=b.Capacity_Wh+1e-8))
    balance = f.Aircraft.Initial_Wh(k)+sum(e.Power_W.*dt/3600);
    assert(abs(balance-f.Aircraft.Remaining_Wh(k))<1e-8)
    assert(abs(sum(dt(e.State=="queued"))-f.Aircraft.Queue_s(k))<1e-8)
    trips = sortrows(f.Orders(f.Orders.UAV==k,:),"Launch_s");
    assert(all(trips.Launch_s(2:end)>=trips.Landing_s(1:end-1)+hub.Turnaround_s))
    for j = 1:height(trips)
        busy = e.Start_s<trips.Landing_s(j) & e.End_s>trips.Launch_s(j);
        assert(any(busy) && all(e.State(busy)=="flight"))
        assert(abs(e.From_Wh(find(busy,1))-b.Capacity_Wh)<1e-8)
    end
end
c = f.Charging;
assert(all(c.Port>=1 & c.Port<=numel(hub.Power_W)))
for port = 1:numel(hub.Power_W)
    slots = c(c.Port==port,:);
    assert(all(slots.Start_s(2:end)>=slots.End_s(1:end-1)))
    assert(all(slots.Power_W==hub.Power_W(port)))
    for window = hub.Outages_s'
        if window(3)==0 || window(3)==port
            assert(~any(slots.Start_s<window(2) & slots.End_s>window(1)))
        end
    end
end
end

function fig = plotCharging(depot,energy,names,outage)
fig = figure(Name="Budapest | Shared chargers",Position=[60 80 1140 570]);
theme(fig,"light")
layout = tiledlayout(fig,2,1,Padding="compact",TileSpacing="loose");
colors = [0 0.41 0.41;0.80 0.30 0.04;0.23 0.33 0.67];
ax = nexttile(layout);
hold(ax,"on")
rectangle(ax,Position=[outage(1)/60 3.64 diff(outage(1:2))/60 0.72], ...
    FaceColor=[0.94 0.85 0.85],EdgeColor="none")
text(ax,mean(outage(1:2))/60,4,"Offline",HorizontalAlignment="center",Color=[0.56 0.1 0.12])
c = depot(depot.State=="charging",:);
for i = 1:height(c)
    row = find(names==c.Case(i))+c.Port(i)-1+(c.Case(i)==names(3));
    rectangle(ax,Position=[c.Start_s(i)/60 row-0.33 (c.End_s(i)-c.Start_s(i))/60 0.66], ...
        FaceColor=colors(c.UAV(i),:),EdgeColor="white")
end
ax.YDir = "reverse";
yticks(ax,1:4)
yticklabels(ax,["One port","Two ports  /  1","Two ports  /  2","Station outage"])
ylim(ax,[0.5 4.5])
xlim(ax,[0 30])
ax.XGrid = "on";
title(ax,"Budapest  |  Port occupancy on the same 12 orders")

ax = nexttile(layout);
hold(ax,"on")
xregion(ax,outage(1)/60,outage(2)/60,FaceColor=[0.65 0.2 0.2],FaceAlpha=0.1,HandleVisibility="off")
for k = 1:3
    e = energy(energy.UAV==k,:);
    plot(ax,[0;e.End_s]/60,[e.From_Wh(1);e.To_Wh],Color=colors(k,:), ...
        LineWidth=2,DisplayName="UAV "+k)
end
xlim(ax,[0 30])
ylim(ax,[0 130])
ylabel(ax,"Battery energy (Wh)")
xlabel(ax,"Minutes from shift start")
title(ax,"Battery levels during the one-port outage experiment")
legend(ax,Location="southwest",Orientation="horizontal")
grid(ax,"on")
end
