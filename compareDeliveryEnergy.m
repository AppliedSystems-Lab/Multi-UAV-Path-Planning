function [summary,fig] = compareDeliveryEnergy()
%COMPAREDELIVERYENERGY Compare four flights on the same Budapest survey.
% Request the second output to draw the battery trace and cost differences.
[s,sv] = budapestDeliveryScenario();
b = deliveryBattery();
empty = s;
empty.Payload_kg = 0;
holdTime = 30;
flights = [runDeliveryMission(empty,sv,Battery=b); ...
    runDeliveryMission(s,sv,Battery=b); ...
    runDeliveryMission(s,sv,Battery=b,Hold_s=holdTime); ...
    runDeliveryMission(s,sv,Battery=b,ViaEN_m=[30 70])];
cases = ["Empty";"Loaded";"Loaded with hold";"Loaded with detour"];
summary = table(cases,[flights.Distance_m]',[flights.Duration_s]', ...
    VariableNames=["Case","Distance_m","Duration_s"]);
for i = 1:numel(flights)
    trip = flights(i);
    e = trip.Energy;
    assert(trip.Completed && trip.Delivered && e.Shortfall_Wh==0)
    assert(abs(sum(e.ByPhase.Duration_s)-trip.Duration_s)<1e-8)
    assert(abs(sum(e.ByPhase.Used_Wh)-e.Used_Wh)<1e-8)
    assert(all(diff(e.Trace.Remaining_Wh)<=0))
    drop = trip.Events.Time_s(trip.Events.Event=="dropoff");
    summary.Used_Wh(i) = e.Used_Wh;
    summary.AfterDropoff_Wh(i) = e.Used_Wh-e.Trace.Used_Wh(e.Trace.Time_s==drop);
    summary.Remaining_Wh(i) = e.Remaining_Wh;
end
% The time after handoff and the empty flight home are identical.
assert(max(abs(summary.AfterDropoff_Wh-summary.AfterDropoff_Wh(2)))<1e-8)
base = flights(2);
pickup = base.Events.Time_s(base.Events.Event=="pickup");
drop = base.Events.Time_s(base.Events.Event=="dropoff");
extraPower = s.Payload_kg*b.Payload_W_per_kg;
delta = summary.Used_Wh([2 3 4])-summary.Used_Wh([1 2 2]);
assert(abs(delta(1)-extraPower*(drop-pickup)/3600)<1e-8)
assert(abs(delta(2)-(b.Power_W.hover+extraPower)*holdTime/3600)<1e-8)
assert(delta(3)>0 && summary.Distance_m(4)>summary.Distance_m(2))
if nargout>1
    fig = plotComparison(base.Energy.Trace,pickup,drop,delta,s.Payload_kg,holdTime);
end
end

function fig = plotComparison(trace,pickup,drop,delta,payload,holdTime)
fig = figure(Name="Budapest | Delivery energy",Position=[60 80 1140 420]);
theme(fig,"light")
layout = tiledlayout(fig,1,5,Padding="compact",TileSpacing="loose");
teal = [0 0.41 0.41];
orange = [0.80 0.30 0.04];
ax = nexttile(layout,[1 3]);
t = trace.Time_s;
wh = trace.Remaining_Wh;
plot(ax,t,wh,Color=teal,LineWidth=2.5)
hold(ax,"on")
loaded = t>=pickup & t<=drop;
plot(ax,t(loaded),wh(loaded),Color=orange,LineWidth=3)
xline(ax,pickup,":","Pickup",LabelOrientation="horizontal")
xline(ax,drop,":","Drop-off",LabelOrientation="horizontal")
plot(ax,t(end),wh(end),"o",MarkerFaceColor=teal,MarkerEdgeColor="white")
text(ax,t(end)-3,wh(end)-1,sprintf("%.2f Wh left",wh(end)),HorizontalAlignment="right", ...
    VerticalAlignment="top",FontWeight="bold")
title(ax,sprintf("Budapest round trip with %.1f kg",payload))
xlabel(ax,"Mission time (s)")
ylabel(ax,"Remaining energy (Wh)")
xlim(ax,[0 t(end)+5])
ylim(ax,[wh(end)-6 wh(1)+3])
grid(ax,"on")

ax = nexttile(layout,[1 2]);
bars = barh(ax,delta,0.5,FaceColor="flat",EdgeColor="none");
bars.CData = [orange;teal;teal];
ax.YDir = "reverse";
yticks(ax,1:3)
yticklabels(ax,["Payload",sprintf("%g s hold",holdTime),"Detour"])
xlim(ax,[0 1.28*max(delta)])
text(ax,delta+0.03*max(delta),(1:3)',compose("+%.2f",delta),FontWeight="bold")
title(ax,"Extra energy per change")
xlabel(ax,"Additional demand (Wh)")
ax.XGrid = "on";
end
