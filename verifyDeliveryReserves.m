function [summary,fig] = verifyDeliveryReserves()
%VERIFYDELIVERYRESERVES Reproduce targeted dispatch and diversion decisions.
% With one output this runs headlessly. Request the second for the plot.
[s,sv] = budapestDeliveryScenario();
reserve = 24;
base = runDeliveryMission(s,sv);
boundary = base.Energy.Used_Wh+reserve;
heavy = s;
heavy.Payload_kg = 2.1;
detour = {'Reserve_Wh',reserve,'DetourEN_m',[30 70]};
readings = [nan(6,1);34;29;23];
names = ["Round trip";"Exact boundary";"Undercharged";"Overweight"; ...
    "Detour refused";"Detour completed";"Low reading";"No reachable pad";"Reserve breach"];
flights = [dispatchDelivery(s,sv,Reserve_Wh=reserve); ...
    dispatchDelivery(s,sv,Reserve_Wh=reserve,Initial_Wh=boundary); ...
    dispatchDelivery(s,sv,Reserve_Wh=reserve,Initial_Wh=boundary-0.01); ...
    dispatchDelivery(heavy,sv,Reserve_Wh=reserve); ...
    dispatchDelivery(s,sv,detour{:},Initial_Wh=55.5); ...
    dispatchDelivery(s,sv,detour{:},Initial_Wh=60); ...
    dispatchDelivery(s,sv,detour{:},Initial_Wh=60,Measured_Wh=readings(7)); ...
    dispatchDelivery(s,sv,detour{:},Initial_Wh=60,Measured_Wh=readings(8)); ...
    dispatchDelivery(s,sv,detour{:},Initial_Wh=60,Measured_Wh=readings(9))];
summary = table(names,[flights.Initial_Wh]',[flights.Reserve_Wh]',readings,[flights.Dispatched]', ...
    [flights.Outcome]',[flights.Reason]',[flights.Remaining_Wh]',[flights.ReserveViolation]', ...
    VariableNames=["Case","Initial_Wh","Reserve_Wh","Measured_Wh","Dispatched","Outcome","Reason", ...
    "Remaining_Wh","ReserveViolation"]);
assert(isequal(summary.Outcome,["delivered";"delivered";"deferred";"rejected"; ...
    "aborted";"delivered";"aborted";"unresolved";"unresolved"]))
assert(abs(flights(2).Remaining_Wh-reserve)<1e-10)
assert(isequal(find(summary.ReserveViolation),9))
assert(flights(5).Checks.Stage(2)=="detour" && ~flights(5).Checks.Approved(2))
assert(flights(7).Checks.Stage(3)=="waypoint" && ~flights(7).Checks.Approved(3))
for k = find(summary.Dispatched)'
    p = flights(k);
    assert(all(diff(p.Trace.Remaining_Wh)<=0))
    if p.Outcome=="unresolved"
        assert(p.Motion.Phase(end)=="unresolved" && ~p.Delivered)
    else
        assert(p.Motion.Phase(end)=="landed" && ~p.ReserveViolation)
        assert(norm(p.Motion.VelocityENU_mps(end,:))<1e-8)
        if p.Outcome=="aborted"
            assert(~p.Delivered && p.Motion.Payload_kg(end)==s.Payload_kg)
            assert(norm(p.Motion.PositionENU_m(end,:)-s.Pickup_m)<1e-8)
        end
    end
end
if nargout>1
    fig = plotReadings(flights(6:9));
end
end

function fig = plotReadings(flights)
fig = figure(Name="Budapest | Reserve decisions",Position=[60 80 1050 440]);
theme(fig,"light")
ax = axes(fig);
hold(ax,"on")
colors = [0 0.41 0.41;0.13 0.34 0.68;0.76 0.35 0;0.72 0.1 0.2];
labels = ["Depot landing","Pickup landing","No reachable pad","Below reserve"];
reserve = flights(1).Reserve_Wh;
yline(ax,reserve,"--",sprintf("%.0f Wh reserve",reserve),LabelHorizontalAlignment="left")
review = flights(2).Checks.Time_s(3);
xline(ax,review,":","Battery reading",LabelOrientation="horizontal")
for k = 1:numel(flights)
    trace = flights(k).Trace;
    t = trace.Time_s;
    wh = trace.Remaining_Wh;
    if k==1
        plot(ax,t,wh,Color=colors(k,:),LineWidth=2.5)
    else
        % A revised reading is a step in the estimate, not flight power.
        use = t>=review;
        plot(ax,t(use),wh(use),Color=colors(k,:),LineWidth=2.5)
        plot(ax,review,wh(find(use,1)),"o",MarkerEdgeColor=colors(k,:),MarkerFaceColor="white")
    end
    plot(ax,t(end),wh(end),"o",MarkerFaceColor=colors(k,:),MarkerEdgeColor="white",MarkerSize=9)
    align = "left";
    offset = 3;
    if k==3
        align = "right";
        offset = -3;
    end
    text(ax,t(end)+offset,wh(end),sprintf("%s (%.2f Wh)",labels(k),wh(end)), ...
        Color=colors(k,:),FontWeight="bold",HorizontalAlignment=align)
end
title(ax,"Budapest detour from a 60 Wh start")
xlabel(ax,"Mission time (s)")
ylabel(ax,"Remaining charge (Wh)")
xlim(ax,[0 300])
ylim(ax,[18 64])
grid(ax,"on")
end
