function [example,fig] = verifyDeliveryRequests()
%VERIFYDELIVERYREQUESTS Replay the Budapest inputs without assigning UAVs.
% Request the second output to plot the arrival and deadline windows.
[s,sv] = budapestDeliveryScenario();
[fixed,sites] = budapestDeliveryRequests(s);
seeded = budapestDeliveryRequests(s,Seed=42);
repeat = budapestDeliveryRequests(s,Seed=42);
assert(isequal(seeded,repeat))
assert(isequal(histcounts(seeded.Arrival_s,0:600:1800),[2 8 2]))

% The simulator owns the clock. Each queue rule receives only the rows
% that have arrived since the previous tick, never the shift or its seed.
compareRules(fixed,fixed,sites,sv)
compareRules(seeded,repeat,sites,sv)

% Inspect the whole catalogue once, independent of which pairs seed 42 drew.
% This checks individual routes and reserves, not simultaneous fleet use.
s.Payload_kg = 2;
for p = find(startsWith(sites.SiteID,"P"))'
    for d = find(startsWith(sites.SiteID,"D"))'
        s.Pickup_m = sites.PositionENU_m(p,:);
        s.Destination_m = sites.PositionENU_m(d,:);
        plan = dispatchDelivery(s,sv);
        assert(plan.Delivered && ~plan.ReserveViolation)
    end
end
example = struct("Fixed",fixed,"Seeded",seeded,"Sites",sites);
if nargout>1
    fig = figure(Name="Budapest | Delivery requests",Position=[60 80 1140 490]);
    theme(fig,"light")
    layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="loose");
    title(layout,"Budapest delivery requests")
    plotWindows(nexttile(layout),fixed,"Five overlapping requests",15)
    plotWindows(nexttile(layout),seeded,"Seed 42  |  12 requests",40)
end
end

function compareRules(first,second,sites,sv)
[fifo,bad] = deliveryRequestStream(first,sites,sv);
[earliest,otherBad] = deliveryRequestStream(second,sites,sv);
assert(isempty(bad) && isempty(otherBad))
last = -Inf;
differentOrder = false;
for now = 0:120:1800
    a = fifo(now);
    b = earliest(now);
    expected = first(first.Arrival_s>last & first.Arrival_s<=now,:);
    assert(isequal(a,b) && isequal(a(:,first.Properties.VariableNames),expected))
    byArrival = sortrows(a,["Arrival_s","RequestID"]);
    byDeadline = sortrows(b,["Deadline_s","RequestID"]);
    differentOrder = differentOrder || ~isequal(byArrival.RequestID,byDeadline.RequestID);
    last = now;
end
assert(differentOrder && isempty(fifo(1800)) && isempty(earliest(1800)))
end

function plotWindows(ax,r,heading,limit)
hold(ax,"on")
if limit>30
    xregion(ax,10,20,FaceColor=[0.35 0.53 0.72],FaceAlpha=0.12)
end
colors = [0 0.41 0.41;0.80 0.30 0.04];
for k = 1:height(r)
    color = colors(1+(r.Priority(k)=="urgent"),:);
    times = [r.Arrival_s(k) r.Deadline_s(k)]/60;
    plot(ax,times,[k k],Color=color,LineWidth=2.5)
    plot(ax,times(1),k,"o",MarkerFaceColor=color,MarkerEdgeColor=color)
    plot(ax,times(2),k,"|",Color=color,MarkerSize=10,LineWidth=1.5)
end
ax.YDir = "reverse";
yticks(ax,1:height(r))
yticklabels(ax,r.RequestID)
ylim(ax,[0.4 height(r)+0.6])
xlim(ax,[0 limit])
ax.XGrid = "on";
title(ax,heading)
xlabel(ax,"Minutes from shift start")
end
