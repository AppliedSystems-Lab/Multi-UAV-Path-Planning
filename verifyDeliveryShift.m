function [shift,fig] = verifyDeliveryShift()
%VERIFYDELIVERYSHIFT Replay the 30-minute Budapest shift and audit assignments.
% Request the second output to draw the schedule and closest approaches.
[s,sv] = budapestDeliveryScenario();
homes = [s.Depot_m;-10 -70 s.Depot_m(3);50 -70 s.Depot_m(3)];
[requests,sites] = budapestDeliveryRequests(s,Seed=42);
shift = runDeliveryShift(s,sv,requests,sites,homes);
repeat = runDeliveryShift(s,sv,flipud(requests),sites,homes);
assert(isequaln(shift,repeat),"Changing input row order changed dispatch.")
o = shift.Orders;
a = shift.Attempts;
assert(isequal(sort(o.RequestID),sort(requests.RequestID)))
assert(sum(shift.Summary{1,1:5})==height(requests))
assert(all(o.Wait_s(o.Status=="delivered")>=0))
assert(all(shift.Aircraft.Remaining_Wh>=shift.Reserve_Wh))
assert(shift.Minimum_m>=shift.Required_m)
assert(any(a.Decision=="separation") && any(a.Decision=="busy"))
for k = 1:3
    trips = sortrows(o(o.UAV==k,:),"Launch_s");
    assert(height(trips)>=2 && all(trips.Launch_s(2:end)>=trips.Landing_s(1:end-1)))
    assert(all(diff(trips.ReturnCharge_Wh)<0) && all(trips.ReturnCharge_Wh>=shift.Reserve_Wh))
    for j = 1:height(trips)
        row = trips(j,:);
        candidates = a(a.Time_s==row.Launch_s & a.RequestID==row.RequestID,:);
        [drop,idx] = min(candidates.PredictedDropoff_s,[],"omitnan");
        assert(nnz(candidates.Decision=="assigned")==1)
        assert(candidates.UAV(idx)==k && drop==row.Dropoff_s)
    end
end
if nargout>1
    fig = plotShift(shift);
end
end

function fig = plotShift(shift)
fig = figure(Name="Budapest | Three UAVs",Position=[60 80 1140 570]);
theme(fig,"light")
layout = tiledlayout(fig,2,1,Padding="compact",TileSpacing="compact");
ax = nexttile(layout);
hold(ax,"on")
teal = [0 0.41 0.41];
orange = [0.8 0.3 0.04];
grey = [0.66 0.73 0.79];
red = [0.69 0.12 0.18];
o = shift.Orders;
for j = 1:height(o)
    label = extractAfter(o.RequestID(j),"BUD-");
    if isnan(o.UAV(j))
        x = o.Arrival_s(j)/60;
        plot(ax,x,4,"x",Color=red,LineWidth=2,MarkerSize=8)
        text(ax,x-0.25,4,label,Color=red,HorizontalAlignment="right",FontWeight="bold")
        continue
    end
    k = o.UAV(j);
    t = [o.Launch_s(j) o.Dropoff_s(j) o.Landing_s(j)]/60;
    color = teal;
    if ~o.OnTime(j)
        color = orange;
    end
    rectangle(ax,Position=[t(1) k-0.29 t(2)-t(1) 0.58],FaceColor=color,EdgeColor="none")
    rectangle(ax,Position=[t(2) k-0.29 t(3)-t(2) 0.58],FaceColor=grey,EdgeColor="none")
    text(ax,mean(t(1:2)),k,label,Color="white",HorizontalAlignment="center",FontWeight="bold")
end
ax.YDir = "reverse";
yticks(ax,1:4)
yticklabels(ax,["UAV 1","UAV 2","UAV 3","Unserved"])
ylim(ax,[0.5 4.5])
xlim(ax,[0 shift.Duration_s/60])
ax.XGrid = "on";
title(ax,"Budapest dispatch  |  Seed 42")
subtitle(ax,"Teal = on time     Orange = late     Grey = return to pad     Red crosses = unserved arrivals")

ax = nexttile(layout);
hold(ax,"on")
% Include the exact continuous minima even between the plotted samples.
t = unique([(0:0.25:shift.Duration_s)';shift.Separation.ClosestTime_s]);
xyz = arrayfun(@(p) statesAt(p,t),shift.Profiles,UniformOutput=false);
distance = min([vecnorm(xyz{1}-xyz{2},2,2) vecnorm(xyz{1}-xyz{3},2,2) ...
    vecnorm(xyz{2}-xyz{3},2,2)],[],2);
plot(ax,t/60,distance,LineWidth=1.5,Color=teal)
yline(ax,shift.Required_m,"--","18 m required",Color=red,LabelHorizontalAlignment="left")
[minimum,index] = min(distance);
plot(ax,t(index)/60,minimum,"o",MarkerFaceColor=orange,MarkerEdgeColor="white")
title(ax,sprintf("Closest pair over time  |  Minimum %.2f m",minimum))
xlim(ax,[0 shift.Duration_s/60])
ylim(ax,[0 max(distance)+10])
ylabel(ax,"Separation (m)")
xlabel(ax,"Minutes from shift start")
grid(ax,"on")
end
