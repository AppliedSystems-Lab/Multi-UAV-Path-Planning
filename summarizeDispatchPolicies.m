function [summary,pairs,fig] = summarizeDispatchPolicies(runs,orders)
%SUMMARIZEDISPATCHPOLICIES Compare like-for-like orders from compareDispatchPolicies.
% All differences are urgent-first minus deadline-first. Response and
% lateness differences use only requests delivered under both policies.
arguments
    runs table
    orders table
end
rules = ["urgent-first","deadline-first"];
trials = cell(1,2);
logs = cell(1,2);
for k = 1:2
    trials{k} = sortrows(runs(runs.Policy==rules(k),:),"Seed");
    logs{k} = sortrows(orders(orders.Policy==rules(k),:),["Seed","RequestID"]);
end
u = trials{1};
d = trials{2};
a = logs{1};
b = logs{2};
keys = ["Seed","RequestID","Arrival_s","PickupID","DestinationID","Payload_kg","Priority","Deadline_s"];
if isempty(u) || height(runs)~=2*height(u) || ~isequal(u.Seed,d.Seed) || ...
        numel(unique(u.Seed))~=height(u) || height(orders)~=2*height(a) || ...
        ~isequal(a(:,keys),b(:,keys)) || ~isequal(unique(a.Seed),u.Seed) || ...
        height(unique(a(:,["Seed","RequestID"])))~=height(a)
    error("UAV:Policy:Pairing","Each seed and request must have exactly one matched result per policy.")
end
summary = [totals(u,a);totals(d,b)];
both = a.Status=="delivered" & b.Status=="delivered";
urgent = a.Priority=="urgent";
group = findgroups(a.Seed);
pairs = table(u.Seed,logical(u.InjectedDelivered),logical(d.InjectedDelivered), ...
    u.InjectedResponse_s-d.InjectedResponse_s,u.Unserved-d.Unserved, ...
    u.OnTime-d.OnTime,u.UrgentUnserved-d.UrgentUnserved, ...
    u.OrdinaryUnserved-d.OrdinaryUnserved,u.WhPerDelivery-d.WhPerDelivery, ...
    u.ReserveBreaches-d.ReserveBreaches,VariableNames=["Seed","InjectedUrgentFirst", ...
    "InjectedDeadlineFirst","InjectedResponseDelta_s","UnservedDelta","OnTimeDelta", ...
    "UrgentUnservedDelta","OrdinaryUnservedDelta","WhPerDeliveryDelta","ReserveBreachDelta"]);
[pairs.CommonUrgent,pairs.UrgentResponseDelta_s] = matched(group,both & urgent,a.Response_s-b.Response_s);
[pairs.CommonOrdinary,pairs.OrdinaryLatenessDelta_s] = matched(group,both & ~urgent,a.Late_s-b.Late_s);
if nargout>2
    fig = plotOutcomes(logs);
end
end

function [count,delta] = matched(group,mask,values)
count = accumarray(group,double(mask));
values(~mask) = 0;
delta = accumarray(group,values)./count; % NaN if no shared deliveries
end

function row = totals(r,o)
done = o.Status=="delivered";
special = o.RequestID=="URG-001";
urgent = o.Priority=="urgent";
group = findgroups(o.Seed);
if ~isequal(o.Seed(special),r.Seed) || ~isequal(done(special),logical(r.InjectedDelivered)) || ...
        ~isequaln(o.Response_s(special),r.InjectedResponse_s) || ...
        any(accumarray(group,double(done))~=r.Delivered | accumarray(group,double(~done))~=r.Unserved)
    error("UAV:Policy:Logs","Shift outcomes do not match the order log.")
end
row = table(r.Policy(1),height(r),height(o),nnz(done),nnz(~done),nnz(o.OnTime), ...
    nnz(special & done),nnz(special & o.OnTime),mean(o.Response_s(special & done)), ...
    nnz(urgent & done),nnz(urgent & ~done),mean(o.Response_s(urgent & done)), ...
    nnz(~urgent & done),nnz(~urgent & ~done),mean(o.Late_s(~urgent & done)), ...
    mean(o.Flight_Wh(done)),sum(r.ReserveBreaches),min(r.MinSeparation_m), ...
    VariableNames=["Policy","Shifts","Requests","Delivered","Unserved","OnTime", ...
    "InjectedDelivered","InjectedOnTime","InjectedResponse_s","UrgentDelivered", ...
    "UrgentUnserved","UrgentResponse_s","OrdinaryDelivered","OrdinaryUnserved", ...
    "OrdinaryLateness_s","WhPerDelivery","ReserveBreaches","MinSeparation_m"]);
end

function fig = plotOutcomes(logs)
fig = figure(Name="Budapest | Queue policies",Position=[60 80 1050 510]);
theme(fig,"light")
ax = axes(fig);
hold(ax,"on")
counts = zeros(6,3);
for k = 1:2
    o = logs{k};
    sets = [o.RequestID=="URG-001",o.Priority=="urgent",o.Priority=="standard"];
    delivered = o.Status=="delivered";
    counts(k:2:end,:) = double(sets)'*double([logical(o.OnTime),delivered & ~o.OnTime,~delivered]);
end
denom = sum(counts,2);
widths = 100*counts./denom;
y = [1 2 4 5 7 8];
bars = barh(ax,y,widths,0.72,"stacked",EdgeColor="none");
colors = [0 0.41 0.41;0.76 0.31 0.05;0.32 0.39 0.48];
for j = 1:3
    bars(j).FaceColor = colors(j,:);
    center = sum(widths(:,1:j),2)-widths(:,j)/2;
    for i = find(widths(:,j)>=4)'
        text(ax,center(i),y(i),string(counts(i,j)),Color="white", ...
            FontWeight="bold",HorizontalAlignment="center")
    end
end
ax.YDir = "reverse";
yticks(ax,y)
yticklabels(ax,["Injected   /   urgent first","Injected   /   deadline first", ...
    "All urgent   /   urgent first","All urgent   /   deadline first", ...
    "Standard   /   urgent first","Standard   /   deadline first"])
xlim(ax,[0 100])
ylim(ax,[0.3 8.7])
xtickformat(ax,"%g%%")
title(ax,sprintf("Budapest  |  %d matched shifts per policy",denom(1)))
subtitle(ax,"Bar lengths show shares. Labels count orders. All urgent orders include the injected request.")
legend(ax,bars,["On time","Late","Unserved"],Location="southoutside",Orientation="horizontal")
end
