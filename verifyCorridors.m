function [summary,log,fig] = verifyCorridors()
%VERIFYCORRIDORS Compare departure scheduling and exclusive corridor use.
% Replay each disturbance from the original schedule at the same clock time.
[s,sv] = budapestDeliveryScenario();
h = s.CruiseUp_m+10;
routes = {[-40 -10;-24 0;24 0;40 -20];[40 10;24 0;-24 0;-40 20]; ...
    [0 -40;0 -24;0 24;0 40]};
for k = 1:numel(routes)
    routes{k}(:,3) = h;
end
jobs = table([11;32;75],routes,[0;3;30],[70;70;70],[8;8;8],[1;1;1], ...
    VariableNames=["UAV","Route_m","Earliest_s","Latest_s","Speed_mps","Priority"]);
% Segment 1 covers the crossing. Segments 2 and 3 cover its two approaches.
bounds = [-18 18 -18 18 h-5 h+5;-22 -18 -6 6 h-5 h+5;18 22 -6 6 h-5 h+5];
closure = [1 2 19];
urgent = jobs;
urgent.Priority(3) = 2;
cases = ["Open","Closure","Closure + urgent"];
policies = ["Departures","Reserved"];
rows = cell(3,2);
events = cell(3,2);
traces = cell(1,2);
for j = 1:2
    air = flightCorridors(sv,bounds,Margin_m=4,Exclusive=j==2);
    base = scheduleFleet(jobs,18,Corridors=air);
    closed = flightCorridors(sv,bounds,Margin_m=4,Exclusive=j==2,Closures_s=closure);
    args = {'Previous',base,'Now_s',closure(2),'Corridors',closed};
    runs = {base,scheduleFleet(jobs,18,args{:}),scheduleFleet(urgent,18,args{:})};
    for i = 1:numel(runs)
        p = runs{i};
        [t,gap] = auditReplay(p);
        if i==3
            traces{j} = [t gap];
        end
        a = p.Schedule;
        assert(all(isfinite(a.Finish_s)) && p.Minimum_m>=p.Required_m)
        wait = a.Launch_s-jobs.Earliest_s;
        hover = cellfun(@(v) sum(v(:,2)),p.Jobs.Holds);
        last = max(a.Finish_s);
        rows{i,j} = table(cases(i),policies(j),sum(wait),sum(hover), ...
            wait(2),wait(3),last,nnz(a.Finish_s<=60),60*height(a)/last,p.Minimum_m, ...
            VariableNames=["Scenario","Policy","LaunchWait_s","Hold_s","WestWait_s", ...
            "NorthWait_s","Finish_s","CompletedBy60s","FlightsPerMinute","Minimum_m"]);
        e = p.Crossings;
        e.Scenario = repmat(cases(i),height(e),1);
        e.Policy = repmat(policies(j),height(e),1);
        events{i,j} = e;
    end
    assert(runs{3}.Schedule.Launch_s(3)<runs{2}.Schedule.Launch_s(3))
end
summary = vertcat(rows{:});
log = vertcat(events{:});
if nargout>2
    fig = plotCrossing(events,closure,traces,policies);
end
end

function [t,gap] = auditReplay(p)
% Sample the actual planned motion, independently of the booking ledger.
% Also include the exact continuous closest times from the pairwise audit.
t = unique([(0:0.001:max(p.Schedule.Finish_s))';p.Separation.ClosestTime_s]);
x = arrayfun(@(q) statesAt(q,t),p.Profiles,UniformOutput=false);
gap = inf(size(t));
air = p.Corridors;
for i = 1:numel(x)
    for j = i+1:numel(x)
        gap = min(gap,vecnorm(x{i}-x{j},2,2));
    end
end
assert(abs(min(gap)-p.Minimum_m)<1e-8 && min(gap)>=p.Required_m)
for id = 1:size(air.Bounds,1)
    b = air.Bounds(id,:);
    count = zeros(size(t));
    for i = 1:numel(x)
        inside = all(x{i}>=b(1:2:5) & x{i}<=b(2:2:6),2);
        count = count+inside;
        visits = p.Crossings(p.Crossings.Segment==id & p.Crossings.UAV==p.Jobs.UAV(i),:);
        recorded = any(t>=visits.Enter_s'-1e-9 & t<=visits.Exit_s'+1e-9,2);
        assert(isequal(inside,recorded),"Crossing times disagree with the replay.")
    end
    if air.Exclusive
        assert(all(count<=1),"Two aircraft occupied the same segment.")
    end
    for c = air.Closures_s(air.Closures_s(:,1)==id,:)'
        assert(~any(count(t>=c(2) & t<c(3))),"An aircraft entered a closed segment.")
    end
end
end

function fig = plotCrossing(events,closure,traces,policies)
fig = figure(Name="Budapest | Shared crossing",Position=[60 80 1100 640]);
theme(fig,"light")
layout = tiledlayout(fig,2,1,Padding="compact",TileSpacing="compact");
ax = nexttile(layout);
hold(ax,"on")
colors = [0 0.41 0.41;0.80 0.31 0.04;0.25 0.37 0.68];
rectangle(ax,Position=[closure(2) 0.5 diff(closure(2:3)) 6], ...
    FaceColor=[0.98 0.9 0.89],EdgeColor="none")
text(ax,mean(closure(2:3)),3,"Closed",HorizontalAlignment="center",Color=[0.6 0.12 0.12])
ids = [11 32 75];
for j = 1:2
    e = events{3,j};
    for k = 1:3
        r = e(e.Segment==1 & e.UAV==ids(k),:);
        y = 3*(j-1)+k;
        rectangle(ax,Position=[r.Enter_s y-0.32 r.Exit_s-r.Enter_s 0.64], ...
            FaceColor=colors(k,:),EdgeColor="none")
    end
end
ax.YDir = "reverse";
yticks(ax,1:6)
yticklabels(ax,["11 east","32 west","75 urgent","11 east","32 west","75 urgent"])
ylim(ax,[0.5 6.5])
yline(ax,3.5,":",Color=[0.5 0.5 0.5])
title(ax,"Budapest  |  Time inside the central crossing")
subtitle(ax,"Top three lanes use departure scheduling. Bottom three require exclusive access.")
ax2 = nexttile(layout);
hold(ax2,"on")
for j = 1:2
    plot(ax2,traces{j}(:,1),traces{j}(:,2),LineWidth=1.6,Color=colors(j,:))
end
yline(ax2,18,"--","18 m minimum",LabelHorizontalAlignment="left")
title(ax2,"Distance between the closest pair")
legend(ax2,policies,Location="north",Orientation="horizontal")
ylabel(ax2,"Separation (m)")
xlabel(ax2,"Seconds from first launch")
for a = [ax ax2]
    xlim(a,[0 60])
    a.XGrid = "on";
end
end
