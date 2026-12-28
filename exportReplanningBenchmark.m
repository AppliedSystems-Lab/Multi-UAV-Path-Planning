function [summary,fig] = exportReplanningBenchmark(rows)
%EXPORTREPLANNINGBENCHMARK Write only v1 artifacts, preserving prior studies.
summary = summarizeReplanning(rows);
sets = ["Primary","Validation","Fresh"];
policies = ["Monitor";"Response";"Recovery";"Outage"];
assert(height(summary)==12 && all(summary.Trials==100))
for name = sets
    assert(isequal(sort(summary.Policy(summary.Set==name)),sort(policies)))
end
fig = comparisonFigure(rows,summary,sets);
root = fullfile(fileparts(mfilename("fullpath")),"Results");
prefix = "Budapest_Benchmark_v1_";
for name = sets
    writetable(rows(rows.Set==name,:),fullfile(root,prefix+name+".csv"))
end
writetable(summary,fullfile(root,prefix+"Summary.csv"))
exportgraphics(fig,fullfile(root,"figures",prefix+"Comparison.png"),Resolution=140)
end

function fig = comparisonFigure(rows,summary,sets)
fig = figure(Name="Budapest | Replanning benchmark",Position=[60 80 1190 510]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="loose");
title(layout,"Budapest  |  Three sets of 100 matched flights")
ax = nexttile(layout);
group = ["Monitor","Recovery","Outage"];
labels = ["Monitor","Recovery","5 s outage"];
counts = zeros(9,4);
ticks = strings(9,1);
for j = 1:3
    for k = 1:3
        s = summary(summary.Set==sets(j) & summary.Policy==group(k),:);
        i = 3*(j-1)+k;
        counts(i,:) = [s.Delivered s.Aborted s.Unresolved s.Violations];
        ticks(i) = sets(j)+"  /  "+labels(k);
    end
end
y = [1 2 3 4.5 5.5 6.5 8 9 10];
bars = barh(ax,y,counts,0.78,"stacked",EdgeColor="none");
colors = [0.02 0.41 0.40;0.94 0.69 0.23;0.32 0.39 0.52;0.82 0.18 0.08];
for k = 1:4
    bars(k).FaceColor = colors(k,:);
end
set(ax,YTick=y,YTickLabel=ticks,YDir="reverse",Box="off",FontSize=10)
xlim(ax,[0 100])
ylim(ax,[0.3 10.7])
for i = 1:9
    for k = 1:3
        if counts(i,k)==0
            continue
        end
        c = "white";
        if k==2
            c = "black";
        end
        text(ax,sum(counts(i,1:k))-counts(i,k)/2,y(i),string(counts(i,k)), ...
            Color=c,FontWeight="bold",HorizontalAlignment="center",FontSize=9)
    end
    if counts(i,4)>0
        text(ax,101,y(i),string(counts(i,4)),Color=colors(4,:),FontWeight="bold")
    end
end
title(ax,"Mission outcomes")
xlabel(ax,"Flights per set")
legend(ax,["Delivered","Aborted","Unresolved","Violation"], ...
    Location="southoutside",Orientation="horizontal",FontSize=9)

ax = nexttile(layout);
hold(ax,"on")
grid(ax,"on")
markers = ["o","s","^"];
inks = [0.09 0.32 0.57;0.85 0.32 0.08;0.04 0.53 0.42];
for j = 1:3
    t = rows(rows.Set==sets(j),:);
    original = t(t.Policy=="Monitor",:);
    changed = t(t.Policy=="Recovery" & ismember(t.Reason,["brake","divert"]) ...
        & t.Outcome=="delivered",:);
    [found,idx] = ismember(changed.Trial,original.Trial);
    assert(all(found))
    dx = changed.Finish_s-original.Finish_s(idx);
    dy = changed.ObstacleMin_m-original.ObstacleMin_m(idx);
    scatter(ax,dx,dy,72,inks(j,:),markers(j),"filled",MarkerEdgeColor="white",DisplayName=sets(j))
    if sets(j)=="Validation"
        m = changed.Trial==43;
        if any(m)
            text(ax,dx(m)+0.13,dy(m),"Trial 43",Color=inks(j,:),FontWeight="bold")
        end
    end
end
title(ax,"Accepted maneuvers with uninterrupted reports")
xlabel(ax,"Change in fleet finish time (s)")
ylabel(ax,"Change in obstacle clearance (m)")
xlim(ax,[0 max(6.5,max(xlim(ax)))])
ylim(ax,[min(0,min(ylim(ax))) max(7,max(ylim(ax)))])
legend(ax,Location="southoutside",Orientation="horizontal")
end
