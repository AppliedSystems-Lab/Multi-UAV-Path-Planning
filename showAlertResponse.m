function fig = showAlertResponse(row,log)
%SHOWALERTRESPONSE Plot one accepted response against its original flight.
if height(row)~=1 || row.Trial~=log.Trial || ~isfield(log,"Response") || ...
        ~ismember(log.Response.Action,["brake","divert"])
    error("UAV:Response:Plot","Select one replay with an accepted brake or diversion.")
end
fig = figure(Name="Budapest | In-flight response",Position=[60 80 1100 460]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
title(layout,sprintf("Budapest   |   Trial %d, obstacle seed %d",row.Trial,row.ObstacleSeed))
speed = nexttile(layout);
gap = nexttile(layout);
hold(speed,"on")
hold(gap,"on")
flights = {log.Flight,log.Response.Flight};
colors = [0.75 0.27 0.07; 0 0.40 0.39];
labels = ["Original flight","With response"];
starts = [log.Truth.StartTime];
positions = vertcat(log.Truth.Position);
velocities = vertcat(log.Truth.Velocity);
window = [max(starts(1),row.FirstAlert_s-2) max(row.UpdatedFinish_s,row.ResponseFinish_s)];
for j = 1:2
    f = flights{j};
    actual = evaluateWindTrial(f,row.Seed,ReferenceDurations=log.ReferenceDurations_s);
    keep = actual.Time>=window(1);
    t = actual.Time(keep);
    [~,v] = statesAt(f.Profiles(1),t);
    idx = discretize(t,[starts Inf]);
    obstacle = positions(idx,:)+(t-reshape(starts(idx),[],1)).*velocities(idx,:);
    distances = inf(size(t));
    for k = 1:numel(f.Profiles)
        path = actual.Combined.Positions{k};
        distances = min(distances,vecnorm(path(keep,:)-obstacle,2,2));
    end
    plot(speed,t,vecnorm(v,2,2),LineWidth=2,Color=colors(j,:),DisplayName=labels(j))
    plot(gap,t,distances,LineWidth=2,Color=colors(j,:),DisplayName=labels(j))
    [d,m] = min(distances);
    plot(gap,t(m),d,"o",MarkerFaceColor=colors(j,:),Color="w",HandleVisibility="off")
    text(gap,t(m),d-0.8,sprintf("%.2f m",d),Color=colors(j,:), ...
        HorizontalAlignment="center",VerticalAlignment="top",FontWeight="bold")
end
title(speed,"UAV 1 reference speed")
title(gap,"Closest drone to the moving obstacle")
ylabel(speed,"Speed (m/s)")
ylabel(gap,"Separation (m)")
yline(gap,10,"--","10 m minimum",LabelHorizontalAlignment="left",HandleVisibility="off")
ylim(gap,[0 max(ylim(gap))])
for ax = [speed gap]
    xlim(ax,window)
    grid(ax,"on")
    xlabel(ax,"Simulation time (s)")
    xline(ax,row.FirstAlert_s,":","Alert",HandleVisibility="off")
    legend(ax,Location="southoutside",Orientation="horizontal")
end
end
