function fig = showTimingTrials(trials,limitedFleet)
%SHOWTIMINGTRIALS Compare the same disturbances and inspect one speed profile.
fig = figure(Name="Budapest | Timing robustness",Position=[60 80 1140 490]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
ax = nexttile(layout);
hold(ax,"on");
colors = [0.25 0.32 0.45; 0.80 0.31 0.06; 0.00 0.45 0.44];
models = ["Linear","Limited","Retimed"];
labels = ["Constant speed","Stop and turn","Stop and turn, rescheduled"];
flight = limitedFleet.After;
if isempty(flight)
    flight = limitedFleet.Original;
    models = models(1:2);
end
for k = 1:numel(models)
    distances = sort(trials.(models(k)+"Min_m"));
    count = nnz(distances < limitedFleet.Threshold);
    stairs(ax,[0; distances],0:height(trials),Color=colors(k,:),LineWidth=1.8, ...
        DisplayName=sprintf("%s (%d below)",labels(k),count));
end
xline(ax,limitedFleet.Threshold,"--",sprintf("%g m",limitedFleet.Threshold), ...
    LabelOrientation="horizontal",HandleVisibility="off");
title(ax,sprintf("Closest pass across %d trials",height(trials)));
xlabel(ax,"Minimum separation (m)");
ylabel(ax,"Trials at or below this distance");
xlim(ax,[0 Inf]);
grid(ax,"on");
legend(ax,Location="southeast");

ax = nexttile(layout);
p = flight.Profiles(1);
speed = vecnorm(p.Velocity,2,2);
plot(ax,p.Time,speed,Color=colors(3,:),LineWidth=2);
hold(ax,"on");
turns = find(speed(1:end-1)==0 & speed(2:end)==0 & p.Time(1:end-1)>0);
for k = turns'
    plot(ax,p.Time(k:k+1),[0 0],Color=colors(2,:),LineWidth=5);
end
title(ax,sprintf("UAV 1 at nominal speed | %g s wait",flight.Delays(1)));
xlabel(ax,"Time (s)");
ylabel(ax,"Speed (m/s)");
ylim(ax,[-0.5 max(speed)+1.5]);
xlim(ax,[0 p.Time(end)]);
grid(ax,"on");
if ~isempty(turns)
    legend(ax,["Flight speed","Turning in place"],Location="northeast");
end
end
