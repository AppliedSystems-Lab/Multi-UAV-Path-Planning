function fig = showDynamicObstacle(result,playbackRate)
%SHOWDYNAMICOBSTACLE Replay the nominal encounter or inspect it at crossing.
arguments
    result (1,1) struct
    playbackRate (1,1) double {mustBeNonnegative,mustBeFinite} = 4
end
track = result.Obstacle;
plan = result.Decision;
if isempty(plan.After)
    error("UAV:Replan:Unresolved","There is no feasible maneuver to replay.")
end
finish = min(track.EndTime,max(plan.After.ArrivalTimes));
t = unique([(track.StartTime:0.05:finish)'; plan.Before.Time; ...
    plan.Predicted.Time; finish]);
object = track.Position+(t-track.StartTime).*track.Velocity;
original = statesAt(result.Nominal.Profiles(1),t);
revised = statesAt(plan.After.Profiles(1),t);
before = vecnorm(original-object,2,2);
after = vecnorm(revised-object,2,2);
blue = [0.23 0.34 0.55];
green = [0 0.44 0.40];
orange = [0.82 0.29 0.06];
fig = figure(Name="Budapest | Moving crossing",Position=[60 80 1140 510]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
ax = nexttile(layout);
hold(ax,"on");
plot(ax,original(:,1),original(:,2),"--",Color=blue,LineWidth=2);
plot(ax,revised(:,1),revised(:,2),Color=green,LineWidth=2);
plot(ax,object(:,1),object(:,2),":",Color=orange,LineWidth=2);
legend(ax,["Original","Replanned","Moving obstacle"],Location="southoutside", ...
    Orientation="horizontal",AutoUpdate="off");
theta = linspace(0,2*pi,100);
circle = result.Threshold*[cos(theta);sin(theta)];
ring = plot(ax,NaN,NaN,Color=orange);
marker = plot(ax,NaN,NaN,"o",MarkerSize=10,MarkerFaceColor=orange,MarkerEdgeColor="white");
uav = plot(ax,NaN,NaN,"o",MarkerSize=10,MarkerFaceColor=green,MarkerEdgeColor="white");
title(ax,"UAV 1 at the nominal crossing");
xlabel(ax,"East (m)");
ylabel(ax,"North (m)");
axis(ax,"equal");
points = [original; revised; object];
xlim(ax,[min(points(:,1))-12 max(points(:,1))+12]);
ylim(ax,[min(points(:,2))-12 max(points(:,2))+12]);
grid(ax,"on");
ax = nexttile(layout);
hold(ax,"on");
% Stop the counterfactual curve at its original fleet finish.
active = t<=max(result.Nominal.ArrivalTimes);
plot(ax,t(active),before(active),"--",Color=blue,LineWidth=2);
plot(ax,t,after,Color=green,LineWidth=2);
yline(ax,result.Threshold,":",sprintf("%g m threshold",result.Threshold),Color=orange);
cursor = xline(ax,t(1),Color=[0.35 0.35 0.35]);
dot = plot(ax,NaN,NaN,"o",MarkerFaceColor=green,MarkerEdgeColor="white",MarkerSize=9);
title(ax,sprintf("Predicted closest pass | %.2f m after %s",plan.Predicted.Minimum,plan.Action));
xlabel(ax,"Time since first departure (s)");
ylabel(ax,"Distance to obstacle (m)");
xlim(ax,[t(1) t(end)]);
grid(ax,"on");
if playbackRate > 0 && fig.Visible == "on"
    started = tic;
    while isgraphics(fig)
        i = find(t<=t(1)+toc(started)*playbackRate,1,"last");
        frame(i);
        drawnow
        if i==numel(t)
            break
        end
        pause(max(0,(t(i+1)-t(1))/playbackRate-toc(started)));
    end
end
if isgraphics(fig)
    frame(find(t==plan.Before.Time,1));
end
    function frame(j)
        set(marker,XData=object(j,1),YData=object(j,2));
        set(ring,XData=object(j,1)+circle(1,:),YData=object(j,2)+circle(2,:));
        set(uav,XData=revised(j,1),YData=revised(j,2));
        cursor.Value = t(j);
        set(dot,XData=t(j),YData=after(j));
    end
end
