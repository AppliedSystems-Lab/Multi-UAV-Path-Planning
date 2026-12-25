function fig = showCoordinatedFlights(map3D,result,playbackRate)
%SHOWCOORDINATEDFLIGHTS Replay the selected ENU schedule above the survey.
% Pass zero for a static view at closest approach.
arguments
    map3D (1,1) occupancyMap3D
    result (1,1) struct
    playbackRate (1,1) double {mustBeFinite,mustBeNonnegative} = 4
end
before = result.Before;
flight = result.After;
if isempty(flight)
    flight = before;
    label = "Unresolved conflict";
elseif isfield(flight,"Delays") && numel(flight.Delays) == 3
    label = sprintf("Departures [%g, %g, %g] s",flight.Delays);
else
    label = sprintf("UAV 2 delay %g s",flight.Delay);
end

fig = figure(Name="Budapest | RRT* coordination",Position=[60 80 1140 545]);
theme(fig,"light");
layout = tiledlayout(fig,1,2,Padding="compact",TileSpacing="compact");
mapAx = nexttile(layout);
show(map3D,Parent=mapAx,SearchDepth=15);
hold(mapAx,"on");
axis(mapAx,"equal");
view(mapAx,[-20 60]);
xlim(mapAx,[-140 150]);
ylim(mapAx,[-120 140]);
xlabel(mapAx,"East (m)");
ylabel(mapAx,"North (m)");
zlabel(mapAx,"Up (m)");
colormap(mapAx,gray(128)*0.45+0.45);
colors = [0.02 0.30 0.69; 0.83 0.23 0.04; 0.44 0.08 0.65];
if isfield(flight,"Positions")
    routes = flight.Positions;
else
    routes = {flight.Position1,flight.Position2};
end
count = numel(routes);
lines = gobjects(1,count);
markers = gobjects(1,count);
for k = 1:count
    p = routes{k};
    lines(k) = plot3(mapAx,p(:,1),p(:,2),p(:,3),Color=colors(k,:),LineWidth=2);
    markers(k) = plot3(mapAx,p(1,1),p(1,2),p(1,3),"o",MarkerSize=10, ...
        MarkerFaceColor=colors(k,:),MarkerEdgeColor="white",LineWidth=1.5);
end
legend(mapAx,lines,"UAV " + (1:count),Location="southoutside",Orientation="horizontal");
mapTitle = title(mapAx,label);

ax = nexttile(layout);
plot(ax,before.Time,before.Separation,Color=[0.6 0.28 0.12],LineWidth=1.6, ...
    DisplayName="Simultaneous departures");
hold(ax,"on");
plotEnd = flight.Time(end);
if isfield(result,"PairOnly")
    pair = result.PairOnly;
    plotEnd = max(plotEnd,pair.Time(end));
    plot(ax,pair.Time,pair.Separation,":",Color=colors(3,:),LineWidth=1.8, ...
        DisplayName="Only UAVs 1 and 2 scheduled");
end
if ~isempty(result.After) && ~isequal(before,flight)
    plot(ax,flight.Time,flight.Separation,Color=colors(1,:),LineWidth=2,DisplayName=label);
end
yline(ax,result.Threshold,"--",DisplayName=sprintf("%g m threshold",result.Threshold));
cursor = xline(ax,0,Color=[0.4 0.4 0.4],HandleVisibility="off");
dot = plot(ax,0,flight.Separation(1),"ko",MarkerFaceColor="white",HandleVisibility="off");
title(ax,sprintf("Closest approach %.2f m at %.2f s",flight.Minimum,flight.ClosestTime));
xlabel(ax,"Time from first departure (s)");
if count == 3
    ylabel(ax,"Distance between the closest pair (m)");
else
    ylabel(ax,"Separation (m)");
end
xlim(ax,[0 plotEnd]);
grid(ax,"on");
legend(ax,Location="southoutside");

% Frame rendering can be slower than the simulation. Skip late frames while
% keeping both markers and the separation cursor on the same clock.
closest = find(flight.Time == flight.ClosestTime,1);
if playbackRate > 0
    drawnow
    clockStart = tic;
    frame = 1;
    while isgraphics(fig)
        drawFrame(frame);
        drawnow
        if frame == numel(flight.Time)
            break
        end
        pause(max(0,flight.Time(frame+1)/playbackRate-toc(clockStart)));
        frame = find(flight.Time <= toc(clockStart)*playbackRate,1,"last");
    end
end
if isgraphics(fig)
    drawFrame(closest);
end

    function drawFrame(index)
        for vehicle = 1:count
            point = routes{vehicle}(index,:);
            set(markers(vehicle),XData=point(1),YData=point(2),ZData=point(3));
        end
        cursor.Value = flight.Time(index);
        set(dot,XData=flight.Time(index),YData=flight.Separation(index));
        mapTitle.String = sprintf("%s  |  t = %.2f s",label,flight.Time(index));
    end
end
