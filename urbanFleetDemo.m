function fig = urbanFleetDemo(autoplay)
%URBANFLEETDEMO Explore the measured closest encounter of Budapest day 24001.
% Run urbanFleetDemo at the project root.
% Pass false to start paused. No survey or additional toolboxes required.
arguments
    autoplay (1,1) logical = true
end
folder = fullfile(fileparts(mfilename('fullpath')),'Results');
trace = readtable(fullfile(folder,'Budapest_Day_Encounter.csv'));
t = trace.Time_s;
p = trace{:,4:6};
q = trace{:,8:10};
gap = trace.Distance_m;
assert(all(diff(t)>0) && max(abs(vecnorm(p-q,2,2)-gap))<1e-6 && all(trace.Seed==24001))
navy = [0.05 0.16 0.24];
teal = [0 .45 .40];
orange = [.82 .32 .06];
fig = figure(Name="Budapest   |   Flight replay",NumberTitle="off", ...
    Color="white",Position=[70 100 1120 600],MenuBar="none",ToolBar="none");
theme(fig,"light")
annotation(fig,'textbox',[.042 .89 .92 .09],String="Budapest    /    Two departures from hub 3", ...
    FontSize=18,FontWeight="bold",Color=navy,EdgeColor="none");
ax = axes(fig,Position=[.065 .265 .485 .54]);
hold(ax,"on")
plot3(ax,p(:,1),p(:,2),p(:,3),':',Color=teal)
plot3(ax,q(:,1),q(:,2),q(:,3),':',Color=orange)
trails = gobjects(2,1);
markers = gobjects(2,1);
colors = [teal;orange];
for k = 1:2
    trails(k) = plot3(ax,NaN,NaN,NaN,LineWidth=2.6,Color=colors(k,:));
    markers(k) = plot3(ax,NaN,NaN,NaN,'o',MarkerFaceColor=colors(k,:), ...
        MarkerSize=10,MarkerEdgeColor="k");
end
joinLine = plot3(ax,NaN,NaN,NaN,'--',Color=navy);
grid(ax,"on")
xlabel(ax,"East (m)")
ylabel(ax,"North (m)")
zlabel(ax,"Up (m)")
axis(ax,[80 360 -40 40 170 205])
view(ax,23,26)
pbaspect(ax,[2.8 1 1])
legend(ax,markers,["UAV 58  ·  Order 184","UAV 59  ·  Order 188"], ...
    Location="northoutside",Orientation="horizontal",Box="off")
a = axes(fig,Position=[.635 .285 .32 .495]);
plot(a,t-t(1),gap,LineWidth=1.8,Color=navy)
hold(a,"on")
yline(a,18,'--','18 m planning margin',Color=teal,LabelHorizontalAlignment="center")
yline(a,10,':','10 m minimum',Color=orange,LabelVerticalAlignment="top")
cursor = plot(a,0,gap(1),'o',MarkerFaceColor=navy,MarkerSize=9);
grid(a,"on")
xlim(a,[0 t(end)-t(1)])
ylim(a,[0 1.08*max(gap)])
xlabel(a,"Seconds after 07:16:00")
ylabel(a,"3D separation (m)")
title(a,"Closest pair on day 24001")
status = uicontrol(fig,Style="text",Units="normalized",Position=[.04 .15 .92 .06], ...
    FontSize=13,BackgroundColor="white",ForegroundColor=navy);
button = uicontrol(fig,Style="togglebutton",String="Play",Units="normalized", ...
    Position=[.045 .058 .10 .058],Value=0,Callback=@toggle);
slider = uicontrol(fig,Style="slider",Units="normalized",Position=[.16 .062 .65 .045], ...
    Min=0,Max=t(end)-t(1),Value=0,Callback=@seek,Tag="FlightTime");
uicontrol(fig,Style="pushbutton",String="Closest approach",Units="normalized", ...
    Position=[.825 .058 .13 .058],Callback=@closest);
tick = timer(ExecutionMode="fixedSpacing",Period=.045,TimerFcn=@advance);
fig.DeleteFcn = @cleanup;
elapsed = 0;
started = tic;
paint(0)
if autoplay
    button.Value = 1;
    toggle()
end

    function paint(seconds)
        [~,i] = min(abs(t-t(1)-seconds));
        slider.Value = t(i)-t(1);
        for j = 1:2
            path = p;
            if j==2
                path = q;
            end
            set(trails(j),XData=path(1:i,1),YData=path(1:i,2),ZData=path(1:i,3))
            set(markers(j),XData=path(i,1),YData=path(i,2),ZData=path(i,3))
        end
        set(joinLine,XData=[p(i,1) q(i,1)],YData=[p(i,2) q(i,2)],ZData=[p(i,3) q(i,3)])
        set(cursor,XData=slider.Value,YData=gap(i))
        status.String = sprintf("07:%02d:%04.1f     |     %.2f m apart     |     4× replay of the shared flight interval", ...
            floor(t(i)/60)-420,mod(t(i),60),gap(i));
    end
    function advance(~,~)
        value = elapsed+4*toc(started);
        paint(min(value,slider.Max))
        if value>=slider.Max
            pauseReplay()
        end
    end
    function pauseReplay()
        stop(tick)
        button.Value = 0;
        button.String = "Play";
    end
    function cleanup(~,~)
        stop(tick)
        delete(tick)
    end
    function toggle(varargin)
        if button.Value==0
            pauseReplay()
            return
        end
        elapsed = slider.Value;
        if elapsed>=slider.Max
            elapsed = 0;
        end
        button.String = "Pause";
        started = tic;
        start(tick)
    end
    function seek(~,~)
        pauseReplay()
        paint(slider.Value)
    end
    function closest(~,~)
        pauseReplay()
        [~,i] = min(gap);
        paint(t(i)-t(1))
    end
end
