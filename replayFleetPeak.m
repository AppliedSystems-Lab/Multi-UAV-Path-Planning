function [day,orders,trace] = replayFleetPeak(options)
%REPLAYFLEETPEAK Run a fleet day and show its busiest 160-second window.
% replayFleetPeak(Record=true) writes MATLAB frames and samples under output.
% replayFleetPeak(Preview=true) renders only the peak for a quick check.
arguments
    options.City (1,1) struct = logisticsCity("Budapest")
    options.Seed (1,1) double = 24064
    options.Record (1,1) logical = false
    options.Preview (1,1) logical = false
end
assert(~(options.Record && options.Preview),"Select either Preview or Record.")
[net,info,scene] = cityDayNetwork(options.City);
[day,orders] = runBudapestDay(net,options.Seed);
replayBudapestDay(net,day,orders);
fps = 20;
speed = 5;
[trace,xyz,active,peak] = fleetWindow(net,orders,speed/fps);
assert(max(trace.Bookings)==day.PeakBooked && min(trace.Gap_m)>=day.Minimum_m-1e-6)
fprintf("Seed %d: %d of %d delivered. Peak %d bookings at %.2f s.\n", ...
    day.Seed,day.Delivered,day.Requests,day.PeakBooked,trace.Time_s(peak))

fig = figure(Name="Urban UAV logistics",MenuBar="none",ToolBar="none", ...
    Position=[15 20 1280 720],Visible=~options.Record);
theme(fig,"light")
if options.Record
    cleanup = onCleanup(@() close(fig));
end
v = drawScene(fig,scene,net,info,day,trace,options.City.Name);
if options.Record
    folder = fullfile(fileparts(mfilename('fullpath')),'output');
    if ~isfolder(folder)
        mkdir(folder)
    end
    writer = VideoWriter(fullfile(folder,"Fleet_peak.mp4"),"MPEG-4");
    writer.FrameRate = fps;
    writer.Quality = 96;
    open(writer)
    finish = onCleanup(@() close(writer));
end
idx = 1;
if options.Preview
    idx = peak;
end
started = tic;
while idx<=height(trace) && isgraphics(fig)
    t = trace.Time_s(idx);
    ids = find(active(idx,:));
    points = reshape(xyz(idx,ids,:),[],3);
    loaded = orders.Dropoff_s(ids)>t;
    for k = 1:2
        if k==1
            keep = loaded;
        else
            keep = ~loaded;
        end
        tracks = xyz(max(1,idx-32):idx,ids(keep),:);
        trails = reshape([tracks;nan(1,nnz(keep),3)],[],3);
        move(v.trail(k),trails)
        markers = points(keep,:);
        move(v.marker(k),markers)
        % Four rotor symbols around each simulated point, enlarged for visibility.
        rotors = reshape(reshape(markers,[],1,3)+reshape(v.offsets,1,4,3),[],3);
        move(v.rotor(k),rotors)
    end
    view(v.map,-28+24*(idx-1)/(height(trace)-1),44)
    v.time.String = char(duration(0,0,t,Format="hh:mm:ss"));
    v.count.String = sprintf("%d active bookings",numel(ids));
    v.done.String = sprintf("%d deliveries so far",trace.Delivered(idx));
    if isnan(trace.Gap_m(idx))
        v.distance.String = "No overlapping pair";
    else
        v.distance.String = sprintf("%.1f m closest pair",trace.Gap_m(idx));
    end
    set(v.pointer,XData=[1 1]*(t-trace.Time_s(1)),YData=[0 day.PeakBooked+1])
    set(v.point,XData=t-trace.Time_s(1),YData=numel(ids))
    drawnow
    if ~isgraphics(fig)
        break
    end
    if options.Preview
        return
    elseif options.Record
        frame = getframe(fig);
        writeVideo(writer,frame)
        if idx==peak
            imwrite(frame.cdata,fullfile(folder,"Fleet_peak.png"))
        end
        if mod(idx,100)==0
            fprintf("%d frames in %.1f seconds.\n",idx,toc(started))
        end
        idx = idx+1;
    else
        pause(max(0,idx/fps-toc(started)))
        idx = max(idx+1,1+floor(toc(started)*fps));
    end
end
if options.Record
    writetable(trace,fullfile(folder,"Fleet_peak.csv"))
    writetable(orders,fullfile(folder,"Fleet_orders.csv"))
end
end

function move(h,p)
set(h,XData=p(:,1),YData=p(:,2),ZData=p(:,3))
end

function [trace,xyz,active,peak] = fleetWindow(net,o,step)
% The maximum can only increase at a launch. A landing at that instant
% still occupies the route, as in the booking audit.
launch = unique(o.Launch_s(isfinite(o.Launch_s)));
counts = arrayfun(@(s) nnz(o.Launch_s<=s & o.Landing_s>=s),launch);
[~,i] = max(counts);
t = launch(i)+(-80:step:80-step)';
peak = find(t==launch(i),1);
active = t>=o.Launch_s' & t<=o.Landing_s';
xyz = nan(numel(t),height(o),3);
for id = find(any(active,1))
    k = active(:,id);
    p = net.Profiles(o.Route(id));
    elapsed = min(t(k)-o.Launch_s(id),p.Time(end));
    xyz(k,id,:) = reshape(statesAt(p,elapsed),[],1,3);
end
gap = nan(size(t));
for k = 1:numel(t)
    p = reshape(xyz(k,active(k,:),:),[],3);
    if size(p,1)>1
        d = sum((p-permute(p,[3 2 1])).^2,2);
        gap(k) = sqrt(min(d(triu(true(size(p,1)),1))));
    end
end
trace = table(t,sum(active,2),sum(t>=o.Dropoff_s',2),gap, ...
    VariableNames=["Time_s","Bookings","Delivered","Gap_m"]);
end

function v = drawScene(fig,scene,net,info,day,trace,city)
ink = [0.07 .17 .25];
blue = [0 .32 .76];
orange = [.91 .29 .02];
teal = [.02 .42 .38];
fig.Color = "white";
ax = axes(fig,Position=[.018 .118 .69 .73]);
v.map = ax;
hold(ax,"on")
meshes = scene.Meshes;
for i = 1:numel(meshes)
    m = meshes{i};
    color = [.70 .79 .83];
    if i==1
        color = [.91 .94 .94];
    end
    patch(ax,Faces=m.Faces,Vertices=m.Vertices,FaceColor=color,EdgeColor="none", ...
        FaceLighting="flat",AmbientStrength=.65,DiffuseStrength=.5,SpecularStrength=0)
end
light(ax,Position=[-1 -2 3])
for p = net.Profiles
    x = p.Position;
    plot3(ax,x(:,1),x(:,2),x(:,3),Color=[.30 .47 .55],LineWidth=.9)
end
h = net.Hubs;
plot3(ax,h(:,1),h(:,2),h(:,3),"s",MarkerSize=9,MarkerFaceColor=teal,MarkerEdgeColor="w")
s = net.Pads;
plot3(ax,s(:,1),s(:,2),s(:,3),"o",MarkerSize=7,MarkerFaceColor="w",MarkerEdgeColor=ink)
colors = [blue;orange];
v.offsets = 6*[-1 -1 0;1 -1 0;-1 1 0;1 1 0];
for k = 1:2
    v.trail(k) = plot3(ax,NaN,NaN,NaN,Color=colors(k,:),LineWidth=3);
    v.marker(k) = plot3(ax,NaN,NaN,NaN,"x",MarkerSize=9,Color=colors(k,:),LineWidth=3.5);
    v.rotor(k) = plot3(ax,NaN,NaN,NaN,"o",MarkerSize=5.5,MarkerFaceColor=colors(k,:), ...
        MarkerEdgeColor="w",LineWidth=.85);
end
axis(ax,"equal")
xlim(ax,net.Map(1,:)); ylim(ax,net.Map(2,:)); zlim(ax,info.Ground_m+[-15 105])
axis(ax,"vis3d")
camzoom(ax,1.10)
grid(ax,"on")
xlabel(ax,"East (m)");ylabel(ax,"North (m)");zlabel(ax,"Up (m)")
ax.FontSize = 11;
label(fig,.032,.91,.92,"Urban UAV logistics   /   Peak traffic",23,ink);
label(fig,.033,.85,.94,sprintf("%s   •   %d drones available   •   %d orders   •   %d hubs   •   %d charging ports", ...
    city,day.Aircraft,day.Requests,size(net.Hubs,1),day.Ports),14,ink);
v.time = label(fig,.715,.76,.26,"",22,teal);
v.count = label(fig,.715,.675,.28,"",16,ink);
v.done = label(fig,.715,.61,.28,"",14,ink);
v.distance = label(fig,.715,.545,.28,"",14,ink);
a = axes(fig,Position=[.754 .26 .207 .22]);
x = trace.Time_s-trace.Time_s(1);
stairs(a,x,trace.Bookings,LineWidth=1.6,Color=teal)
hold(a,"on")
v.pointer = plot(a,NaN,NaN,"--",Color=ink);
v.point = plot(a,NaN,NaN,"o",MarkerFaceColor=teal,MarkerEdgeColor="w",MarkerSize=9);
xlim(a,[0 160]);ylim(a,[0 day.PeakBooked+1])
xticks(a,0:40:160);grid(a,"on");box(a,"off")
xlabel(a,"Replay time (s)");ylabel(a,"Bookings")
label(fig,.032,.087,.19,"●  Outbound",13,blue);
label(fig,.195,.087,.15,"●  Return",13,orange);
label(fig,.33,.087,.14,"■  Hub",13,teal);
label(fig,.44,.087,.18,"○  Delivery pad",13,ink);
label(fig,.715,.10,.28,sprintf("Day total   %d delivered",day.Delivered),13,teal);
label(fig,.032,.009,.95,sprintf("MATLAB   /   Seed %d   /   5× speed   /   Bookings include stops   /   Symbols enlarged   /   © OpenStreetMap contributors",day.Seed),10,ink);
end

function h = label(fig,x,y,w,s,size,color)
h = annotation(fig,"textbox",[x y w .066],String=s,Color=color, ...
    VerticalAlignment="middle",FontSize=size,FontWeight="bold", ...
    Interpreter="none",EdgeColor="none",Margin=0);
end
