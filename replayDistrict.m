function [day,trace] = replayDistrict(options)
%REPLAYDISTRICT Recreate the peak day of the two-port-per-hub experiment.
% replayDistrict(Record=true) saves a silent MP4, a frame and an audit log.
arguments
    options.Record (1,1) logical = false
    options.Preview (1,1) logical = false
end
assert(~(options.Record && options.Preview),"Choose Preview or Record.")
root = fileparts(mfilename("fullpath"));
daily = readtable(fullfile(root,"Results","District_days.csv"));
days = daily(daily.Ports==40,:);
[~,idx] = max(days.PeakBooked);
[net,map] = districtNetwork();
[day,o] = runBudapestDay(net,days.Seed(idx),Requests=10000,AircraftPerHub=5,PortsPerHub=2);
assert(all(abs(day{1,days.Properties.VariableNames}-days{idx,:})<1e-7), ...
    "Day no longer matches the recorded study. Rerun compareDistrict().")
fps = 24;
speed = 6;
launch = unique(o.Launch_s(isfinite(o.Launch_s)));
counts = arrayfun(@(s) nnz(o.Launch_s<=s & o.Landing_s>=s),launch);
[peak,j] = max(counts);
assert(peak==day.PeakBooked)
t = launch(j)+(-90:speed/fps:90-speed/fps)';
o = o(o.Launch_s<=t(end) & o.Landing_s>=t(1),:);
active = t>=o.Launch_s' & t<=o.Landing_s';
xyz = nan(numel(t),height(o),3);
for id = 1:height(o)
    k = active(:,id);
    p = net.Profiles(o.Route(id));
    elapsed = min(t(k)-o.Launch_s(id),p.Time(end));
    xyz(k,id,:) = reshape(statesAt(p,elapsed),[],1,3);
end
loaded = active & t<o.Dropoff_s';
trace = table(t,sum(loaded,2),sum(active & ~loaded,2), ...
    VariableNames=["Time_s","Outbound","Returning"]);
fprintf("Seed %d, peak %d at %g s, %d delivered.\n",day.Seed,peak,launch(j),day.Delivered)
fig = figure(Name="District replay",Position=[20 20 880 960], ...
    Visible=~options.Record,MenuBar="none",ToolBar="none");
theme(fig,"light")
v = drawDistrict(fig,net,map);
if options.Record || options.Preview
    folder = fullfile(root,"output");
    if ~isfolder(folder)
        mkdir(folder)
    end
    cleanup = onCleanup(@() close(fig));
end
if options.Record
    writer = VideoWriter(fullfile(folder,"District.mp4"),"MPEG-4");
    writer.FrameRate = fps;
    writer.Quality = 94;
    open(writer)
    finish = onCleanup(@() close(writer));
    writetable(trace,fullfile(folder,"District_frames.csv"))
    writetable(o,fullfile(folder,"District_orders.csv"))
end
i = 1;
started = tic;
while i<=numel(t) && isgraphics(fig)
    % Pull back to a north-up overview before the maximum booking count.
    f = (1-cosd(180*min(1,max(0,(i-1)/fps-2)/11)))/2;
    az = -24*(1-f);
    el = 34+44*f;
    campos(v.ax,6000*[sind(az)*cosd(el) -cosd(az)*cosd(el) sind(el)])
    camva(v.ax,2*atand((370+645*f)/6000))
    for k = 1:2
        keep = active(i,:) & loaded(i,:)==(k==1);
        pos = reshape(xyz(i,keep,:),[],3);
        tail = xyz(max(1,i-48):i,keep,:);
        trails = reshape([tail;nan(1,nnz(keep),3)],[],3);
        move(v.trail(k),trails)
        move(v.marker(k),pos)
    end
    v.clock.String = char(duration(0,0,floor(t(i)),Format="hh:mm:ss"));
    v.out.String = sprintf("●  Outbound  %d",trace.Outbound(i));
    v.back.String = sprintf("●  Returning  %d",trace.Returning(i));
    drawnow
    if options.Record || options.Preview
        frame = getframe(fig);
        if options.Record
            writeVideo(writer,frame)
            if t(i)==launch(j)
                imwrite(frame.cdata,fullfile(folder,"District.png"))
            end
            if mod(i,120)==0
                fprintf("%d frames in %.1f s.\n",i,toc(started))
            end
            i = i+1;
        else
            imwrite(frame.cdata,fullfile(folder,"Preview"+i+".png"))
            i = i+180;
        end
    else
        pause(max(0,i/fps-toc(started)))
        i = max(i+1,1+floor(toc(started)*fps));
    end
end
end

function move(h,p)
set(h,XData=p(:,1),YData=p(:,2),ZData=p(:,3))
end

function v = drawDistrict(fig,net,map)
fig.Color = "white";
ax = axes(fig,Position=[0 .033 1 .917]);
v.ax = ax;
hold(ax,"on")
axis(ax,"equal")
axis(ax,"off")
xlim(ax,net.Map(1,:)); ylim(ax,net.Map(2,:)); zlim(ax,[-1 65])
axis(ax,"vis3d")
camtarget(ax,[0 0 0])
camup(ax,[0 0 1])
fill3(ax,[-1 1 1 -1]*1000,[-1 -1 1 1]*1000,zeros(1,4), ...
    [.93 .93 .90],EdgeColor="none")
large = ismember(map.RoadType,["primary","secondary","tertiary","trunk"]);
for k = 0:1
    lines = cellfun(@(p) [p;nan(1,2)],map.Roads(large==k),UniformOutput=false);
    xy = vertcat(lines{:});
    plot3(ax,xy(:,1),xy(:,2),ones(size(xy,1),1)*.1,Color="white",LineWidth=3+3*k)
end
% Batch the roofs and walls into two patches for fast frame capture.
faces = map.Buildings;
n = cellfun(@(p) size(p,1),faces);
roof = [vertcat(faces{:}) repelem(map.Boxes(:,5),n)];
f = nan(numel(n),max(n));
last = cumsum(n);
for i = 1:numel(n)
    f(i,1:n(i)) = last(i)-n(i)+(1:n(i));
end
a = setdiff(1:sum(n),last)';
wall = [a a+1 a+1+sum(n) a+sum(n)];
patch(ax,Vertices=[roof;roof.*[1 1 0]],Faces=wall,FaceColor=[.55 .61 .63],EdgeColor="none")
patch(ax,Vertices=roof,Faces=f,FaceColor=[.79 .82 .82],EdgeColor=[.69 .73 .74],LineWidth=.45)
ink = [.10 .16 .21];
colors = [0 .32 .83;.88 .25 0];
for j = 1:numel(net.Routes)
    p = net.Routes{j};
    plot3(ax,p(:,1),p(:,2),p(:,3)-.2,Color=[.40 .48 .52],LineWidth=1.1)
end
p = net.Pads;
plot3(ax,p(:,1),p(:,2),p(:,3),"o",MarkerEdgeColor=ink,MarkerFaceColor="white",MarkerSize=6,LineWidth=1)
p = net.Hubs;
plot3(ax,p(:,1),p(:,2),p(:,3),"s",MarkerEdgeColor="white",MarkerFaceColor=ink,MarkerSize=10)
for k = 1:2
    v.trail(k) = plot3(ax,NaN,NaN,NaN,Color=colors(k,:),LineWidth=3);
    v.marker(k) = plot3(ax,NaN,NaN,NaN,"o",MarkerFaceColor=colors(k,:), ...
        MarkerEdgeColor="white",LineWidth=1.2,MarkerSize=10);
end
annotation(fig,"rectangle",[0 .95 1 .05],FaceColor="white",EdgeColor="none");
annotation(fig,"rectangle",[0 0 1 .033],FaceColor="white",EdgeColor="none");
v.clock = label(fig,.015,.95,.18,"",17,ink);
v.clock.FontName = "Consolas";
v.out = label(fig,.20,.95,.25,"",14,colors(1,:));
v.back = label(fig,.45,.95,.25,"",14,colors(2,:));
label(fig,.71,.95,.14,"■  Hub",14,ink);
label(fig,.855,.95,.14,"○  Pad",14,ink);
label(fig,.012,0,.4,"2 km × 2 km    ·    6×",11,ink);
label(fig,.68,0,.32,"© OpenStreetMap contributors",10,ink);
end

function h = label(fig,x,y,w,str,sz,col)
h = annotation(fig,"textbox",[x y w .033+.017*(y>0)],String=str,Color=col, ...
    EdgeColor="none",FontName="Segoe UI",FontSize=sz,VerticalAlignment="middle", ...
    FitBoxToText="off",Interpreter="none");
end
