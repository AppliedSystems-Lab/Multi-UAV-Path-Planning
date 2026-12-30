function [net,map] = districtNetwork(siteSeed)
%DISTRICTNETWORK Generate service sites and shortest visible cruise paths.
% One site in each 200 x 250 m cell. Each 2 x 2 group gets one hub.
arguments
    siteSeed (1,1) double {mustBeInteger,mustBeNonnegative} = 42
end
map = districtMap();
net.Map = map.Bounds;
net.Step = 10;
net.Margin = 18;
net.Reserve = 24;
net.Battery = deliveryBattery();
net.Power = 600;
net.Turnaround = 30;
net.Cruise = 25;
net.Clearance = 4;
boxes = map.Boxes + net.Clearance*[-1 -1 1 1 1];
tall = boxes(boxes(:,5)>=net.Cruise,1:4);
[net.Hubs,net.Pads] = sites(siteSeed,boxes,net.Cruise);
n = size(net.Hubs,1);
% Offer three local destinations and the nearest pad in another group.
destination = reshape(1:3*n,3,n)';
for h = 1:n
    d = vecnorm(net.Pads(:,1:2)-net.Hubs(h,1:2),2,2);
    d(destination(h,1:3)) = Inf;
    [~,destination(h,4)] = min(d);
end
net.Destination = reshape(destination',[],1);
points = [net.Hubs;net.Pads];
[visibility,nodes] = cornerGraph(tall,net.Map,net.Clearance);
s = struct("Pickup_s",10,"Dropoff_s",15,"Payload_kg",1.5);
opt = struct("CruiseSpeed",8,"VerticalSpeed",2,"Acceleration",2, ...
    "TurnRate",60,"Hold_s",0,"InterruptAt_s",Inf,"Battery",net.Battery);
for i = 1:numel(net.Destination)
    a = points(ceil(i/4),:);
    b = points(n+net.Destination(i),:);
    xy = cruisePath(a(1:2),b(1:2),visibility,nodes,tall);
    out = [a;xy repmat(net.Cruise,size(xy,1),1);b];
    route = [out;flipud(out(1:end-1,:))];
    % Validate both vertical columns and every cruise segment before reuse.
    clear = all(out(:,1:2)-net.Clearance>=net.Map(:,1)' & ...
        out(:,1:2)+net.Clearance<=net.Map(:,2)',"all") && ...
        a(3)>ceilingAt(a(1:2),boxes) && b(3)>ceilingAt(b(1:2),boxes);
    for j = 2:size(xy,1)
        clear = clear && visible(xy(j-1,:),xy(j,:),tall);
    end
    assert(clear,"UAV:District:Clearance","Invalid route %d.",i)
    net.MapClear(i,1) = clear;
    net.Routes{i,1} = route;
    trip = deliveryProfile(s,opt,route,1,size(out,1),s.Pickup_s);
    m = trip.Motion;
    net.Profiles(i) = struct("Time",m.Time_s,"Position",m.PositionENU_m, ...
        "Velocity",m.VelocityENU_mps,"Acceleration",m.AccelerationENU_mps2);
    net.Drop(i,1) = trip.Events.Time_s(trip.Events.Event=="dropoff");
    net.Finish(i,1) = trip.Duration_s;
    net.PerKg(i,1) = net.Battery.Payload_W_per_kg*(net.Drop(i)-s.Pickup_s)/3600;
    net.Empty(i,1) = trip.Energy.Used_Wh-s.Payload_kg*net.PerKg(i);
end
[net.Gap,net.When] = daySeparation(net.Profiles,net.Step);
end

function [hubs,pads] = sites(seed,boxes,cruise)
stream = RandStream("mt19937ar",Seed=seed);
hubs = zeros(20,3);
pads = zeros(60,3);
for h = 1:20
    base = -1000+[mod(h-1,5)*400 floor((h-1)/5)*500];
    local = zeros(4,3);
    for k = 1:4
        corner = base+[mod(k-1,2)*200 floor((k-1)/2)*250];
        for attempt = 1:100
            xy = corner+30+rand(stream,1,2).*[140 190];
            z = max(6,ceilingAt(xy,boxes)+1);
            if z<cruise
                break
            end
        end
        assert(z<cruise,"UAV:District:Site","No clear vertical column.")
        local(k,:) = [xy z];
    end
    order = randperm(stream,4);
    hubs(h,:) = local(order(1),:);
    pads(3*h-2:3*h,:) = local(order(2:4),:);
end
end

function z = ceilingAt(xy,boxes)
hit = all(xy>=boxes(:,1:2) & xy<=boxes(:,3:4),2);
z = max([0;boxes(hit,5)]);
end

function [g,nodes] = cornerGraph(boxes,bounds,margin)
% Stand 0.5 m outside inflated corners so touching the boundary is blocked.
b = boxes+0.5*[-1 -1 1 1];
nodes = unique([b(:,[1 2]);b(:,[1 4]);b(:,[3 2]);b(:,[3 4])],"rows");
nodes = nodes(all(nodes>=bounds(:,1)'+margin & nodes<=bounds(:,2)'-margin,2),:);
n = size(nodes,1);
weights = zeros(n);
for i = 1:n
    for j = i+1:n
        if visible(nodes(i,:),nodes(j,:),boxes)
            weights(i,j) = norm(nodes(i,:)-nodes(j,:));
        end
    end
end
g = graph(weights,"upper");
end

function xy = cruisePath(a,b,g,nodes,boxes)
xy = [a;b];
if visible(a,b,boxes)
    return
end
n = size(nodes,1);
g = addnode(g,2);
for i = 1:2
    for j = 1:n
        if visible(xy(i,:),nodes(j,:),boxes)
            g = addedge(g,n+i,j,norm(xy(i,:)-nodes(j,:)));
        end
    end
end
idx = shortestpath(g,n+1,n+2);
assert(~isempty(idx),"UAV:District:Path","No visible cruise path.")
allNodes = [nodes;xy];
xy = allNodes(idx,:);
end

function ok = visible(a,b,boxes)
% Slab intersection with closed rectangles along a + t*(b-a), 0 <= t <= 1.
enter = zeros(size(boxes,1),1);
leave = ones(size(enter));
for k = 1:2
    if a(k)==b(k)
        enter(a(k)<boxes(:,k) | a(k)>boxes(:,k+2)) = Inf;
    else
        t = (boxes(:,[k k+2])-a(k))/(b(k)-a(k));
        enter = max(enter,min(t,[],2));
        leave = min(leave,max(t,[],2));
    end
end
ok = all(enter>leave);
end
