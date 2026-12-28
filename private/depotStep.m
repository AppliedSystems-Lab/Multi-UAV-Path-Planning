function [service,next] = depotStep(hubs,now,landing,charge,capacity,previous)
%DEPOTSTEP Allocate available ports at this event, before flight dispatch.
% Keep uninterrupted sessions. At a fault only the affected ports release
% their UAVs. An interrupted aircraft retains its original queue time.
n = numel(landing);
service.State = repmat("ready",n,1);
service.State(landing>now) = "busy";
service.Hub = strings(n,1);
service.Port = zeros(n,1);
service.Power_W = zeros(n,1);
next = Inf;
for h = 1:numel(hubs)
    hub = hubs(h);
    pads = hub.Pads(:);
    service.Hub(pads) = hub.Name;
    ready = landing(pads)+hub.Turnaround_s;
    ready(landing(pads)==0) = 0; % No landing service at shift start.
    turning = landing(pads)<=now & ready>now;
    service.State(pads(turning)) = "turnaround";
    next = min([next;ready(turning)]);
    windows = hub.Outages_s;
    edges = reshape(windows(:,1:2),[],1);
    next = min([next;edges(edges>now)]);
    down = windows(windows(:,1)<=now & now<windows(:,2),3);
    online = ~ismember(1:numel(hub.Power_W),down) & ~any(down==0);
    need = ready<=now & charge(pads)<capacity & any(hub.Compatible,2);
    % Pad IDs break ties independently of the order of configuration rows.
    [~,order] = sortrows([ready pads]);
    waiting = order(need(order));
    service.State(pads(waiting)) = "queued";
    for j = waiting'
        port = previous(pads(j));
        if port>0 && online(port)
            service.Port(pads(j)) = port;
            online(port) = false;
        end
    end
    for j = waiting'
        k = pads(j);
        port = service.Port(k);
        if port==0
            port = find(online & hub.Compatible(j,:),1);
            if isempty(port)
                continue
            end
            service.Port(k) = port;
            online(port) = false;
        end
        service.State(k) = "charging";
        service.Power_W(k) = hub.Power_W(port);
        next = min(next,now+(capacity-charge(k))*3600/hub.Power_W(port));
    end
end
end
