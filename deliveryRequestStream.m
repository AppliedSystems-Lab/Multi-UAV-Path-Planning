function [release,rejected] = deliveryRequestStream(requests,sites,sv)
%DELIVERYREQUESTSTREAM Validate a shift and release arrivals exactly once.
% The simulation clock owns the returned function. Only its output table
% goes to the policy. Make a new stream for each replay of the same shift.
arguments
    requests table
    sites table
    sv (1,1) validatorOccupancyMap3D
end
validateColumns(requests,["RequestID","PickupID","DestinationID","Priority"], ...
    ["Arrival_s","Payload_kg","Deadline_s"])
validateColumns(sites,"SiteID",strings(1,0))
if ~ismember("PositionENU_m",sites.Properties.VariableNames) || ...
        ~isa(sites.PositionENU_m,"double") || ~isreal(sites.PositionENU_m) || ...
        ~isequal(size(sites.PositionENU_m),[height(sites) 3])
    error("UAV:Requests:Sites","Each site needs one [East North Up] position in metres.")
end
% A site is checked once per shift, even when many orders share it.
[~,first] = unique(sites.SiteID);
if numel(first)~=height(sites) || any(ismissing(sites.SiteID) | strlength(strip(sites.SiteID))==0)
    error("UAV:Requests:Sites","Site IDs must be unique and nonempty.")
end
clearPad = false(height(sites),1);
for k = 1:height(sites)
    xyz = sites.PositionENU_m(k,:);
    clearPad(k) = all(isfinite(xyz)) && corridorClear(xyz,sv,4);
end

% Never invalidate an earlier arrival because its ID was reused later.
requests = sortrows(requests,["Arrival_s","RequestID"]);
[~,pickup] = ismember(requests.PickupID,sites.SiteID);
[~,destination] = ismember(requests.DestinationID,sites.SiteID);
reason = strings(height(requests),1);
for k = 1:height(requests)
    id = requests.RequestID(k);
    t = requests.Arrival_s(k);
    if ismissing(id) || strlength(strip(id))==0
        reason(k) = "missing request ID";
    elseif ~isfinite(t) || t<0
        reason(k) = "invalid arrival";
    elseif ~isfinite(requests.Deadline_s(k)) || requests.Deadline_s(k)<=t
        reason(k) = "invalid deadline";
    elseif ~isfinite(requests.Payload_kg(k)) || requests.Payload_kg(k)<=0
        reason(k) = "invalid payload";
    elseif ~ismember(requests.Priority(k),["standard","urgent"])
        reason(k) = "invalid priority";
    elseif pickup(k)==0 || ~clearPad(pickup(k))
        reason(k) = "unknown or blocked pickup";
    elseif destination(k)==0 || ~clearPad(destination(k))
        reason(k) = "unknown or blocked destination";
    elseif isequal(sites.PositionENU_m(pickup(k),1:2),sites.PositionENU_m(destination(k),1:2))
        reason(k) = "pickup and destination coincide";
    end
end
valid = find(reason=="");
[~,first] = unique(requests.RequestID(valid),"stable");
reason(setdiff(valid,valid(first))) = "duplicate request ID";
bad = reason~="";
rejected = requests(bad,:);
rejected.Reason = reason(bad);
orders = requests(~bad,:);
orders.Pickup_m = sites.PositionENU_m(pickup(~bad),:);
orders.Destination_m = sites.PositionENU_m(destination(~bad),:);
release = makeClock(orders);
end

function release = makeClock(orders)
cursor = 1;
last = -Inf;
release = @advance;
    function batch = advance(now_s)
        validateattributes(now_s,{'double'},{'real','scalar','finite','nonnegative'});
        if now_s<last
            error("UAV:Requests:Clock","Request release time cannot move backwards.")
        end
        last = now_s;
        start = cursor;
        while cursor<=height(orders) && orders.Arrival_s(cursor)<=now_s
            cursor = cursor+1;
        end
        batch = orders(start:cursor-1,:);
    end
end

function validateColumns(t,labels,values)
for name = [labels values]
    if ~ismember(name,t.Properties.VariableNames) || ~iscolumn(t.(name)) || ...
            (ismember(name,labels) && ~isstring(t.(name))) || ...
            (ismember(name,values) && (~isa(t.(name),"double") || ~isreal(t.(name))))
        error("UAV:Requests:Schema","Missing or invalid request column %s.",name)
    end
end
end
