function [requests,sites] = budapestDeliveryRequests(s,options)
%BUDAPESTDELIVERYREQUESTS Small synthetic workloads for the Budapest map.
% Omit Seed for the five-order example. A seed selects a 30-minute shift.
% Keep the tables with the simulator. Dispatch receives only released rows.
arguments
    s (1,1) struct
    options.Seed (1,1) double {mustBeInteger,mustBeNonnegative,mustBeLessThan(options.Seed,4294967296)}
end
if ~isequal(string(s.Frame),"ENU")
    error("UAV:Requests:Frame","Use the Budapest survey in East, North, Up coordinates.")
end
up = s.Pickup_m(3);
sites = table(["P1";"P2";"D1";"D2";"D3"], ...
    [s.Pickup_m;30 0 up;s.Destination_m;30 70 up;40 20 up], ...
    VariableNames=["SiteID","PositionENU_m"]);
if ~isfield(options,"Seed")
    arrival = [0;45;45;75;330];
    pickup = ["P1";"P2";"P1";"P2";"P1"];
    destination = ["D1";"D2";"D3";"D1";"D2"];
    payload = [1.5;0.8;1.2;0.5;2];
    urgent = [false;false;false;true;false];
else
    % Fixed counts keep the comparison small. Sample seconds uniformly
    % within each ten-minute period without touching the planner's RNG.
    stream = RandStream('mt19937ar','Seed',options.Seed);
    start = repelem([0;600;1200],[2;8;2]);
    n = numel(start);
    arrival = sort(start+randi(stream,600,n,1)-1);
    pickup = sites.SiteID(randi(stream,2,n,1));
    destination = sites.SiteID(2+randi(stream,3,n,1));
    payload = randi(stream,[2 20],n,1)/10;
    urgent = rand(stream,n,1)<0.2;
end
id = compose("BUD-%03d",(1:numel(arrival))');
priority = repmat("standard",size(arrival));
priority(urgent) = "urgent";
deadline = arrival+480;
deadline(urgent) = arrival(urgent)+180;
requests = table(id,arrival,pickup,destination,payload,priority,deadline, ...
    VariableNames=["RequestID","Arrival_s","PickupID","DestinationID","Payload_kg","Priority","Deadline_s"]);
end
