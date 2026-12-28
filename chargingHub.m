function hub = chargingHub(name,pads,portCount,options)
%CHARGINGHUB Shared electrical ports serving mapped home pads in a shift.
% Pads index rows in homes. Compatible is a pad-by-port logical matrix.
% Outages_s rows are [start_s end_s port], where zero disables all ports.
arguments
    name (1,1) string
    pads (1,:) double {mustBeInteger,mustBePositive,mustBeFinite}
    portCount (1,1) double {mustBeInteger,mustBePositive,mustBeFinite}
    options.Power_W (1,:) double {mustBeReal,mustBeFinite,mustBePositive} = 600
    options.Turnaround_s (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative} = 30
    options.Compatible logical
    options.Outages_s (:,3) double {mustBeReal,mustBeNonnegative} = zeros(0,3)
end
if ismissing(name) || strlength(strip(name))==0 || isempty(pads) || numel(unique(pads))~=numel(pads)
    error("UAV:Hub:Pads","Supply a hub name and distinct home pad indices.")
end
power = options.Power_W;
if isscalar(power)
    power = repmat(power,1,portCount);
end
if numel(power)~=portCount
    error("UAV:Hub:Power","Supply one battery-side charging rate or one per port.")
end
if ~isfield(options,"Compatible")
    options.Compatible = true(numel(pads),portCount);
end
if ~isequal(size(options.Compatible),[numel(pads) portCount])
    error("UAV:Hub:Compatibility","Provide one compatibility flag per pad and port.")
end
outages = options.Outages_s;
if any(~isfinite(outages(:,1)) | outages(:,2)<=outages(:,1) | ...
        outages(:,3)>portCount | outages(:,3)~=fix(outages(:,3)))
    error("UAV:Hub:Outage","Use ordered outage times and port indices from zero to the port count.")
end
hub = struct("Name",name,"Pads",pads,"Power_W",power,"Turnaround_s",options.Turnaround_s, ...
    "Compatible",options.Compatible,"Outages_s",outages);
end
