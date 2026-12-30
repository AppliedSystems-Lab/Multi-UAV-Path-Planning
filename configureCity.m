function c = configureCity(name,region,hubs,pads,destination,options)
%CONFIGURECITY Capture a local survey for the five-hub daily workload.
% Site rows are [east north up] in metres relative to the origin terrain.
% Save the returned configuration. cityDayNetwork(c) validates the routes
% and compares later surveys against the original input fingerprint.
arguments
    name (1,1) string {mustBeNonzeroLengthText}
    region (1,1) struct
    hubs (5,3) double {mustBeReal,mustBeFinite}
    pads (:,3) double {mustBeReal,mustBeFinite}
    destination (5,3) double {mustBePositive,mustBeInteger}
    options.Cruise_m (1,1) double {mustBeReal,mustBeFinite} = 40
end
assert(all(destination<=size(pads,1),'all') && all(diff(sort(destination,2),1,2)>0,'all'), ...
    "UAV:City:Destinations","Give each hub three different pad row numbers.")
sites = [hubs;pads];
assert(all(sites(:,3)<options.Cruise_m) && options.Cruise_m<=76, ...
    "UAV:City:Cruise","Cruise must be above the sites and allow 4 m below the 80 m ceiling.")
assert(all(sites(:,1:2)-4>=region.Bounds_m(:,1)' & sites(:,1:2)+4<=region.Bounds_m(:,2)','all') ...
    && all(sites(:,3)>=9),"UAV:City:Bounds","Leave a 4 m margin inside the planning volume.")
[~,h,scene,~,info] = citySurvey(region);
c.Version = 1;
c.Name = name;
c.Region = region;
c.Hubs = hubs;
c.Pads = pads;
c.Destination = destination;
c.Cruise_m = options.Cruise_m;
c.BuildingSHA256 = info.BuildingSHA256;
c.OriginGround_m = h;
c.TerrainRange_m = surveyTerrainRange(scene,region);
end
