function [map3D,groundHeight,scene,mappingUAV,cacheInfo] = budapestSurvey(options)
%BUDAPESTSURVEY Create the live ENU scene and reuse its inflated LiDAR map.
% Region=surveyRegion(EastEdges_m=[-150 150 450]) adds the eastern tile.
arguments
    options.Region (1,1) struct
    options.ForceRebuild (1,1) logical = false
    options.CrossPasses (1,1) logical = false
    options.Resolution (1,1) double {mustBeFinite,mustBePositive} = 1
    options.InflationRadius (1,1) double {mustBeFinite,mustBePositive} = 3
end
if isfield(options,"Region")
    region = options.Region;
    if options.CrossPasses
        error("UAV:Survey:Passes","The supplemental passes require the original Budapest region.")
    end
else
    region = surveyRegion();
end
if options.CrossPasses
    % Independent north/south passes over the tight corridors.
    region.Path_m = [-88 90; -88 -55; -64 -55; -64 90; 60 90; 60 -15];
    region.Times_s = [0 18 23 41 53 67];
    name = "occupancy-cross";
    elevation = 1;
else
    name = "";
    elevation = 2.5;
end
[map3D,groundHeight,scene,mappingUAV,cacheInfo] = citySurvey(region, ...
    CacheName=name,ElevationStep=elevation,ForceRebuild=options.ForceRebuild, ...
    Resolution=options.Resolution,InflationRadius=options.InflationRadius);
end
