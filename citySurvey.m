function [map3D,groundHeight,scene,mappingUAV,cacheInfo] = citySurvey(region,options)
%CITYSURVEY Build an ENU scene and inflated LiDAR map for a surveyRegion.
arguments
    region (1,1) struct
    options.ExpectedSHA256 (1,1) string = ""
    options.CacheName (1,1) string {mustBeMember(options.CacheName,["","occupancy-cross"])} = ""
    options.ElevationStep (1,1) double {mustBeFinite,mustBePositive} = 2.5
    options.ForceRebuild (1,1) logical = false
    options.Resolution (1,1) double {mustBeFinite,mustBePositive} = 1
    options.InflationRadius (1,1) double {mustBeFinite,mustBePositive} = 3
end
started = tic;
root = fileparts(mfilename("fullpath"));
[~,city] = fileparts(region.Buildings);
name = options.CacheName;
if name=="" && isequal(region,surveyRegion())
    name = "occupancy";
elseif name==""
    name = sprintf("region-%dx%d",numel(region.EastEdges_m)-1,numel(region.NorthEdges_m)-1);
end
cacheFile = fullfile(root,"cache",lower(city),name+".mat");
osmFile = region.Buildings;
validateExtent(osmFile,region.Coverage_deg)
digest = fileDigest(osmFile);
hash = lower(join(compose("%02x",typecast(digest,"uint8")),""));
if options.ExpectedSHA256~="" && hash~=options.ExpectedSHA256
    error("UAV:Survey:Source","The building extract differs from the versioned city configuration.")
end
previousRng = rng;
restoreRng = onCleanup(@() rng(previousRng));
rng(0,"twister");

rate = 2;
surveyXY = region.Path_m;
times = region.Times_s;
elevationStep = options.ElevationStep;
east = region.Bounds_m(1,:);
north = region.Bounds_m(2,:);
scene = uavScenario(ReferenceLocation=region.Origin,UpdateRate=rate,StopTime=times(end));
addMesh(scene,"terrain",{region.Terrain,east+[-50 50],north+[-50 50]},[0.6 0.6 0.6]);
% Capture the terrain actually returned by the installed data source.
terrain = scene.Meshes;
groundHeight = terrainHeight(scene,0,0);
assert(isfinite(groundHeight) && ~isempty(terrain),"UAV:Survey:Terrain","Missing terrain at the origin.")
addMesh(scene,"buildings",{osmFile,east,north,"auto"},[0.6431 0.8706 0.6275]);

buildingCount = numel(scene.Meshes)-numel(terrain);
assert(buildingCount>0,"UAV:Survey:Buildings","No building meshes inside the survey.")
count = size(surveyXY,1);
level = quaternion([0 0 0],"eulerd","ZYX","frame");
trajectory = waypointTrajectory(Waypoints=[surveyXY repmat(groundHeight+region.SurveyHeight_m,count,1)], ...
    Orientation=repmat(level,count,1),TimeOfArrival=times,SampleRate=rate,ReferenceFrame="ENU");
mappingUAV = uavPlatform("MappingUAV",scene,Trajectory=trajectory,ReferenceFrame="ENU");
updateMesh(mappingUAV,"quadrotor",{8},[1 0 0],eye(4));
model = uavLidarPointCloudGenerator(AzimuthResolution=0.6,ElevationLimits=[-90 -20], ...
    ElevationResolution=elevationStep,MaxRange=200,UpdateRate=rate,HasOrganizedOutput=true);
lidar = uavSensor("Lidar",mappingUAV,model,MountingLocation=[0 0 -1],MountingAngles=[0 0 0]);

% Hash this builder so edits to bounds, flight, sensor or scan processing
% also invalidate old maps. Planner seeds and delivery routes live elsewhere.
key.Schema = 3;
key.Region = region;
key.RegionBuilder = fileDigest(fullfile(root,"surveyRegion.m"));
key.Matlab = version;
key.Builder = fileDigest(fullfile(root,"citySurvey.m"));
key.OSM = digest;
key.TerrainVertices = cellfun(@(m) m.Vertices,terrain,UniformOutput=false);
key.TerrainFaces = cellfun(@(m) m.Faces,terrain,UniformOutput=false);
key.GroundHeight = groundHeight;
key.ElevationStep = elevationStep;
key.Resolution = options.Resolution;
key.InflationRadius = options.InflationRadius;
[map3D,hit] = cachedOccupancyMap(cacheFile,key, ...
    @() surveyMap(scene,lidar,key),options.ForceRebuild);
cacheInfo = struct("Hit",hit,"File",cacheFile,"Seconds",toc(started));
cacheInfo.Region = region;
cacheInfo.BuildingSHA256 = hash;
cacheInfo.BuildingMeshes = buildingCount;
cacheInfo.Path_m = surveyXY;
cacheInfo.Times_s = times;
if hit
    source = "cache hit";
else
    source = "fresh survey";
end
fprintf("%s scene and map: %s in %.3f s. Ground height %.2f m.\n", ...
    city,source,cacheInfo.Seconds,groundHeight);
end

function validateExtent(file,b)
[fid,message] = fopen(file,'rt');
if fid<0
    error("UAV:Survey:Input","Cannot read %s: %s",file,message)
end
cleanup = onCleanup(@() fclose(fid));
header = fread(fid,8192,'*char')';
tag = regexp(header,'<bounds\s[^>]*>','match','once');
limits = nan(1,4);
names = ["minlat","maxlat","minlon","maxlon"];
for k = 1:4
    value = regexp(tag,names(k)+'\s*=\s*["'']([^"'']+)["'']','tokens','once');
    if ~isempty(value)
        limits(k) = str2double(value{1});
    end
end
if any(~isfinite(limits)) || any(b([1 3])<limits([1 3])) || any(b([2 4])>limits([2 4]))
    error("UAV:Survey:Extent","Building extract must declare bounds covering the whole survey.")
end
end

function map3D = surveyMap(scene,lidar,key)
map3D = occupancyMap3D(key.Resolution);
setup(scene);
while scene.IsRunning
    [updated,time,cloud] = read(lidar);
    if updated
        % Points are sensor-local. Insert each scan using its ENU pose.
        pose = getTransform(scene.TransformTree,"ENU","MappingUAV/Lidar",time);
        insertPointCloud(map3D,[pose(1:3,4)' tform2quat(pose)],removeInvalidPoints(cloud),500);
    end
    advance(scene);
    updateSensors(scene);
end
inflate(map3D,key.InflationRadius);
restart(scene); % Both cache paths return a scene ready for setup/playback.
end

function digest = fileDigest(file)
[fid,message] = fopen(file,'rb');
if fid < 0
    error("UAV:Survey:Input","Cannot read %s: %s",file,message)
end
closeFile = onCleanup(@() fclose(fid));
hash = java.security.MessageDigest.getInstance('SHA-256');
hash.update(fread(fid,Inf,'*int8'));
digest = hash.digest();
end
