function [map3D,groundHeight,scene,mappingUAV,cacheInfo] = budapestSurvey(options)
%BUDAPESTSURVEY Create the live ENU scene and reuse its inflated LiDAR map.
arguments
    options.ForceRebuild (1,1) logical = false
    options.CrossPasses (1,1) logical = false
    options.Resolution (1,1) double {mustBeFinite,mustBePositive} = 1
    options.InflationRadius (1,1) double {mustBeFinite,mustBePositive} = 3
end
started = tic;
root = fileparts(mfilename("fullpath"));
osmFile = fullfile(root,"Geo_data","budapest.osm");
cacheFile = fullfile(root,"cache","budapest","occupancy.mat");
previousRng = rng;
restoreRng = onCleanup(@() rng(previousRng));
rng(0,"twister");

rate = 2;
surveyXY = [-120 -120; 120 -120; 120 -60; -120 -60; -120 0; ...
    120 0; 120 60; -120 60; -120 120; 120 120];
times = (0:size(surveyXY,1)-1)*15;
elevationStep = 2.5;
if options.CrossPasses
    % Independent north/south passes over the tight corridors. The west
    % side gets a second view from the east of UAV 2's sixth leg.
    surveyXY = [-88 90; -88 -55; -64 -55; -64 90; 60 90; 60 -15];
    times = [0 18 23 41 53 67];
    elevationStep = 1;
    cacheFile = fullfile(root,"cache","budapest","occupancy-cross.mat");
end
scene = uavScenario(ReferenceLocation=[47.507014314851375 19.04718380067424 0], ...
    UpdateRate=rate,StopTime=times(end));
addMesh(scene,"terrain",{"gmted2010",[-200 200],[-200 200]},[0.6 0.6 0.6]);
% Capture the terrain actually returned by the installed data source.
terrain = scene.Meshes;
groundHeight = terrainHeight(scene,0,0);
addMesh(scene,"buildings",{osmFile,[-150 150],[-150 150],"auto"},[0.6431 0.8706 0.6275]);

count = size(surveyXY,1);
level = quaternion([0 0 0],"eulerd","ZYX","frame");
trajectory = waypointTrajectory(Waypoints=[surveyXY repmat(groundHeight+70,count,1)], ...
    Orientation=repmat(level,count,1),TimeOfArrival=times,SampleRate=rate,ReferenceFrame="ENU");
mappingUAV = uavPlatform("MappingUAV",scene,Trajectory=trajectory,ReferenceFrame="ENU");
updateMesh(mappingUAV,"quadrotor",{8},[1 0 0],eye(4));
model = uavLidarPointCloudGenerator(AzimuthResolution=0.6,ElevationLimits=[-90 -20], ...
    ElevationResolution=elevationStep,MaxRange=200,UpdateRate=rate,HasOrganizedOutput=true);
lidar = uavSensor("Lidar",mappingUAV,model,MountingLocation=[0 0 -1],MountingAngles=[0 0 0]);

% Hash this builder so edits to bounds, flight, sensor or scan processing
% also invalidate old maps. Planner seeds and delivery routes live elsewhere.
key.Schema = 1;
key.Matlab = version;
key.Builder = fileDigest(fullfile(root,"budapestSurvey.m"));
key.OSM = fileDigest(osmFile);
key.TerrainVertices = cellfun(@(m) m.Vertices,terrain,UniformOutput=false);
key.TerrainFaces = cellfun(@(m) m.Faces,terrain,UniformOutput=false);
key.GroundHeight = groundHeight;
key.CrossPasses = options.CrossPasses;
key.Resolution = options.Resolution;
key.InflationRadius = options.InflationRadius;
[map3D,hit] = cachedOccupancyMap(cacheFile,key, ...
    @() surveyMap(scene,lidar,key),options.ForceRebuild);
cacheInfo = struct("Hit",hit,"File",cacheFile,"Seconds",toc(started));
if hit
    source = "cache hit";
else
    source = "fresh survey";
end
fprintf("Budapest scene and map: %s in %.3f s. Ground height %.2f m.\n", ...
    source,cacheInfo.Seconds,groundHeight);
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
