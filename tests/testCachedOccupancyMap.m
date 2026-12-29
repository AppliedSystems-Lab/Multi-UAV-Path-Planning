function tests = testCachedOccupancyMap
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end

function setup(tc)
folder = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
tc.TestData.File = fullfile(folder.Folder,"survey","map.mat");
tc.TestData.Key = struct("Schema",1,"Resolution",1,"InflationRadius",3, ...
    "OSM",uint8([1 2]),"TerrainVertices",[0 0 1],"Builder","survey","Matlab",version);
end

function testReuseSavedMap(tc)
file = tc.TestData.File;
key = tc.TestData.Key;
[fresh,hit] = cachedOccupancyMap(file,key,@sampleMap,false);
verifyFalse(tc,hit);
setOccupancy(fresh,[1 1 1],0); % A caller may mutate its own handle.
[restored,hit] = cachedOccupancyMap(file,key,@failBuild,false);
verifyTrue(tc,hit);
verifyEqual(tc,checkOccupancy(restored,[1 1 1; 2 2 2]),[1; 0]);
end

function testInputChangesAndForcedRefresh(tc)
file = tc.TestData.File;
key = tc.TestData.Key;
cachedOccupancyMap(file,key,@sampleMap,false);
changes = {"Schema",2; "OSM",uint8([1 3]); "TerrainVertices",[0 0 2]; ...
    "Builder","new survey"; "InflationRadius",4; "Matlab","new release"; "Resolution",2};
for k = 1:size(changes,1)
    key.(changes{k,1}) = changes{k,2};
    [~,hit] = cachedOccupancyMap(file,key,@() occupancyMap3D(key.Resolution),false);
    verifyFalse(tc,hit,changes{k,1});
end
[~,hit] = cachedOccupancyMap(file,key,@() occupancyMap3D(key.Resolution),true);
verifyFalse(tc,hit);
end

function testInvalidPayloadRebuilt(tc)
file = tc.TestData.File;
key = tc.TestData.Key;
mkdir(fileparts(file));
for invalid = {42,occupancyMap3D(2)}
    map3D = invalid{1};
    save(file,"key","map3D");
    [restored,hit] = cachedOccupancyMap(file,key,@sampleMap,false);
    verifyFalse(tc,hit);
    verifyEqual(tc,restored.Resolution,key.Resolution);
end
end

function testSurveyRegionInvalidatesCache(tc)
key = tc.TestData.Key;
file = tc.TestData.File;
key.Region = surveyRegion();
cachedOccupancyMap(file,key,@sampleMap,false);
regions = {surveyRegion(EastEdges_m=[-150 150 450]),surveyRegion(Origin=[47.5 19 0]), ...
    surveyRegion(Terrain="other"),surveyRegion(Buildings="other.osm"), ...
    surveyRegion(PassSpacing_m=40),surveyRegion(SurveyHeight_m=80)};
for k = 1:numel(regions)
    key.Region = regions{k};
    [~,hit] = cachedOccupancyMap(file,key,@sampleMap,false);
    verifyFalse(tc,hit)
    [~,hit] = cachedOccupancyMap(file,key,@failBuild,false);
    verifyTrue(tc,hit)
end
end

function testFailedSurveyPreservesPreviousMap(tc)
file = tc.TestData.File;
key = tc.TestData.Key;
cachedOccupancyMap(file,key,@sampleMap,false);
verifyError(tc,@() cachedOccupancyMap(file,key,@failBuild,true),"Test:SurveyFailed");
[~,hit] = cachedOccupancyMap(file,key,@failBuild,false);
verifyTrue(tc,hit);
end

function testTruncatedFileRecovers(tc)
file = tc.TestData.File;
key = tc.TestData.Key;
mkdir(fileparts(file));
fclose(fopen(file,"w"));
verifyWarning(tc,@() cachedOccupancyMap(file,key,@sampleMap,false),"UAV:Cache:Read");
[~,hit] = cachedOccupancyMap(file,key,@failBuild,false);
verifyTrue(tc,hit);
end

function map = sampleMap()
map = occupancyMap3D(1);
setOccupancy(map,[1 1 1; 2 2 2],[1; 0]);
end

function map = failBuild() %#ok<STOUT> Deliberately fail before returning a map.
error("Test:SurveyFailed","The survey builder was called.")
end
