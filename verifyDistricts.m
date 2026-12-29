function [report,fig,route,validator] = verifyDistricts()
%VERIFYDISTRICTS Replay the original Budapest trip and test the eastern seam.
% Run benchmarkDistricts.ps1 first for isolated timing and memory columns.
root = fileparts(mfilename("fullpath"));
[s,original,a] = budapestDeliveryScenario();
region = surveyRegion(EastEdges_m=[-150 150 450]);
[expanded,joined,b] = budapestDeliveryScenario(Region=region);
assert(isequal(a.Region.Origin,b.Region.Origin) && original.Map.Resolution==joined.Map.Resolution)
reference = readtable(fullfile(root,"Results","Budapest_Delivery_Events.csv"),TextType="string");
energy = readtable(fullfile(root,"Results","Budapest_Delivery_Energy.csv"),TextType="string");
baseline = runDeliveryMission(s,original);
assert(isequal(baseline.Events.Event,reference.Event) && ...
    max(abs(baseline.Events.Time_s-reference.Time_s))<1e-8 && ...
    max(abs(baseline.Events{:,5:7}-reference{:,5:7}),[],"all")<1e-8)
expected = energy{energy.Case=="Loaded",2:4};
assert(all(abs([baseline.Distance_m baseline.Duration_s baseline.Energy.Used_Wh]-expected)<1e-8))
% Keep the saved route in absolute ENU even if the expanded terrain mesh
% interpolates a slightly different ground height at the origin.
sameRouteClear = corridorClear(baseline.Motion.PositionENU_m,joined,4);
% Retain evidence from the original passes only in their mapped footprint.
% Preserve unknown cells near occupied voxels, including across the seam.
box = [a.Region.Bounds_m;original.StateSpace.StateBounds(3,:)];
[combined,coverage] = combineSurveyMaps(joined.Map,original.Map,box,Guard_m=3);
validator = validatorOccupancyMap3D(joined.StateSpace,Map=combined,ValidationDistance=0.5);
retained = runDeliveryMission(s,validator);
assert(isequaln(retained.Events,baseline.Events) && ...
    retained.Distance_m==baseline.Distance_m && retained.Energy.Used_Wh==baseline.Energy.Used_Wh)
fprintf("Unknown voxels in the overlap: %d before and %d after retaining the original survey.\n", ...
    coverage.UnknownBefore,coverage.UnknownAfter)
[first,layer1] = describeSurvey(a,original.Map,s.CruiseUp_m,1);
[second,layer2] = describeSurvey(b,joined.Map,s.CruiseUp_m,2);
report = [first;second];
report.ReferenceClear = [true;sameRouteClear];
report.ReferenceWithPriorClear = [true;retained.Completed];
report.OriginGround_m = [s.CruiseUp_m;expanded.CruiseUp_m]-40;
report.South_deg = [a.Region.Coverage_deg(1);b.Region.Coverage_deg(1)];
report.North_deg = [a.Region.Coverage_deg(2);b.Region.Coverage_deg(2)];
report.West_deg = [a.Region.Coverage_deg(3);b.Region.Coverage_deg(3)];
report.East_deg = [a.Region.Coverage_deg(4);b.Region.Coverage_deg(4)];
report.BuildingSHA256 = [a.BuildingSHA256;b.BuildingSHA256];
seam = region.EastEdges_m(2);
route = [seam-120 0 s.CruiseUp_m;seam+120 0 s.CruiseUp_m];
assert(corridorClear(route,joined,4) && corridorClear(route,validator,4), ...
    "The 240 m crossing must clear the full 4 m margin in both maps.")
lla = enu2lla(route,region.Origin,"ellipsoid");
assert(max(abs(lla2enu(lla,region.Origin,"ellipsoid")-route),[],"all")<1e-5)
% The high crossing is inside the validator volume but above the scanner.
unknown = route;
unknown(:,3) = expanded.CruiseUp_m+35;
assert(checkOccupancy(joined.Map,[seam unknown(1,2:3)])==-1)
assert(~corridorClear(unknown,joined,4) && ~corridorClear(unknown,validator,4), ...
    "An unsurveyed crossing was accepted.")
blocked = validatorOccupancyMap3D(joined.StateSpace,Map=copy(joined.Map),ValidationDistance=0.5);
setOccupancy(blocked.Map,[seam route(1,2:3)],1)
assert(~corridorClear(route,blocked,4) && corridorClear(route,joined,4))
fprintf("Crossing from %.0f to %.0f m east at north %.0f m and up %.3f m.\n", ...
    route(1,1),route(2,1),route(1,2),route(1,3))
fprintf("Known area at %.1f m up: %d / %d and %d / %d square metres.\n", ...
    first.SliceUp_m,first.Area_m2-first.Unknown_m2,first.Area_m2, ...
    second.Area_m2-second.Unknown_m2,second.Area_m2)
if nargout>1
    fig = plotSurvey(layer1,layer2,baseline.Motion.PositionENU_m,route,seam);
end
end

function [row,layer] = describeSurvey(info,map,z,tiles)
r = info.Region;
% Use one horizontal slice of voxel centres. The reported area distinguishes
% mapped free space, mapped obstacles and space with no classification.
assert(map.Resolution==1)
layer.East = r.Bounds_m(1,1)+0.5:r.Bounds_m(1,2);
layer.North = r.Bounds_m(2,1)+0.5:r.Bounds_m(2,2);
[x,y] = meshgrid(layer.East,layer.North);
layer.Up = floor(z)+0.5;
state = checkOccupancy(map,[x(:) y(:) repmat(layer.Up,numel(x),1)]);
layer.State = reshape(state,size(x));
times = nan(1,2);
peaks = nan(1,2);
files = ["cold" "warm"];
cache = dir(info.File);
for k = 1:2
    path = fullfile(fileparts(info.File),"metrics"+tiles+files(k)+".mat");
    measurement = dir(path);
    if isempty(measurement) || isempty(cache) || measurement.datenum<cache.datenum
        continue
    end
    m = load(path);
    if isequal(m.info.Region,r) && m.info.BuildingSHA256==info.BuildingSHA256 && m.info.Hit==(k==2)
        times(k) = m.info.Seconds;
        peaks(k) = m.peakMiB;
    end
end
row = table(tiles,numel(state),layer.Up,nnz(state==0),nnz(state==1),nnz(state==-1), ...
    times(1),times(2),peaks(1),peaks(2),VariableNames=["Tiles","Area_m2","SliceUp_m", ...
    "Free_m2","Occupied_m2","Unknown_m2","Fresh_s","Cached_s","FreshPeak_MiB","CachedPeak_MiB"]);
end

function fig = plotSurvey(first,second,trip,route,seam)
fig = figure(Name="Budapest | Connected survey",Position=[60 80 1180 560]);
theme(fig,"light")
layout = tiledlayout(fig,1,3,Padding="loose",TileSpacing="compact");
colors = [0.83 0.85 0.88;0.95 0.98 0.98;0.18 0.27 0.35];
for k = 1:2
    ax = nexttile(layout,[1 k]);
    if k==1
        layer = first;
        titleText = "Budapest  |  Original survey";
    else
        layer = second;
        titleText = sprintf("Connected survey  |  LiDAR slice at %.1f m up",layer.Up);
    end
    imagesc(ax,layer.East,layer.North,layer.State,[-1 1])
    colormap(ax,colors)
    axis(ax,"xy","equal","tight")
    hold(ax,"on")
    title(ax,titleText)
    xlabel(ax,"East (m)")
    if k==1
        ylabel(ax,"North (m)")
        plot(ax,trip(:,1),trip(:,2),Color=[0 0.44 0.42],LineWidth=2.5)
        legend(ax,"Reference trip",Location="southoutside")
    else
        xline(ax,seam,"--",Color=[0.35 0.38 0.47],LineWidth=1.5)
        plot(ax,route(:,1),route(:,2),"-o",Color=[0.88 0.28 0.04],LineWidth=3,MarkerFaceColor="white")
        legend(ax,["Tile edge","Validated crossing"],Location="southoutside",Orientation="horizontal")
    end
end
bar = colorbar(ax);
bar.Layout.Tile = "east";
bar.Ticks = [-2/3 0 2/3];
bar.TickLabels = ["Unknown","Free","Occupied"];
end
