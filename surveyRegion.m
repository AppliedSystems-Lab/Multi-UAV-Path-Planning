function region = surveyRegion(options)
%SURVEYREGION Define a rectangular grid of adjoining survey areas in one ENU frame.
% Supply east/north tile edges in metres, or a WGS84 envelope in degrees
% [south north west east]. The origin is [latitude longitude altitude_m].
arguments
    options.Origin (1,3) double {mustBeReal,mustBeFinite} = [47.507014314851375 19.04718380067424 0]
    options.EastEdges_m (1,:) double {mustBeReal,mustBeFinite}
    options.NorthEdges_m (1,:) double {mustBeReal,mustBeFinite}
    options.GeoBounds (1,4) double {mustBeReal,mustBeFinite}
    options.Buildings (1,1) string = fullfile(fileparts(mfilename("fullpath")),"Geo_data","budapest.osm")
    options.Terrain (1,1) string = "gmted2010"
    options.PassSpacing_m (1,1) double {mustBePositive,mustBeFinite} = 60
    options.SurveyHeight_m (1,1) double {mustBePositive,mustBeFinite} = 70
    options.Inset_m (1,1) double {mustBeNonnegative,mustBeFinite} = 30
end
origin = options.Origin;
if abs(origin(1))>=90 || abs(origin(2))>180
    error("UAV:Survey:Origin","Use a valid WGS84 origin away from the poles.")
end
if isfield(options,"GeoBounds")
    g = options.GeoBounds;
    if isfield(options,"EastEdges_m") || isfield(options,"NorthEdges_m") || ...
            g(1)>=g(2) || g(3)>=g(4) || any(abs(g)>[90 90 180 180])
        error("UAV:Survey:Bounds","Use either tile edges or ordered latitude and longitude limits.")
    end
    [lat,lon] = ndgrid(g(1:2),g(3:4));
    xy = lla2enu([lat(:) lon(:) repmat(origin(3),4,1)],origin,"ellipsoid");
    options.EastEdges_m = [min(xy(:,1)) max(xy(:,1))];
    options.NorthEdges_m = [min(xy(:,2)) max(xy(:,2))];
end
if ~isfield(options,"EastEdges_m")
    options.EastEdges_m = [-150 150];
end
if ~isfield(options,"NorthEdges_m")
    options.NorthEdges_m = [-150 150];
end
region = options;
for edges = {region.EastEdges_m,region.NorthEdges_m}
    v = edges{1};
    if numel(v)<2 || any(diff(v)<=0) || v(1)>0 || v(end)<0 || v(end)-v(1)<=2*options.Inset_m
        error("UAV:Survey:Bounds","Use increasing tile edges spanning the origin and survey inset.")
    end
end
east = region.EastEdges_m([1 end]);
north = region.NorthEdges_m([1 end]);
region.Bounds_m = [east;north];
[e,n] = ndgrid(east,north);
corners = enu2lla([e(:) n(:) zeros(4,1)],origin,"ellipsoid");
region.Coverage_deg = [min(corners(:,1)) max(corners(:,1)) min(corners(:,2)) max(corners(:,2))];

% Preserve the original five passes and 15 s turns. Extend long passes
% at the same nominal 16 m/s, sampling the full width across tile edges.
x = east+[1 -1]*options.Inset_m;
y = north+[1 -1]*options.Inset_m;
count = ceil(diff(y)/options.PassSpacing_m)+1;
path = repmat(x,count,1);
path(2:2:end,:) = path(2:2:end,[2 1]);
region.Path_m = [reshape(path',[],1) repelem(linspace(y(1),y(2),count)',2)];
durations = repmat([diff(x)/16 15],1,count);
region.Times_s = [0 cumsum(durations(1:end-1))];
end
