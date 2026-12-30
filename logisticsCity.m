function config = logisticsCity(name)
%LOGISTICSCITY Versioned inputs for the matched two-tile fleet experiment.
% Hubs and pads use [east north up] in metres relative to origin terrain.
arguments
    name (1,1) string {mustBeMember(name,["Budapest","Pecs"])}
end
config.Version = 1;
config.Name = name;
config.Cruise_m = 40;
% Row = pickup hub. Columns are the three destination choices per hub.
config.Destination = [1 2 3;1 3 4;2 3 5;3 4 6;5 7 8];
switch name
    case "Budapest"
        origin = [47.507014314851375 19.04718380067424 0];
        file = "budapest.osm";
        config.BuildingSHA256 = "d8f6197936d5258bab013b4fdef6e3d22f03f1677ccd8ddf2be5c2fe119a66a5";
        config.OriginGround_m = 156.884;
        config.TerrainRange_m = [147.915 160.936];
        config.Hubs = [-20 -20 12;40 60 12;140 -20 22;240 -40 26;380 60 28];
        config.Pads = [-20 60 12;20 20 12;100 20 14;160 0 22;340 -20 30; ...
            320 -40 24;360 0 28;400 -60 28];
    case "Pecs"
        origin = [46.0725 18.2110 0];
        file = "Pecs.osm";
        config.BuildingSHA256 = "6ab82632306295a6907039f0e6e0fdb9315004e841a6c73387c0326b549fc78a";
        config.OriginGround_m = 184.318;
        config.TerrainRange_m = [175.737 190.738];
        config.Hubs = [-40 0 12;20 80 12;140 -20 22;240 -60 26;380 60 28];
        config.Pads = [-20 80 12;20 20 12;100 0 14;180 0 22;340 -20 30; ...
            320 -40 24;360 0 28;400 -60 28];
end
config.Region = surveyRegion(Origin=origin,EastEdges_m=[-150 150 450], ...
    NorthEdges_m=[-150 150],Terrain="gmted2010", ...
    Buildings=fullfile(fileparts(mfilename('fullpath')),"Geo_data",file));
end
