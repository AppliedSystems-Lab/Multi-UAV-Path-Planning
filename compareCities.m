function [summary,daily,coverage,sites] = compareCities(count)
%COMPARECITIES Replay the same daily workloads on two surveyed networks.
% Only a full run updates the published tables and figure.
arguments
    count (1,1) double {mustBeInteger,mustBePositive,mustBeLessThanOrEqual(count,100)} = 100
end
root = fileparts(mfilename('fullpath'));
seeds = 25000+(1:count);
cities = ["Budapest","Pecs"];
designs = table([20;25;30],[10;10;15],VariableNames=["Aircraft","Ports"]);
rows = cell(height(designs),numel(cities));
logs = rows;
maps = cell(size(cities));
locations = maps;
for k = 1:numel(cities)
    c = logisticsCity(cities(k));
    [net,info] = cityDayNetwork(c);
    if k==1
        assignments = net.Destination;
        bounds = net.Map;
    else
        assert(isequal(net.Destination,assignments) && isequal(net.Map,bounds), ...
            "UAV:City:Mismatch","Match route assignments and survey bounds before comparing cities.")
    end
    layer = surveySlice(c.Region,net.Validator.Map,net.Scenarios(1).CruiseUp_m);
    [maps{k},locations{k}] = surveyTables(c,info,layer);
    profiles = net.Profiles;
    distance = arrayfun(@(p) sum(vecnorm(diff(p.Position),2,2)),profiles);
    views(k) = struct("Layer",layer,"Profiles",profiles,"Hubs",net.Hubs,"Pads",net.Pads); %#ok<AGROW>
    cache = fullfile(root,"cache",lower(c.Name),"transfer");
    if ~isfolder(cache)
        mkdir(cache)
    end
    for j = 1:height(designs)
        d = designs(j,:);
        d.Layout = c.Name;
        t = infrastructureTrials(net,d,seeds,[0 0 0],cache);
        % Independently replay the closest encounter for each design.
        [gap,idx] = min(t.Minimum_m);
        [r,o] = runBudapestDay(net,t.Seed(idx),AircraftPerHub=d.Aircraft/5,PortsPerHub=d.Ports/5);
        trace = replayBudapestDay(net,r,o);
        assert(r.Minimum_m==gap && r.Delivered==t.Delivered(idx) && ~isempty(trace), ...
            "UAV:City:Replay","The closest encounter could not be reproduced.")
        design = table(c.Name,c.Version,d.Aircraft,d.Ports,VariableNames=["City","Version","Aircraft","Ports"]);
        logs{j,k} = [repmat(design,count,1) t];
        avg = array2table(mean(t{:,2:end},1),VariableNames=t.Properties.VariableNames(2:end));
        avg.Minimum_m = gap;
        avg.Coverage_pct = 100*sum(t.Delivered)/sum(t.Delivered+t.Unserved);
        avg.MeanRoute_m = mean(distance);
        rows{j,k} = [design avg];
        fprintf("%s  %d drones  %d ports  %.2f deliveries/day\n",c.Name,d.Aircraft,d.Ports,avg.Delivered)
    end
end
summary = vertcat(rows{:});
daily = vertcat(logs{:});
coverage = vertcat(maps{:});
sites = vertcat(locations{:});
if count==100
    folder = fullfile(root,"Results");
    plotCityTransfer(views,summary,fullfile(folder,"figures","City_transfer.png"))
    writetable(summary,fullfile(folder,"City_transfer.csv"))
    writetable(daily,fullfile(folder,"City_transfer_days.csv"))
    writetable(coverage,fullfile(folder,"City_surveys.csv"))
    writetable(sites,fullfile(folder,"City_sites.csv"))
end
end

function [survey,sites] = surveyTables(c,info,layer)
r = c.Region;
s = layer.State;
survey = table(c.Name,c.Version,r.Origin(1),r.Origin(2),r.Terrain,info.Ground_m, ...
    info.TerrainRange_m(1),info.TerrainRange_m(2),info.BuildingMeshes,info.BuildingSHA256, ...
    layer.Up,numel(s),nnz(s==0),nnz(s==1),nnz(s==-1),100*nnz(s~=-1)/numel(s), ...
    info.RoundTripError_m,VariableNames=["City","Version","OriginLat","OriginLon","Terrain", ...
    "OriginGround_m","Low_m","High_m","Meshes","BuildingSHA256","SliceUp_m","Area_m2", ...
    "Free_m2","Occupied_m2","Unknown_m2","Known_pct","MaxRoundTripError_m"]);
xyz = [c.Hubs;c.Pads]+[0 0 info.Ground_m];
id = ["Hub"+(1:size(c.Hubs,1))';"Pad"+(1:size(c.Pads,1))'];
sites = table(repmat(c.Name,numel(id),1),id,xyz(:,1),xyz(:,2),xyz(:,3),info.SiteTerrain_m, ...
    info.SiteLLA(:,1),info.SiteLLA(:,2),info.SiteLLA(:,3),VariableNames=["City","Site", ...
    "East_m","North_m","Up_m","Terrain_m","Latitude","Longitude","Altitude_m"]);
end
