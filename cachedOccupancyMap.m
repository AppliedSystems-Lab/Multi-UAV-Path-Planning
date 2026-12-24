function [map3D,hit] = cachedOccupancyMap(file,key,buildMap,forceRebuild)
%CACHEDOCCUPANCYMAP Reuse only a matching, readable, already inflated map.
hit = false;
if ~forceRebuild && isfile(file)
    try
        saved = load(file,"key","map3D");
        if isequal(saved.key,key) && isa(saved.map3D,"occupancyMap3D") && ...
                isscalar(saved.map3D) && saved.map3D.Resolution == key.Resolution
            map3D = saved.map3D;
            hit = true;
            return
        end
    catch err
        warning("UAV:Cache:Read","Rebuilding unreadable map: %s",err.message)
    end
end

map3D = buildMap();
% Publish a complete file in one rename. A failed survey leaves the last
% usable file in place, and a read-only checkout can still run the planner.
try
    folder = fileparts(file);
    if ~isfolder(folder)
        mkdir(folder);
    end
    pending = [tempname(folder) '.mat'];
    cleanup = onCleanup(@() discardPending(pending));
    save(pending,"key","map3D");
    movefile(pending,file,"f");
catch err
    warning("UAV:Cache:Write","Using the fresh map without caching: %s",err.message)
end
end

function discardPending(file)
if isfile(file)
    delete(file)
end
end
