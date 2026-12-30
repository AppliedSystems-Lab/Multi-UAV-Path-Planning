function limits = surveyTerrainRange(scene,r)
%SURVEYTERRAINRANGE Sample the entire footprint, including both far edges.
east = unique([r.Bounds_m(1,1):50:r.Bounds_m(1,2) r.Bounds_m(1,2)]);
north = unique([r.Bounds_m(2,1):50:r.Bounds_m(2,2) r.Bounds_m(2,2)]);
[x,y] = ndgrid(east,north);
terrain = arrayfun(@(e,n) terrainHeight(scene,e,n),x,y);
assert(all(isfinite(terrain),'all'),"UAV:City:Terrain","Missing terrain inside the survey.")
limits = [min(terrain,[],'all') max(terrain,[],'all')];
end
